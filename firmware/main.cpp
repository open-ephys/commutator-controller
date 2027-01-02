#include <ArduinoJson.h>
#include <climits>
#include <cmath>
#include <stdio.h>
#include <string>
#include <tusb.h>

#include "hardware/gpio.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/util/queue.h"

#include "cap1296.h"
#include "device_config.h"
#include "io.h"
#include "is32fl3193.h"
#include "ltc4425.h"
#include "message.h"
#include "motion.h"
#include "rotor.h"
#include "pindefs.h"

// #define DEBUG

// Hardware configuration stored separately from the firmware
static device_config_t device_config;

#ifdef DEBUG
    uint16_t button_counter = 0;
#endif

#define MAX_GEAR_RATIO 100
#define MAX_SERIAL_BUFFER_LENGTH 1024u
#define BUTTON_HOLD_TURNS 200
#define PROTOCOL_VERSION 1

// ISR flag for capacitative touch detected
volatile bool alert_flag = false;
static void io_alert_irq_callback(unsigned int, long unsigned int)
{
    alert_flag = true;
}

// State of a turn that is controlled by the CW and CCW buttons
enum class button_turn_t {NONE, TURNING, STOPPING};

struct context_t {
    bool enable = false;
    bool led = true;
    bool power_good = false;
    bool config_valid = false;
    uint8_t last_sensor_input_status = BUTTON_RELEASE;
    button_turn_t button_turn = button_turn_t::NONE;
    motion_t motion;
};

// Core 1 executes each command in the command queue and then puts the resulting
// state of the rotor in the state queue
queue_t rotor_cmd_queue;
queue_t rotor_state_queue;

enum class rotor_cmd_tag {GET_STATE, ENABLE, MOVE, BUTTON_MOVE, STOP};

struct rotor_cmd_t {
    rotor_cmd_tag tag;
    union {
        bool enable;
        int64_t target;
    } value;
};

struct rotor_state_t {
    int64_t position;
    bool running;
};

// Errors
typedef enum {
    ERROR_SUCCESS = 0,
    ERROR_INVALID_TURN_REQ = 1,
    ERROR_COMMAND_BUFFER_OVERFLOW = 2,
    ERROR_COMMAND_MALFORMED = 4,
    ERROR_NAN_TURN_COMMAND = 8,
    ERROR_REMOTE_INTERFACE_LOCKED = 16,
    ERROR_POWER_BAD = 32,
    ERROR_INVALID_CONFIG = 64,
    ERROR_OUT_OF_RANGE = 128
} commutator_error_t;

static rotor_state_t rotor_execute(const rotor_cmd_t &cmd)
{
    rotor_state_t state;
    queue_add_blocking(&rotor_cmd_queue, &cmd);
    queue_remove_blocking(&rotor_state_queue, &state);
    return state;
}

static rotor_state_t rotor_get_state()
{
    return rotor_execute({.tag = rotor_cmd_tag::GET_STATE, .value = {}});
}

static void print_json(const JsonDocument &doc)
{
    std::string text;
    serializeJson(doc, text);
    puts(text.c_str());
}

static void print_report(context_t *ctx, int error){
    double position = motion_position(&ctx->motion, rotor_get_state().position);

    JsonDocument doc;
    doc["part_number"] = device_config.part_number;
    doc["board_rev"] = device_config.board_rev;
    doc["firmware"] = FIRMWARE_VERSION;
    doc["gear_ratio"] = device_config.gear_ratio;
    doc["protocol"] = PROTOCOL_VERSION;
    doc["enable"] = ctx->enable;
    doc["led"] = ctx->led;
    doc["charge_current"] = ltc4425_charge_current();
    doc["power_good"] = ltc4425_power_good();
    doc["position"] = position;
    doc["target"] = ctx->button_turn == button_turn_t::NONE ? ctx->motion.target : position;
    doc["referenced"] = ctx->motion.referenced;
    doc["position_lost"] = ctx->motion.position_lost;
    doc["error"] = error;
    print_json(doc);
}

static void print_reply(const std::string &id, int error)
{
    JsonDocument doc;
    doc["id"] = serialized(id);
    doc["accepted"] = error == ERROR_SUCCESS;
    doc["error"] = error;
    print_json(doc);
}

static inline bool remote_motor_control_available(const context_t *ctx)
{
    return ctx->button_turn == button_turn_t::NONE &&
           (ctx->last_sensor_input_status == BUTTON_RELEASE ||
            ctx->last_sensor_input_status == LED_BUTTON_PRESS);
}

static int check_supply_and_config(const context_t *ctx)
{
    int rc = ERROR_SUCCESS;
    if (!ctx->power_good)
        rc |= ERROR_POWER_BAD;
    if (!ctx->config_valid)
        rc |= ERROR_INVALID_CONFIG;
    return rc;
}

static int check_motion_allowed(const context_t *ctx)
{
    int rc = check_supply_and_config(ctx);
    if (!ctx->enable)
        rc |= ERROR_INVALID_TURN_REQ;
    return rc;
}

static void set_motor_enable(context_t *ctx, bool enable)
{
    if (enable != ctx->enable)
    {
        rotor_state_t state = rotor_execute({.tag = rotor_cmd_tag::ENABLE, .value = {.enable = enable}});
        motion_hold(&ctx->motion, state.position);
        ctx->button_turn = button_turn_t::NONE;
        ctx->enable = enable;

        // The rotor can move when the motor is switched off or on
        ctx->motion.position_lost = true;
    }

    rgb_set_auto(ctx->enable, ctx->led);
}

static int request_motor_enable(context_t *ctx, bool enable)
{
    int rc = check_supply_and_config(ctx);
    if (!rc) set_motor_enable(ctx, enable);
    return rc;
}

static int start_button_turn(context_t *ctx, double turns)
{
    int rc = check_motion_allowed(ctx);
    if (rc) return rc;

    int64_t steps = std::llround(turns * ctx->motion.steps_per_turn);
    int64_t target = rotor_get_state().position + steps;
    rotor_execute({.tag = rotor_cmd_tag::BUTTON_MOVE, .value = {.target = target}});
    ctx->button_turn = button_turn_t::TURNING;
    return ERROR_SUCCESS;
}

static void stop_button_turn(context_t *ctx)
{
    if (ctx->button_turn == button_turn_t::TURNING)
    {
        rotor_execute({.tag = rotor_cmd_tag::STOP, .value = {}});
        ctx->button_turn = button_turn_t::STOPPING;
    }
}

// Return control to the host once the rotor has stopped after a button turn
static void finish_button_turn(context_t *ctx)
{
    if (ctx->button_turn == button_turn_t::STOPPING)
    {
        rotor_state_t state = rotor_get_state();
        if (!state.running)
        {
            motion_hold(&ctx->motion, state.position);
            ctx->button_turn = button_turn_t::NONE;
        }
    }
}

static int process_button_touches(context_t *ctx)
{
    int rc = ERROR_SUCCESS;
    if (alert_flag) {

        alert_flag = false;
        cap1296_clear_int_bit_in_main_control_register();
        uint8_t sensor_input_status = cap1296_read_sensor_input_status_register();

        // Any change of the touched buttons ends a button turn
        if (sensor_input_status != ctx->last_sensor_input_status)
            stop_button_turn(ctx);

        switch (sensor_input_status)
        {
            case LED_BUTTON_PRESS:
                ctx->led = !ctx->led;
                rgb_set_auto(ctx->enable, ctx->led);
                break;
            case ENABLE_BUTTON_PRESS:
                rc |= request_motor_enable(ctx, !ctx->enable);
                break;
            case CW_BUTTON_PRESS:
                rc |= start_button_turn(ctx, -BUTTON_HOLD_TURNS);
                break;
            case CCW_BUTTON_PRESS:
                rc |= start_button_turn(ctx, BUTTON_HOLD_TURNS);
                break;
        }

        ctx->last_sensor_input_status = sensor_input_status;


#ifdef DEBUG
        printf("{button: %02hhx, counter: %i}\n", sensor_input_status, button_counter++);
#endif
    }

    return rc;
}

static int execute_motion_command(context_t *ctx, bool (*command)(motion_t *, double), double value)
{
    int rc = check_motion_allowed(ctx);
    if (!remote_motor_control_available(ctx))
        rc |= ERROR_REMOTE_INTERFACE_LOCKED;
    if (std::isnan(value))
        rc |= ERROR_NAN_TURN_COMMAND;
    if (rc) return rc;

    if (!command(&ctx->motion, value))
        return ERROR_OUT_OF_RANGE;

    rotor_execute({.tag = rotor_cmd_tag::MOVE, .value = {.target = motion_target_steps(&ctx->motion)}});
    return ERROR_SUCCESS;
}

static int execute_command(context_t *ctx, const command_t *command)
{
    int rc = ERROR_SUCCESS;

    if (command->enable)
        rc |= request_motor_enable(ctx, *command->enable);

    if (command->led)
    {
        ctx->led = *command->led;
        rgb_set_auto(ctx->enable, ctx->led);
    }

    if (command->reference)
        rc |= execute_motion_command(ctx, motion_set_reference, *command->reference);

    if (command->turn)
        rc |= execute_motion_command(ctx, motion_turn, *command->turn);

    if (command->position)
        rc |= execute_motion_command(ctx, motion_set_position, *command->position);

    if (command->print)
        print_report(ctx, ctx->config_valid ? ERROR_SUCCESS : ERROR_INVALID_CONFIG);

    return rc;
}

// Execute a JSON message. The result is sent as a reply if the message has an
// id, and is returned otherwise.
static int process_message(context_t *ctx, const char *text)
{
#ifdef DEBUG
    printf("%s\n", text);
#endif

    message_t message;
    int rc = message_parse(text, &message) ? execute_command(ctx, &message.command)
                                           : ERROR_COMMAND_MALFORMED;

    if (message.id.empty())
        return rc;

    print_reply(message.id, rc);
    return ERROR_SUCCESS;
}

static int process_serial_input(context_t *ctx)
{
    static char serial_buffer[MAX_SERIAL_BUFFER_LENGTH] = {0};
    static uint16_t serial_buffer_index = 0;

    while (tud_cdc_available()) {

        // overflow guard
        if (serial_buffer_index >= MAX_SERIAL_BUFFER_LENGTH - 1) {
            serial_buffer_index = 0;
            memset(serial_buffer, 0, MAX_SERIAL_BUFFER_LENGTH);
            return ERROR_COMMAND_BUFFER_OVERFLOW;
        }

        char c = getchar_timeout_us(0);

        if (c == '{')
        {
            // force index 0 and start over
            memset(serial_buffer, 0, serial_buffer_index + 1);
            serial_buffer_index = 0;
            serial_buffer[serial_buffer_index++] = c;

        }
        else if (c == '}' && serial_buffer_index > 0)
        {
            // continue downstairs with current buffer
            serial_buffer[serial_buffer_index] = c;
            int rc = process_message(ctx, serial_buffer);

            memset(serial_buffer, 0, serial_buffer_index + 1);
            serial_buffer_index = 0;

            return rc;
        }
        else if (serial_buffer_index > 0)
        {
            serial_buffer[serial_buffer_index++] = c;
        }
    }

    return ERROR_SUCCESS;

}

static void core1_entry()
{
    rotor_t rotor = {AccelStepper(AccelStepper::DRIVER, TMC2130_STEP, TMC2130_DIR), 0, 0, false};
    rotor_cmd_t rotor_cmd;
    rotor_init(&rotor);

    while (true)
    {
        if (queue_try_remove(&rotor_cmd_queue, &rotor_cmd))
        {
            switch (rotor_cmd.tag)
            {
                case rotor_cmd_tag::GET_STATE:
                    break;
                case rotor_cmd_tag::ENABLE:
                    rotor_enable(&rotor, rotor_cmd.value.enable);
                    break;
                case rotor_cmd_tag::MOVE:
                    rotor_set_nominal_accel(&rotor);
                    rotor_move_to(&rotor, rotor_cmd.value.target);
                    break;
                case rotor_cmd_tag::BUTTON_MOVE:
                    rotor_set_fast_accel(&rotor);
                    rotor_move_to(&rotor, rotor_cmd.value.target);
                    break;
                case rotor_cmd_tag::STOP:
                    rotor_set_fast_accel(&rotor);
                    rotor_stop(&rotor);
                    break;
            }

            rotor_state_t state = {.position = rotor_position(&rotor), .running = rotor_is_running(&rotor)};
            queue_add_blocking(&rotor_state_queue, &state);
        }

        rotor_run(&rotor);
    }
}

static int check_power(context_t *ctx)
{
    bool pg = ltc4425_power_good();
    bool power_lost = ctx->power_good && !pg;
    bool power_restored = !ctx->power_good && pg;

    int rc = ERROR_SUCCESS;
    if (power_lost)
    {
        set_motor_enable(ctx, false);
        rgb_set_breathing(true);
        rc |= ERROR_POWER_BAD;
    }
    else if (power_restored)
    {
        rgb_set_breathing(false);
        rgb_set_auto(ctx->enable, ctx->led);
    }

    ctx->power_good = pg;
    return rc;
}

int main()
{
    context_t ctx;

    // Initialize serial port
    if (!stdio_init_all())
        return EXIT_FAILURE;

    // The motor cannot be enabled without a usable gear ratio
    device_config_read(&device_config);
    double gear_ratio = std::fabs(device_config.gear_ratio);
    ctx.config_valid = gear_ratio > 0.0 && gear_ratio <= MAX_GEAR_RATIO;

    motion_init(&ctx.motion, USTEPS_PER_REV * device_config.gear_ratio);

    queue_init(&rotor_cmd_queue, sizeof(rotor_cmd_t), 1);
    queue_init(&rotor_state_queue, sizeof(rotor_state_t), 1);

    // Initialize chips
    io_init();
    rgb_init();
    rgb_set_auto(ctx.enable, ctx.led);
    rgb_set_breathing(true);
    ltc4425_init();
    cap1296_init();
    while (!ltc4425_power_good()) { tight_loop_contents(); } // Wait for super caps to charge
    ctx.power_good = true;
    rgb_set_breathing(false);
    rgb_set_auto(ctx.enable, ctx.led);

    // Launch motor driver loop in core1
    multicore_launch_core1(core1_entry);

    // Enable button alert ISR and clear any button touches registered during initialization
    gpio_set_irq_enabled_with_callback(CAP1296_ALERT, GPIO_IRQ_EDGE_FALL, true, &io_alert_irq_callback);
    cap1296_clear_int_bit_in_main_control_register();

    // Decode commands and buttons
    while (true)
    {
        int rc = ERROR_SUCCESS;

        rc |= process_button_touches(&ctx);
        finish_button_turn(&ctx);
        rc |= process_serial_input(&ctx);
        rc |= check_power(&ctx);

        if (rc) print_report(&ctx, rc);

#ifdef DEBUG
        printf("%f\n", ltc4425_charge_current());
#endif
    }

    return EXIT_SUCCESS;
}

