#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>

#include "message.h"
#include "motion.h"
#include "rotor.h"

static int failures = 0;

#define CHECK(condition) \
    do { \
        if (!(condition)) \
        { \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition); \
            failures++; \
        } \
    } while (0)

// Simulated clock and motor
static uint64_t now_us = 0;
static int64_t motor_steps = 0;
static int steps_while_released = 0;
static int driver_inits = 0;
static bool direction = false;
static bool step_level = false;
static bool energized = false;

uint64_t get_absolute_time() { return now_us; }
uint64_t to_us_since_boot(uint64_t time) { return time; }
void sleep_us(uint64_t us) { now_us += us; }
void gpio_init(uint) {}
void gpio_set_dir(uint, bool) {}

void gpio_put(uint pin, bool value)
{
    if (pin == TMC2130_DIR)
        direction = value;
    else if (pin == TMC2130_CFG6_EN)
        energized = value;
    else if (pin == TMC2130_STEP)
    {
        if (value && !step_level)
        {
            motor_steps += direction ? 1 : -1;
            if (!energized) steps_while_released++;
        }
        step_level = value;
    }
}

void tmc2130_init()
{
    driver_inits++;
    tmc2130_enable(false);
}

static rotor_t make_rotor()
{
    motor_steps = 0;
    rotor_t rotor = {AccelStepper(AccelStepper::DRIVER, TMC2130_STEP, TMC2130_DIR), 0, 0, false};
    rotor_init(&rotor);
    rotor_enable(&rotor, true);
    return rotor;
}

static void run_for(rotor_t *rotor, uint64_t us)
{
    for (uint64_t end = now_us + us; now_us < end; now_us += 5)
        rotor_run(rotor);
}

static void run_until_stopped(rotor_t *rotor)
{
    while (rotor_is_running(rotor))
    {
        rotor_run(rotor);
        now_us += 5;
    }
}

static bool parse(const char *text, message_t *message)
{
    return message_parse(text, message);
}

static void test_messages()
{
    message_t m;

    CHECK(parse("{\"turn\": 0.1}", &m) && m.command.turn == 0.1 && m.id.empty());
    CHECK(parse("{turn:-0.05}", &m) && m.command.turn == -0.05);
    CHECK(parse("{turn:3}", &m) && m.command.turn == 3.0);
    CHECK(parse("{turn:1.5E-05}", &m) && std::fabs(*m.command.turn - 1.5e-5) < 1e-20);
    CHECK(parse("{\"position\":12345.678901234567}", &m) &&
          std::fabs(*m.command.position - 12345.678901234567) < 1e-10);
    CHECK(parse("{enable:true}", &m) && m.command.enable == true && !m.command.led);
    CHECK(parse("{led:false}", &m) && m.command.led == false && !m.command.enable);
    CHECK(parse("{\"print\": true}", &m) && m.command.print);
    CHECK(parse("{\"reference\":-2.5,\"position\":1,\"id\":7}", &m) &&
          m.command.reference == -2.5 && m.command.position == 1.0 && m.id == "7");
    CHECK(parse("{\"id\":\"v1.5 \\\"a\",\"led\":true}", &m) && m.id == "\"v1.5 \\\"a\"");

    CHECK(!parse("{\"turn\":", &m));
    CHECK(!parse("{\"turn\":\"1\",\"id\":3}", &m) && m.id == "3");
    CHECK(!parse("{\"enable\":1}", &m));
    CHECK(!parse("{\"unknown\":1,\"id\":4}", &m) && m.id == "4");
    CHECK(!parse("{}", &m));
}

static void test_motion()
{
    motion_t m;
    motion_init(&m, 25600);
    CHECK(m.position_lost && !m.referenced);

    // The first position is a reference and does not move the target
    CHECK(motion_set_position(&m, 12.345) && m.referenced && m.position_lost);
    CHECK(motion_target_steps(&m) == 0);
    CHECK(motion_set_position(&m, 13.345) && motion_target_steps(&m) == 25600);

    // An explicit reference does not move the target either
    CHECK(motion_set_reference(&m, -100.0) && !m.position_lost);
    CHECK(motion_target_steps(&m) == 25600);
    CHECK(motion_set_position(&m, -101.0) && motion_target_steps(&m) == 0);

    // Hold the rotor's position, then take the next position as the reference
    motion_hold(&m, 1000);
    CHECK(!m.referenced && motion_target_steps(&m) == 1000);
    CHECK(motion_set_position(&m, 5000.25) && motion_target_steps(&m) == 1000);
    CHECK(std::fabs(motion_position(&m, 1000) - 5000.25) < 1e-9);

    // Rejected values change nothing
    motion_t before = m;
    for (double x : {std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
                     std::numeric_limits<double>::quiet_NaN(), 1e300, -1e10})
    {
        CHECK(!motion_turn(&m, x));
        CHECK(!motion_set_position(&m, x));
        CHECK(!motion_set_reference(&m, x));
    }
    CHECK(m.origin == before.origin && m.target == before.target && m.referenced == before.referenced);

    // A negative gear ratio reverses the motor
    motion_init(&m, -25600);
    CHECK(motion_turn(&m, 1.0) && motion_target_steps(&m) == -25600);
}

static void test_small_turns(const char *text, double turns, double steps_per_turn)
{
    rotor_t rotor = make_rotor();
    motion_t motion;
    motion_init(&motion, steps_per_turn);

    const int count = 100000;
    for (int i = 0; i < count; i++)
    {
        message_t message;
        CHECK(parse(text, &message) && motion_turn(&motion, *message.command.turn));
        rotor_move_to(&rotor, motion_target_steps(&motion));
        run_for(&rotor, 200);
    }
    run_until_stopped(&rotor);

    CHECK(std::fabs(motor_steps - count * turns * steps_per_turn) <= 1.0);
    CHECK(rotor_position(&rotor) == motor_steps);
}

static void test_dropped_positions()
{
    rotor_t all = make_rotor();
    motion_t motion;
    motion_init(&motion, 25600);
    motion_set_position(&motion, 0.0);

    std::mt19937 random(1);
    double position = 0.0;
    for (int i = 0; i < 1000; i++)
    {
        position += std::uniform_real_distribution<double>(-0.2, 0.2)(random);
        if (random() % 2 || i == 999)
        {
            motion_set_position(&motion, position);
            rotor_move_to(&all, motion_target_steps(&motion));
        }
        run_for(&all, 20000);
    }
    run_until_stopped(&all);
    CHECK(motor_steps == std::llround(position * 25600));
}

static void test_rotor()
{
    rotor_t rotor = make_rotor();

    // Stop decelerates, and the stopping position becomes the target
    rotor_set_fast_accel(&rotor);
    rotor_move_to(&rotor, 1000000);
    run_for(&rotor, 2000000);
    rotor_stop(&rotor);
    int64_t start = motor_steps;
    CHECK(rotor_is_running(&rotor));
    run_until_stopped(&rotor);
    CHECK(motor_steps > start && motor_steps - start < 6000);
    CHECK(rotor_position(&rotor) == motor_steps && rotor.target == motor_steps);

    // Reverse while running
    int64_t end = motor_steps;
    rotor_move_to(&rotor, end + 100000);
    run_for(&rotor, 1000000);
    rotor_move_to(&rotor, end - 100000);
    run_until_stopped(&rotor);
    CHECK(motor_steps == end - 100000);

    // Enabling an energized motor does not interrupt it
    int inits = driver_inits;
    rotor_move_to(&rotor, end);
    run_for(&rotor, 500000);
    rotor_enable(&rotor, true);
    CHECK(energized && driver_inits == inits && rotor_is_running(&rotor));

    // Releasing the motor ends its motion
    rotor_enable(&rotor, false);
    CHECK(!energized && !rotor_is_running(&rotor));
    int64_t released = motor_steps;
    run_for(&rotor, 100000);
    CHECK(motor_steps == released && rotor_position(&rotor) == released);

    // Settings are written again when the motor is energized
    rotor_enable(&rotor, true);
    CHECK(energized && driver_inits == inits + 1 && !rotor_is_running(&rotor));

    // Positions beyond 32 bits
    int64_t far = 5000000000LL;
    rotor.origin = rotor.target = far;
    motor_steps = far;
    rotor_move_to(&rotor, far + 12345);
    run_until_stopped(&rotor);
    CHECK(motor_steps == far + 12345 && rotor_position(&rotor) == motor_steps);
    rotor_move_to(&rotor, far + (3LL << 30));
    run_for(&rotor, 2000000);
    CHECK(motor_steps > far + 20000);
}

int main()
{
    test_messages();
    test_motion();
    test_small_turns("{turn:0.0001}", 0.0001, 25600);
    test_small_turns("{turn:-0.00013}", -0.00013, -66304);
    test_dropped_positions();
    test_rotor();
    CHECK(steps_while_released == 0);

    printf("%s\n", failures ? "FAILED" : "All tests passed");
    return failures != 0;
}
