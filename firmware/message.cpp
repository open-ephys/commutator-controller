#include "message.h"

#include <ArduinoJson.h>

#include <cctype>

// Fraction digits that make ArduinoJson store a number as a double
#define MIN_FRACTION_DIGITS 15

// Append zeros to decimal fractions. ArduinoJson stores numbers that have few
// digits with single precision, and the resulting error would accumulate over
// many turn commands.
static std::string pad_fractions(const char *text)
{
    std::string padded;
    bool in_string = false;

    while (char c = *text++)
    {
        padded += c;

        if (in_string && c == '\\' && *text)
            padded += *text++;
        else if (c == '"')
            in_string = !in_string;
        else if (c == '.' && !in_string)
        {
            int digits = 0;
            for (; isdigit((unsigned char)*text); digits++)
                padded += *text++;
            if (digits < MIN_FRACTION_DIGITS)
                padded.append(MIN_FRACTION_DIGITS - digits, '0');
        }
    }

    return padded;
}

// Read an optional value. Returns false if it is present with the wrong type.
template <typename T>
static bool read_value(JsonVariantConst json, std::optional<T> *value)
{
    if (json.isNull())
        return true;
    if (!json.is<T>())
        return false;
    *value = json.as<T>();
    return true;
}

bool message_parse(const char *text, message_t *message)
{
    *message = {};

    JsonDocument doc;
    if (deserializeJson(doc, pad_fractions(text)) || !doc.is<JsonObject>())
        return false;

    if (!doc["id"].isNull())
        serializeJson(doc["id"], message->id);

    command_t *command = &message->command;
    command->print = doc["print"].is<JsonVariant>();

    return read_value(doc["enable"], &command->enable) &&
           read_value(doc["led"], &command->led) &&
           read_value(doc["reference"], &command->reference) &&
           read_value(doc["turn"], &command->turn) &&
           read_value(doc["position"], &command->position) &&
           (command->enable || command->led || command->reference ||
            command->turn || command->position || command->print);
}
