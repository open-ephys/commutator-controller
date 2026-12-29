#pragma once

#include <optional>
#include <string>

// Requests that a host can make, independent of how they are encoded
struct command_t {
    std::optional<bool> enable;
    std::optional<bool> led;
    std::optional<double> reference;
    std::optional<double> turn;
    std::optional<double> position;
    bool print = false;
};

struct message_t {
    command_t command;
    std::string id; // JSON text of the message's id, empty if it has none
};

// Decode a JSON message. Returns false if it is not valid JSON, has no known
// command, or has a command with a value of the wrong type. The id is set
// whenever it can be read.
bool message_parse(const char *text, message_t *message);
