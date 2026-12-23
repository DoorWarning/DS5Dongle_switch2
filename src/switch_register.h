#pragma once

#include <cstdint>

// Registers the dongle with a Switch 2 as a Pro Controller 2, so that the console
// accepts wake beacons from the dongle's own address. See switch_register.cpp.

// Every request the console made, as [source, command, subcommand].
constexpr uint8_t REGISTER_TRACE_MAX = 60;

enum class RegisterOutcome : uint8_t {
    None = 0,
    Registered = 1,   // key exchange finished
    AddressOnly = 2,  // the console sent its address but never finished the exchange
    NoRequest = 3,    // nothing asked like a Switch 2 does (PC, Switch 1, console off)
    TimedOut = 4,     // it asked, but never sent its address
};

struct RegisterResult {
    RegisterOutcome outcome;
    uint8_t console_addr[6]; // as sent by the console and as used in the wake beacon (reversed)
    uint8_t trace_len;
    uint8_t trace[REGISTER_TRACE_MAX][3];
};

// Main loop only. own_addr is big-endian, as printed.
bool switch_register_start(const uint8_t own_addr[6]);
void switch_register_task();
// The dongle is a Pro Controller 2 on USB (or about to be).
bool switch_register_active();
// Active, or USB is still coming back as the normal Pro Controller afterwards.
bool switch_register_busy();
// True once per attempt; copies the result.
bool switch_register_take_result(RegisterResult &out);
