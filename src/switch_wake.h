#pragma once

#include <cstdint>

// Switch 2 wake from sleep. See switch_wake.cpp.
void switch_wake_on_hci_event(uint8_t packet_type, const uint8_t *packet, uint16_t size);
void switch_wake_on_bt_connect();
void switch_wake_on_input(bool create, bool options, bool triangle, bool ps); // registration combo, wake retry
void switch_wake_note_report_sent(); // an input report reached the console (USB IN complete)
void switch_wake_task();
// Register with the Switch 2 the dongle is plugged into (any context: only sets a request).
void switch_wake_register();
bool switch_wake_registering();
bool switch_wake_registered();
void switch_wake_forget(); // any context: only sets a request
// The flash record, including the trace of the last registration attempt.
const uint8_t *switch_wake_record(uint8_t &size);
