#pragma once

// Separate from switch_register.h because tusb.h and btstack.h define the same HID names.
#include <cstdint>

#include "tusb.h"
#include "switch_register.h"

// USB callbacks, only while switch_register_active().
const uint8_t *switch_register_device_descriptor();
const uint8_t *switch_register_config_descriptor();
const uint8_t *switch_register_hid_descriptor();
const char *switch_register_string(uint8_t index); // 1-3, else nullptr
bool switch_register_vendor_control(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request);
void switch_register_hid_out(uint8_t report_id, const uint8_t *buffer, uint16_t len);
uint16_t switch_register_get_report(uint8_t report_id, uint8_t *buffer, uint16_t reqlen);
