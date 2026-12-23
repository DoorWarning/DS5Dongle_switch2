// Switch 2 wake from sleep.
//
// A wired Pro Controller cannot wake a Switch 2, but the console wakes on the BLE
// beacon a registered controller sends when HOME is pressed. The dongle registers
// itself over USB (switch_register.cpp) and sends that beacon from the Pico's own
// address:
//  - registers: once by itself in Switch Pro mode when no console is stored yet,
//    and again when Create + Options + Triangle is held for COMBO_HOLD_US (console
//    awake, dongle in the dock). USB drops out for a few seconds; the DualSense
//    stays connected.
//  - wakes: when the DualSense reconnects while the console sleeps (PS press), or
//    PS is pressed on one that is still connected (a retry), it advertises the
//    beacon for WAKE_ADV_MS or until the console enumerates the dongle again.
//
// How the Switch 2 dock behaves (seen on 2026-10-02): going to sleep it detaches
// the dongle and cycles USB power, then never enumerates it; waking up it cycles
// power again. So "asleep" = not enumerated for UNMOUNTED_ASLEEP_MS (an awake
// console enumerates a Pro Controller within a second or two), or USB suspended
// for ASLEEP_AFTER_MS on hosts that do suspend. "Awake" = the console is reading
// input reports again.
//
// BTstack is built without ENABLE_BLE (its RAM would starve core1's opus
// allocations), so the LE commands are defined here and sent raw. Only format
// chars that exist without ENABLE_BLE may be used: 'A' (31-byte advertising
// data) does not, so the advertising data goes out as "1DDD1111111".
//
// Pico LED, unless disabled in the config:
//  - slow blinking: registering
//  - 5 fast blinks: registered
//  - 3 fast blinks: got the console's address, but it did not finish the exchange
//  - 2 fast blinks: registration failed, or a reconnect while the console sleeps
//    with no console stored
//  - fast blinking for up to WAKE_ADV_MS: sending the wake beacon

#include "switch_wake.h"

#include <cstdio>
#include <cstring>

#include "btstack.h"
#include "bt.h"
#include "config.h"
#include "usb.h" // usb_mounted(); tusb.h itself clashes with btstack.h's HID names
#include "utils.h"
#include "wake.h"
#include "switch_register.h"
#include "switch_hd_haptics.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/btstack_flash_bank.h"
#include "pico/cyw43_arch.h"
#include "pico/flash.h"
#include "pico/time.h"

namespace {

constexpr uint8_t ADV_LEN = 31;
constexpr uint8_t ADV_CONSOLE_OFFSET = 17;
constexpr uint8_t WAKE_BEACON[ADV_LEN] = {
    0x02, 0x01, 0x06,                         // flags
    0x1b, 0xff, 0x53, 0x05,                   // manufacturer data, Nintendo
    0x01, 0x00, 0x03, 0x7e, 0x05, 0x66, 0x20, // VID 057E, PID 2066
    0x00, 0x01, 0x81,                         // 0x81 = wake
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,       // console address, reversed
    0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
constexpr uint32_t WAKE_ADV_MS = 10000;

constexpr uint32_t ASLEEP_AFTER_MS = 3000;
constexpr uint32_t UNMOUNTED_ASLEEP_MS = 5000;
constexpr uint32_t AWAKE_WINDOW_MS = 1000;
constexpr uint16_t AWAKE_REPORTS = 10;

constexpr int64_t COMBO_HOLD_US = 3000000;
constexpr uint32_t AUTO_REGISTER_MS = 2000; // mounted this long as the normal Pro Controller first

constexpr uint32_t RECORD_MAGIC = 0x32474552; // "REG2"
// Below the NS settings sector. The sector above that (6) may still hold a
// Joy-Con 2 beacon learned by switch-v5 or older; it is left alone.
constexpr uint32_t RECORD_FLASH_OFFSET = PICO_FLASH_BANK_STORAGE_OFFSET - 8 * FLASH_SECTOR_SIZE;
static_assert(RECORD_FLASH_OFFSET % FLASH_SECTOR_SIZE == 0);

struct __attribute__((packed)) RegisterRecord {
    uint32_t magic;
    uint32_t crc; // of everything after it
    uint8_t registered;
    uint8_t outcome; // RegisterOutcome of the last attempt
    uint8_t console_addr[6]; // reversed, as in the beacon
    uint8_t own_addr[6];     // big-endian, as printed
    uint8_t trace_len;
    uint8_t reserved;
    uint8_t trace[REGISTER_TRACE_MAX][3];
};
static_assert(sizeof(RegisterRecord) <= 255);

const hci_cmd_t le_set_adv_parameters = {HCI_OPCODE(OGF_LE_CONTROLLER, 0x06), "22111B11"};
const hci_cmd_t le_set_adv_data = {HCI_OPCODE(OGF_LE_CONTROLLER, 0x08), "1DDD1111111"};
const hci_cmd_t le_set_adv_enable = {HCI_OPCODE(OGF_LE_CONTROLLER, 0x0A), "1"};

enum class Step : uint8_t { Ready, AdvParameters, AdvData, AdvOn, AdvWait, AdvOff };

bool hci_working = false;
Step step = Step::Ready;
uint16_t waiting_opcode = 0;

bool console_asleep = false;
uint32_t suspended_since_ms = 0; // 0 = not suspended
uint32_t unmounted_since_ms = 0; // 0 = enumerated
uint32_t mounted_since_ms = 0;   // 0 = not enumerated
uint16_t reports_sent = 0;       // input reports the console read in this window (tud_task context)
uint32_t report_window_ms = 0;

bool wake_requested = false;
bool ps_down = false;
uint32_t wake_end_ms = 0;

absolute_time_t combo_since = nil_time;
bool combo_fired = false;
bool register_requested = false;
bool auto_register_done = false;
bool forget_requested = false;

uint8_t led_blinks_left = 0;
uint32_t led_last_ms = 0;
bool led_on = false;
bool led_owned = false; // this module is driving the LED

uint32_t now_ms() {
    return to_ms_since_boot(get_absolute_time());
}

// The console is using the dongle right now. usb_mounted() alone stays true through a suspend.
bool usb_active() {
    return usb_mounted() && !wake_host_suspended();
}

const RegisterRecord &stored_record() {
    return *reinterpret_cast<const RegisterRecord *>(XIP_BASE + RECORD_FLASH_OFFSET);
}

uint32_t record_crc(const RegisterRecord &r) {
    constexpr size_t start = offsetof(RegisterRecord, registered);
    return crc32(reinterpret_cast<const uint8_t *>(&r) + start, sizeof(r) - start);
}

bool record_valid() {
    const RegisterRecord &r = stored_record();
    return r.magic == RECORD_MAGIC && r.crc == record_crc(r);
}

bool registered() {
    return record_valid() && stored_record().registered == 1;
}

void save_flash_op(void *param) {
    const uint32_t interrupts = save_and_disable_interrupts();
    flash_range_erase(RECORD_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    if (param != nullptr) {
        flash_range_program(RECORD_FLASH_OFFSET, static_cast<const uint8_t *>(param), FLASH_PAGE_SIZE);
    }
    restore_interrupts(interrupts);
}

// Main loop only (flash_safe_execute). nullptr erases.
void write_record(const RegisterRecord *r) {
    alignas(4) uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));
    if (r != nullptr) {
        memcpy(page, r, sizeof(*r));
    }
    watchdog_update();
    const int rc = flash_safe_execute(save_flash_op, r != nullptr ? page : nullptr, 1000);
    watchdog_update();
    printf("[Wake] registration record written rc=%d\n", rc);
}

// Kept out of the main loop's stack frame and only ever run once per attempt.
__noinline void check_register_result() {
    RegisterResult result;
    if (!switch_register_take_result(result)) {
        return;
    }
    const bool have_address = result.outcome == RegisterOutcome::Registered ||
                              result.outcome == RegisterOutcome::AddressOnly;
    led_blinks_left = result.outcome == RegisterOutcome::Registered ? 10 : have_address ? 6 : 4;
    if (have_address) {
        switch_hd_haptics_test_pulse();
    }
    if (result.outcome == RegisterOutcome::NoRequest && record_valid() &&
        stored_record().outcome == static_cast<uint8_t>(RegisterOutcome::NoRequest)) {
        return; // same as last time (e.g. always plugged into a PC): spare the flash
    }
    RegisterRecord r{};
    if (record_valid()) {
        r = stored_record(); // a failed attempt keeps the console registered before
    }
    r.magic = RECORD_MAGIC;
    r.outcome = static_cast<uint8_t>(result.outcome);
    if (have_address) {
        r.registered = 1;
        memcpy(r.console_addr, result.console_addr, sizeof(r.console_addr));
        bd_addr_t own;
        gap_local_bd_addr(own);
        memcpy(r.own_addr, own, sizeof(r.own_addr));
    }
    r.trace_len = result.trace_len;
    memcpy(r.trace, result.trace, sizeof(r.trace));
    r.crc = record_crc(r);
    write_record(&r);
}

void start_register() {
    bd_addr_t own;
    gap_local_bd_addr(own);
    if (!is_switch_pro_mode() || !hci_working || !usb_active() || !switch_register_start(own)) {
        led_blinks_left = 4;
    }
}

void expect(uint16_t opcode, Step next) {
    waiting_opcode = opcode;
    step = next;
}

// Only writes on change: every write is a CYW43 SPI transaction.
void led_set(bool on) {
    if (led_on != on) {
        led_on = on;
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
    }
}

void led_task() {
    if (get_config().disable_pico_led) {
        return;
    }
    const uint32_t now = now_ms();
    if (switch_register_active()) {
        led_owned = true;
        led_set((now % 1000) < 500);
        return;
    }
    if (step >= Step::AdvOn || led_blinks_left > 0) {
        if (!led_owned || now - led_last_ms >= 100) {
            led_owned = true;
            led_last_ms = now;
            led_set(!led_on);
            if (led_blinks_left > 0) {
                led_blinks_left--;
            }
        }
        return;
    }
    if (led_owned) {
        // Hand the LED back in bt.cpp's state: on while the DualSense is connected.
        led_owned = false;
        led_on = bt_is_connected();
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led_on);
    }
}

void update_console_state(uint32_t now) {
    if (switch_register_busy()) {
        // The dongle itself left the bus: says nothing about the console.
        suspended_since_ms = 0;
        unmounted_since_ms = 0;
        mounted_since_ms = 0;
        return;
    }
    if (!wake_host_suspended()) {
        suspended_since_ms = 0;
    } else if (suspended_since_ms == 0) {
        suspended_since_ms = now;
    }
    if (usb_mounted()) {
        unmounted_since_ms = 0;
        if (mounted_since_ms == 0) {
            mounted_since_ms = now;
        }
    } else {
        mounted_since_ms = 0;
        if (unmounted_since_ms == 0) {
            unmounted_since_ms = now;
        }
    }
    if (!console_asleep &&
        ((suspended_since_ms != 0 && now - suspended_since_ms >= ASLEEP_AFTER_MS) ||
         (unmounted_since_ms != 0 && now - unmounted_since_ms >= UNMOUNTED_ASLEEP_MS))) {
        console_asleep = true;
        printf("[Wake] console asleep\n");
    }
    if (now - report_window_ms >= AWAKE_WINDOW_MS) {
        if (console_asleep && reports_sent >= AWAKE_REPORTS) {
            console_asleep = false;
            printf("[Wake] console awake\n");
        }
        reports_sent = 0;
        report_window_ms = now;
    }
}

void send_next_command() {
    if (waiting_opcode != 0 || !hci_can_send_command_packet_now()) {
        return;
    }
    switch (step) {
        case Step::AdvParameters: {
            // ADV_IND at 20 ms on all channels, public address. Non-connectable at 30-50 ms
            // was tested too: it wakes less reliably and later.
            bd_addr_t no_peer{};
            hci_send_cmd(&le_set_adv_parameters, 0x0020, 0x0020, 0, 0, 0, no_peer, 0x07, 0);
            expect(le_set_adv_parameters.opcode, Step::AdvData);
            break;
        }
        case Step::AdvData: {
            static_assert(ADV_LEN == 3 * 8 + 7);
            uint8_t d[ADV_LEN];
            memcpy(d, WAKE_BEACON, sizeof(d));
            memcpy(d + ADV_CONSOLE_OFFSET, stored_record().console_addr, 6);
            hci_send_cmd(&le_set_adv_data, ADV_LEN, d, d + 8, d + 16,
                         d[24], d[25], d[26], d[27], d[28], d[29], d[30]);
            expect(le_set_adv_data.opcode, Step::AdvOn);
            break;
        }
        case Step::AdvOn:
            hci_send_cmd(&le_set_adv_enable, 1);
            expect(le_set_adv_enable.opcode, Step::AdvWait);
            break;
        case Step::AdvWait:
            if (usb_active() || static_cast<int32_t>(now_ms() - wake_end_ms) >= 0) {
                step = Step::AdvOff;
            }
            break;
        case Step::AdvOff:
            hci_send_cmd(&le_set_adv_enable, 0);
            expect(le_set_adv_enable.opcode, Step::Ready);
            printf("[Wake] beacon stopped\n");
            break;
        default:
            break;
    }
}

void request_wake() {
    if (!registered()) {
        printf("[Wake] console asleep but not registered\n");
        led_blinks_left = 4;
        return;
    }
    wake_requested = true;
}

} // namespace

void switch_wake_on_input(bool create, bool options, bool triangle, bool ps) {
    // The DualSense stays connected after a beacon that did not wake the console:
    // another PS press sends it again.
    if (ps && !ps_down && is_switch_pro_mode() && !switch_register_busy() && console_asleep &&
        !usb_active() && step == Step::Ready && !wake_requested) {
        request_wake();
    }
    ps_down = ps;

    if (!(create && options && triangle)) {
        combo_since = nil_time;
        combo_fired = false;
        return;
    }
    if (combo_fired) {
        return;
    }
    if (is_nil_time(combo_since)) {
        combo_since = get_absolute_time();
    } else if (absolute_time_diff_us(combo_since, get_absolute_time()) >= COMBO_HOLD_US) {
        combo_fired = true;
        register_requested = true;
    }
}

void switch_wake_register() {
    register_requested = true;
}

bool switch_wake_registering() {
    return switch_register_active() || register_requested;
}

bool switch_wake_registered() {
    return registered();
}

void switch_wake_forget() {
    forget_requested = true;
}

const uint8_t *switch_wake_record(uint8_t &size) {
    size = sizeof(RegisterRecord);
    return reinterpret_cast<const uint8_t *>(&stored_record());
}

void switch_wake_note_report_sent() {
    reports_sent++;
}

void switch_wake_on_hci_event(uint8_t packet_type, const uint8_t *packet, uint16_t size) {
    if (packet_type != HCI_EVENT_PACKET || size < 2) {
        return;
    }
    if (hci_event_packet_get_type(packet) == BTSTACK_EVENT_STATE) {
        hci_working = btstack_event_state_get_state(packet) == HCI_STATE_WORKING;
        step = Step::Ready;
        waiting_opcode = 0;
        return;
    }
    if (waiting_opcode == 0 || hci_event_packet_get_type(packet) != HCI_EVENT_COMMAND_COMPLETE ||
        hci_event_command_complete_get_command_opcode(packet) != waiting_opcode) {
        return;
    }
    const uint16_t opcode = waiting_opcode;
    waiting_opcode = 0;
    const uint8_t status = hci_event_command_complete_get_return_parameters(packet)[0];
    if (status != ERROR_CODE_SUCCESS) {
        printf("[Wake] opcode 0x%04X failed status=0x%02X\n", opcode, status);
        step = step == Step::Ready ? Step::Ready : Step::AdvOff;
    } else if (step == Step::AdvWait) {
        wake_end_ms = now_ms() + WAKE_ADV_MS;
    }
}

void switch_wake_on_bt_connect() {
    // The dock power-cycles the dongle when the console goes to sleep, and
    // console_asleep only turns true after UNMOUNTED_ASLEEP_MS without
    // enumeration. A PS press inside that window must still wake the console: an
    // awake console has enumerated the dongle long before anyone reaches for PS,
    // so "not enumerated right now" counts as asleep too. The same goes for a bus
    // that was suspended less than ASLEEP_AFTER_MS ago.
    ps_down = true; // the press that connected it is not a second one
    if (!is_switch_pro_mode() || switch_register_busy() || !(console_asleep || !usb_active())) {
        return;
    }
    request_wake();
}

void switch_wake_task() {
    const uint32_t now = now_ms();
    if (forget_requested) {
        forget_requested = false;
        if (record_valid()) {
            write_record(nullptr);
        }
    }
    if (register_requested) {
        register_requested = false;
        start_register();
    }
    check_register_result();
    if (is_switch_pro_mode()) {
        update_console_state(now);
        // First time in a dock: register without being asked, once per boot.
        if (!auto_register_done && hci_working && mounted_since_ms != 0 && usb_active() &&
            now - mounted_since_ms >= AUTO_REGISTER_MS) {
            auto_register_done = true;
            if (!registered()) {
                start_register();
            }
        }
    }
    if (led_blinks_left != 0 || led_owned || step != Step::Ready || switch_register_active()) {
        led_task();
    }
    if (wake_requested && step == Step::Ready && waiting_opcode == 0 && hci_working) {
        wake_requested = false;
        printf("[Wake] DualSense reconnected while the console sleeps: sending wake beacon\n");
        step = Step::AdvParameters;
    }
    if (step != Step::Ready) {
        send_next_command();
    }
}
