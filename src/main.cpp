//
// Created by awalol on 2026/3/4.
//

#include <cstdio>
#include "bsp/board_api.h"
#include "bt.h"
#include "button_functions.h"
#include "utils.h"
#include "resample.h"
#include "audio.h"
#include "btstack_util.h"
#if ENABLE_DEBUG
#include "debug.h"
#endif
#include "wake.h"
#include "usb.h"
#ifdef ENABLE_WAKE_HID
#include "ps_shortcut.h"
#endif
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "pico/cyw43_arch.h"
#if ENABLE_SERIAL
#include "pico/stdio_usb.h"
#endif
#include "config.h"
#include "cmd.h"
#include "companion.h"
#include "dse.h"
#include "status_gpio.h"
#if ENABLE_BATT_LED
#include "battery_led.h"
#endif
#include "switch_pro.h"
#include "mode_toggle.h"
#include "switch_register_usb.h"
#include "switch_wake.h"
#if DS5_BLE_SCAN
#include "ble_scan.h"
#endif

// Pico SDK speciifically for waiting on conditions
#include "pico/critical_section.h"

uint8_t reportSeqCounter = 0;
uint8_t packetCounter = 0;
bool spk_active = false;

uint8_t interrupt_in_data[63] = {
    0x7f, 0x7d, 0x7f, 0x7e, 0x00, 0x00, 0xa7,
    0x08, 0x00, 0x00, 0x00, 0x52, 0x43, 0x30, 0x41,
    0x01, 0x00, 0x0e, 0x00, 0xef, 0xff, 0x03, 0x03,
    0x7b, 0x1b, 0x18, 0xf0, 0xcc, 0x9c, 0x60, 0x00,
    0xfc, 0x80, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00,
    0x00, 0x00, 0x09, 0x09, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xa7, 0xad, 0x60, 0x00, 0x29, 0x18, 0x00,
    0x53, 0x9f, 0x28, 0x35, 0xa5, 0xa8, 0x0c, 0x8b
};

critical_section_t report_cs;
volatile bool report_dirty = false;

void __not_in_flash_func(interrupt_loop)() {
    if (usb_keyboard_only || usb_reconfiguring || !tud_hid_ready()) return;

    // TODO: Refactor for better code reuse
    if (get_config().polling_rate_mode != 2) {
        if (!tud_hid_report(0x01, interrupt_in_data, 63)) {
            printf("[USBHID] tud_hid_report error\n");
        }
        return;
    }

    bool should_send = false;
    // Local buffer to hold the report data while we prepare it to send. 
    uint8_t safe_report[63];


    critical_section_enter_blocking(&report_cs);
    if (report_dirty) {
        memcpy(safe_report, interrupt_in_data, 63);
        report_dirty = false;
        should_send = true;
    }
    critical_section_exit(&report_cs);

    // Only send to TinyUSB if we actually grabbed fresh data
    if (should_send) {
        if (!tud_hid_report(0x01, safe_report, 63)) {
            printf("[USBHID] tud_hid_report error\n");

            // If the report failed to queue, restore the dirty flag 
            // so we try again on the next loop iteration.
            critical_section_enter_blocking(&report_cs);
            report_dirty = true;
            critical_section_exit(&report_cs);
        }
    }
}

// Controller put on its charging dock: disconnect it to save its battery, and in
// NS mode optionally put the Switch to sleep. (upstream 2e79733, 3fa663e)
// Acts only on the moment the dock bit turns on while the controller is already
// connected: a bit that reads set from the first frame of a connection (already
// docked, or a controller that reports it all the time) must never fire, or every
// reconnect would end in a sleep/disconnect loop.
// Kept out of RAM (on_bt_data below is __not_in_flash_func): RAM code comes out
// of the heap that PC mode's opus needs.
static __noinline bool dock_disconnect(uint8_t status1) {
    constexpr uint32_t NEW_CONNECTION_GAP_MS = 1000; // no frames this long = a new connection
    static bool prev_docked = false;
    static uint32_t last_frame_ms = 0;
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    const bool first_frame = last_frame_ms == 0 || now - last_frame_ms > NEW_CONNECTION_GAP_MS;
    last_frame_ms = now;

    const bool docked = (status1 >> 6) & 1;
    const bool placed = docked && !prev_docked && !first_frame;
    prev_docked = docked;
    if (!placed) {
        return false;
    }

    const Config_body &cfg = get_config();
    // NS mode: sleep_on_dock puts the Switch to sleep first; the DualSense is
    // dropped (if disconnect_on_dock) once that button sequence is done.
    if (is_switch_pro_mode() && cfg.sleep_on_dock && switch_pro_sleep_console(cfg.disconnect_on_dock)) {
        printf("[BT] Dock detect (status1=0x%02X), console sleep\n", status1);
        return false;
    }
    // No sleep sequence (off, or the console is not reading input): still honour
    // disconnect_on_dock.
    if (!cfg.disconnect_on_dock || !bt_disconnect()) {
        return false;
    }
    printf("[BT] Dock detect (status1=0x%02X), disconnect\n", status1);
    return true;
}

void __not_in_flash_func(on_bt_data)(CHANNEL_TYPE channel, uint8_t *data, uint16_t len) {
    // printf("[Main] BT data callback: channel=%u len=%u\n", channel, len);
    if (channel == INTERRUPT && len > 2 && data[1] == 0x31) {
        // Mic audio: controller signals mic payload via bit1 of data[2];
        // the opus-encoded mic frame starts at data+4.
        if ((data[2] >> 1) & 1) {
            if (len >= 4) {
                mic_add_queue(data + 4, len - 4);
            }
            return;
        }
        // Everything below reads up to data + 3 + 63; a shorter frame would read
        // stale bytes past its end (e.g. a false dock bit in data[56]). (upstream 8a25d78)
        if (len < 3 + 63) {
            return;
        }
        const auto *st = reinterpret_cast<const USBGetStateData *>(data + 3);
        mode_toggle_on_input(st->ButtonCreate, st->ButtonOptions, st->ButtonMute);
        switch_wake_on_input(st->ButtonCreate, st->ButtonOptions, st->ButtonTriangle, st->ButtonHome);

        if (dock_disconnect(data[56])) {
            return;
        }

        if (is_switch_pro_mode()) {
            USBGetStateData ds5{};
            memcpy(&ds5, data + 3, sizeof(ds5));
            switch_pro_on_ds5_input(ds5);
            if ((data[56] & 1) != (interrupt_in_data[53] & 1)) {
                set_headset(data[56] & 1);
            }
            memcpy(interrupt_in_data, data + 3, 63);
#if ENABLE_BATT_LED
            battery_led_note_report();
#endif
            return;
        }

        if ((data[56] & 1) != (interrupt_in_data[53] & 1)) {
            set_headset(data[56] & 1);
        }
        if (((data[56] >> 2) & 1) != ((interrupt_in_data[53] >> 2) & 1)) {
            const SetStateData state{
                .AllowMuteLight = 1,
                .MuteLightMode = ((data[56] >> 2) & 1) ? MuteLight::On : MuteLight::Off,
            };
            update_state(state);
        }
        /*if (((data[12] >> 2) & 1) != ((interrupt_in_data[9] >> 2) & 1)) {
            // 如果开启了扬声器静音，这时候再按下麦克风静音，会导致扬声器静音接触。实测有线连接 DS5 也会有这个 bug
            // 有 bug，会导致游戏设置与固件设置冲突。但是实测有线连接在游戏外也不支持开关静音，先不做了。
            const SetStateData state{
                .AllowAudioMute = 1,
                .MicMute = !((interrupt_in_data[56] >> 2) & 1),
            };
            update_state(state);
        }*/

        // Wake-on-PS must observe every BT input report regardless of polling
        // mode: the wake feature has its own state to maintain (button-byte
        // diff for edge detection) and short-circuiting it on non-2 polling
        // modes silently breaks wake while the host is suspended.
        wake_on_bt_input(data + 3, len - 3);
        #ifdef ENABLE_WAKE_HID
        if (!usb_keyboard_only && !usb_reconfiguring) {
            ps_shortcut_tick(data + 3, len - 3);
        }
        #endif

        if (get_config().polling_rate_mode != 2) {
            memcpy(interrupt_in_data, data + 3, 63);
#if ENABLE_BATT_LED
            battery_led_note_report();
#endif
            return;
        }

        // We add the critical section here to avoid any race conditions when writing to the interrupt_in_data buffer,
        // which is shared between the main loop and this callback.
        // The critical section ensures that only one thread can access the buffer at a time,
        // preventing data corruption and ensuring thread safety.
        // We also set the report_dirty flag to true to indicate that new data is available
        //  and needs to be sent in the next interrupt report.
        critical_section_enter_blocking(&report_cs);
        memcpy(interrupt_in_data, data + 3, 63);
        report_dirty = true;
        critical_section_exit(&report_cs);
#if ENABLE_BATT_LED
        battery_led_note_report();
#endif
    }
}

// Invoked when received GET_REPORT control request
// Application must fill buffer report's content and return its length.
// Return zero will cause the stack to STALL request
uint16_t tud_hid_get_report_cb(uint8_t itf, uint8_t report_id, hid_report_type_t report_type, uint8_t *buffer,
                               uint16_t reqlen) {
#ifdef ENABLE_WAKE_HID
    if (itf == usb_keyboard_instance()) {
        if (reqlen >= 8) {
            memset(buffer, 0, 8);
            return 8;
        }
        return 0;
    }
#endif
    (void) itf;
    (void) report_id;
    (void) report_type;
    (void) buffer;
    (void) reqlen;

    if (switch_register_active()) {
        return switch_register_get_report(report_id, buffer, reqlen);
    }

    if (report_id == COMPANION_REPORT_ID && !is_switch_pro_mode()) {
        return companion_feature_get(buffer, reqlen);
    }

    if (is_pico_cmd(report_id)) {
        return pico_cmd_get(report_id, buffer, reqlen);
    }

    if (is_switch_pro_mode()) {
        return switch_pro_get_report(report_id, buffer, reqlen);
    }

    // DSE profiles: while the unlock + prefetch is still in progress, return 0
    // (NAK) for profile reads so the PS app retries rather than caching an
    // empty snapshot. Still kick off the background BT fetch.
    if (dse_is_profile_report(report_id) && !dse_profiles_ready()) {
        get_feature_data(report_id, reqlen);
        return 0;
    }

    std::vector<uint8_t> feature_data = get_feature_data(report_id, reqlen);
    if (!feature_data.empty()) {
        memcpy(buffer, feature_data.data(), feature_data.size());
    }

    return feature_data.empty() ? 0 : feature_data.size();
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void) rhport;
    uint8_t const itf = tu_u16_low(p_request->wIndex); // wInterface
    uint8_t const alt = tu_u16_low(p_request->wValue); // bAlternateSetting

    if (itf == 1) {
        printf("[AUDIO] Set interface Speaker to alternate setting %d\n", alt);
        spk_active = alt;
    }
    if (itf == 2) { // ITF_NUM_AUDIO_STREAMING_IN (microphone)
        printf("[AUDIO] Set interface Microphone to alternate setting %d\n", alt);
        set_mic_active(alt);
    }

    return true;
}

static void forward_output_report(uint8_t const *data, uint16_t len) {
    // An output report with no body has nothing to forward. (upstream 706828e)
    if (len == 0) {
        return;
    }
    uint8_t outputData[78]{};
    outputData[0] = 0x31;
    outputData[1] = reportSeqCounter << 4;
    reportSeqCounter = (reportSeqCounter + 1) & 0x0F;
    outputData[2] = 0x10;
    SetStateData state{};
    // A short report fills only what it carries; the rest stays zero instead
    // of being read from past the end of the transfer.
    memcpy(&state, data, len < sizeof(SetStateData) ? len : sizeof(SetStateData));

    const auto &config = get_config();
    if (config.trigger_reduce > 0) {
        state.AllowMotorPowerLevel = 1;
        state.TriggerMotorPowerReduction = config.trigger_reduce;
    }
    if (config.speaker_gain > 0) {
        state.AllowAudioControl2 = 1;
        state.SpeakerCompPreGain = config.speaker_gain;
    }
    if (config.mic_select != 0) {
        state.AllowAudioControl = 1;
        state.MicSelect = config.mic_select;
        state.NoiseCancelEnable = 1;
    }
    // Linux hid-playstation sends AudioControl 0 / 0x30 on every headset
    // plug/unplug; with NoiseCancelEnable cleared the speaker is attenuated,
    // so keep it set here too. (upstream 77d378e)
    if (state.AllowAudioControl) {
        state.NoiseCancelEnable = 1;
    }
    if (config.lock_volume) {
        state.AllowHeadphoneVolume = 0;
        state.AllowMicVolume = 0;
        state.AllowSpeakerVolume = 0;
        state.AllowAudioMute = 0;
        state.AllowMuteLight = 0;
    }

    memcpy(outputData + 3, &state, sizeof(SetStateData));
    bt_write(outputData, sizeof(outputData));
#if ENABLE_VERBOSE
    printf_hexdump(outputData, sizeof(outputData));
#endif
}

// Invoked when received SET_REPORT control request or
// received data on OUT endpoint ( Report ID = 0, Type = 0 )
void tud_hid_set_report_cb(uint8_t itf, uint8_t report_id, hid_report_type_t report_type, uint8_t const *buffer,
                           uint16_t bufsize) {
#ifdef ENABLE_WAKE_HID
    if (itf == usb_keyboard_instance()) {
        // Drop keyboard SET_REPORT (host LED state).
        return;
    }
#endif
    (void) itf;
    (void) report_id;
    (void) report_type;
    (void) buffer;
    (void) bufsize;

    if (switch_register_active()) {
        switch_register_hid_out(report_id, buffer, bufsize);
        return;
    }

    if (report_id == COMPANION_REPORT_ID && !is_switch_pro_mode()) {
        companion_feature_set(buffer, bufsize);
        return;
    }

    if (is_pico_cmd(report_id)) {
#if ENABLE_VERBOSE
        printf("[HID] Receive 0xf6 setting config, funcid:0x%02X\n", buffer[0]);
#endif
        pico_cmd_set(report_id, buffer, bufsize);
        return;
    }

    if (is_switch_pro_mode()) {
        switch_pro_handle_hid_out(report_id, buffer, bufsize);
        return;
    }

    // Output report 0x02 arrives on the interrupt OUT endpoint (report_id 0,
    // the id in buffer[0]) or, e.g. from HidD_SetOutputReport, as SET_REPORT
    // on the control pipe (report_id 2, TinyUSB has stripped the id). (upstream 97d2c15)
    if (report_id == 0 && bufsize > 0 && buffer[0] == 0x02) {
        forward_output_report(buffer + 1, bufsize - 1);
    } else if (report_type == HID_REPORT_TYPE_OUTPUT && report_id == 0x02) {
        forward_output_report(buffer, bufsize);
    }
    if (report_id == 0x80 ||
        // DSE: Write Profile Block
        report_id == 0x60 ||
        report_id == 0x62 ||
        report_id == 0x61) {
        // set_feature_data(report_id, const_cast<uint8_t *>(buffer), bufsize);
    }
}

int main() {
#if SYS_CLOCK_KHZ != 150000
    vreg_set_voltage(VREG_VOLTAGE_1_20);
    sleep_ms(1000);
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);
#endif

    board_init();
    config_load();
#if !ENABLE_SERIAL
    usb_keyboard_only = wake_enabled();
#endif
    tusb_rhport_init_t dev_init = {
        .role = TUSB_ROLE_DEVICE,
        .speed = TUSB_SPEED_FULL
    };
    tusb_init(BOARD_TUD_RHPORT, &dev_init);
#if !ENABLE_SERIAL
    // Switch Pro mode stays on the bus without a controller (see bt.cpp).
    if (!usb_keyboard_only && !is_switch_pro_mode()) {
        sleep_ms(150);
        tud_disconnect();
    }
#endif
    board_init_after_tusb();
#if ENABLE_SERIAL
    stdio_usb_init();
    while (!stdio_usb_connected()) {
        tud_task();
    }
    sleep_ms(150);
#endif

    if (cyw43_arch_init()) {
        // Returning here hangs the board (the watchdog isn't armed yet) until
        // it is unplugged; reboot instead so the next boot retries. (upstream 511a34a)
        printf("Failed to initialize CYW43, rebooting\n");
        sleep_ms(500);
        watchdog_reboot(0, 0, 0);
        while (true) {
            tight_loop_contents();
        }
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);

#ifdef CYW43_WL_GPIO_SMPS_PIN
    cyw43_arch_gpio_put(CYW43_WL_GPIO_SMPS_PIN, true);
#endif

#if ENABLE_BATT_LED
    battery_led_init();
#endif

#if !ENABLE_SERIAL
    if (watchdog_caused_reboot()) {
        printf("Rebooted by Watchdog!\n");
        // 当崩溃重启以后，闪三下灯
        for (int i = 0; i < 6; i++) {
            if (i % 2 == 0) {
                cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);
            } else {
                cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);
            }
            sleep_ms(500);
        }
    } else {
        printf("Clean boot\n");
    }
#endif

    // Initialize the critical section for the report buffer
    critical_section_init(&report_cs);
    wake_init();
    switch_pro_init();

    gpio_on_disconnect();

    bt_init();
    bt_register_data_callback(on_bt_data);

    audio_init();

#if !ENABLE_SERIAL
    watchdog_enable(1000, true);
#endif

    while (1) {
#if !ENABLE_SERIAL
        watchdog_update();
#endif
        cyw43_arch_poll();
        tud_task();
        wake_task();
        audio_loop();
#if ENABLE_DEBUG
        debug_log_core1_stack_usage();
#endif
        if (switch_register_active()) {
            switch_register_task();
        } else if (is_switch_pro_mode()) {
            switch_pro_task();
        } else {
            interrupt_loop();
        }
#if ENABLE_BATT_LED
        battery_led_tick();
#endif
        button_check();
        mode_toggle_task();
        switch_wake_task();
        companion_task();
#if DS5_BLE_SCAN
        ble_scan_task();
#endif
        bt_inquiring_led();
        dse_task();
    }
}
