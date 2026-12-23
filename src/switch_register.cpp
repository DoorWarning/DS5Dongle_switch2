// Switch 2 registration over USB.
//
// A Switch 2 wakes only for controllers it knows. A Pro Controller 2 becomes known
// when it is plugged in: over USB the two exchange Bluetooth addresses and a key.
// The dongle does the same once: it leaves the bus, comes back as a Pro
// Controller 2 (057E:2069, HID + vendor bulk interface), answers the console's
// requests with the Pico's own Bluetooth address, notes the console's address,
// and returns as the normal Pro Controller. From then on switch_wake.cpp can wake
// the console from the Pico's own address.
//
// The protocol, the reply contents and the descriptors come from
// Pico-NS2-Waker, https://github.com/david419kr/Pico-NS2-Waker
// (src/procon2_handshake.cpp, src/main.cpp, src/usb_descriptors.cpp):
//   MIT License, Copyright (c) 2026 david419kr
//
// Requests:  [command, 0x91, transport, subcommand, len lo, len hi, 0, 0, payload...]
// Replies:   [command, 0x01, transport, subcommand, 0, 0xF8, 0, 0, payload...]
//
// All state is on the heap and exists only during an attempt (PC mode has no RAM
// to spare).

#include "switch_register_usb.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "switch_pro.h"
#include "wake.h"
#include "pico/time.h"

namespace {

constexpr uint32_t DETACH_MS = 250;          // off the bus long enough for the host to notice
constexpr uint32_t NO_REQUEST_MS = 3000;     // a Switch 2 asks within a second or two
constexpr uint32_t TIMEOUT_MS = 12000;
constexpr uint32_t FINISH_GRACE_MS = 250;    // let the last reply go out
constexpr uint32_t RETURN_GRACE_MS = 5000;   // for the normal Pro Controller to enumerate again
constexpr uint32_t INPUT_INTERVAL_MS = 8;

constexpr uint8_t DIR_REQUEST = 0x91;
constexpr uint8_t DIR_REPLY = 0x01;
constexpr uint8_t HEADER = 8;
constexpr uint8_t REPLY_MAX = 80;
constexpr uint8_t HID_REPORT_LEN = 63; // without the report id

enum TraceSource : uint8_t { SRC_BULK = 0, SRC_HID = 1, SRC_CONTROL = 2 };

enum class Phase : uint8_t { Detach, Exchange, Return };

struct Session {
    Phase phase;
    uint32_t phase_ms;
    uint32_t finish_ms; // 0 = not finished yet
    bool request_seen;
    bool have_console;
    bool have_ltk;
    bool confirmed;
    bool finalized;
    uint8_t own_wire[6]; // little-endian, as the console wants it
    uint8_t ltk[16];
    uint8_t feature_mask;
    uint8_t vendor_info[16];
    uint8_t counter;
    uint32_t last_input_ms;
    bool hid_reply_pending;
    uint8_t hid_reply[HID_REPORT_LEN + 1];
    RegisterResult result;
};

Session *session = nullptr;
RegisterResult *finished = nullptr;
uint32_t returned_ms = 0; // 0 = not waiting for the normal controller to come back

uint32_t now_ms() {
    return to_ms_since_boot(get_absolute_time());
}

// --- USB descriptors ---------------------------------------------------------

constexpr uint8_t HID_DESCRIPTOR[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x85, 0x05, 0x05, 0xff, 0x09, 0x01,
    0x15, 0x00, 0x26, 0xff, 0x00, 0x95, 0x3f, 0x75, 0x08, 0x81, 0x02,
    0x85, 0x09, 0x09, 0x01, 0x95, 0x02, 0x81, 0x02, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x15, 0x25, 0x01, 0x95, 0x15, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01,
    0x75, 0x03, 0x81, 0x03, 0x05, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x09, 0x30,
    0x09, 0x31, 0x09, 0x33, 0x09, 0x35, 0x26, 0xff, 0x0f, 0x95, 0x04, 0x75,
    0x0c, 0x81, 0x02, 0xc0, 0x05, 0xff, 0x09, 0x02, 0x26, 0xff, 0x00, 0x95,
    0x34, 0x75, 0x08, 0x81, 0x02, 0x85, 0x02, 0x09, 0x01, 0x95, 0x3f, 0x91,
    0x02, 0xc0,
};

constexpr tusb_desc_device_t DEVICE_DESCRIPTOR = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0xef,
    .bDeviceSubClass = 0x02,
    .bDeviceProtocol = 0x01,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x057e,
    .idProduct = 0x2069,
    .bcdDevice = 0x0001,
    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,
    .bNumConfigurations = 0x01,
};

constexpr uint8_t CONFIG_DESCRIPTOR[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_HID_INOUT_DESC_LEN + TUD_VENDOR_DESC_LEN,
                          TUSB_DESC_CONFIG_ATT_SELF_POWERED, 500),
    TUD_HID_INOUT_DESCRIPTOR(0, 0, HID_ITF_PROTOCOL_NONE, sizeof(HID_DESCRIPTOR), 0x01, 0x81, 64, 4),
    TUD_VENDOR_DESCRIPTOR(1, 0, 0x02, 0x82, 64),
};
static_assert(sizeof(CONFIG_DESCRIPTOR) == TUD_CONFIG_DESC_LEN + TUD_HID_INOUT_DESC_LEN + TUD_VENDOR_DESC_LEN);

constexpr char SERIAL[] = "HEK10000220896";

// Device info: version, serial, VID, PID, colours.
constexpr uint8_t DEVICE_INFO[37] = {
    0x01, 0x00, 'H', 'E', 'K', '1', '0', '0', '0', '0', '2', '2', '0', '8', '9', '6', 0x00, 0x00,
    0x7e, 0x05, 0x69, 0x20, 0x01, 0x06, 0x01, 0x23, 0x23, 0x23, 0xa0, 0xa0, 0xa0, 0xe6, 0xe6, 0xe6,
    0x32, 0x32, 0x32,
};

// --- AES-128 (one block, encrypt only) ---------------------------------------

constexpr uint8_t SBOX[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
};

uint8_t xtime(uint8_t v) {
    return static_cast<uint8_t>((v << 1) ^ ((v & 0x80) ? 0x1b : 0));
}

void aes128_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]) {
    uint8_t rk[16];
    uint8_t s[16];
    memcpy(rk, key, 16);
    for (int i = 0; i < 16; i++) {
        s[i] = in[i] ^ rk[i];
    }
    uint8_t rcon = 1;
    for (int round = 1; round <= 10; round++) {
        // SubBytes + ShiftRows
        uint8_t t[16];
        for (int c = 0; c < 4; c++) {
            for (int r = 0; r < 4; r++) {
                t[c * 4 + r] = SBOX[s[((c + r) % 4) * 4 + r]];
            }
        }
        if (round < 10) { // MixColumns
            for (int c = 0; c < 4; c++) {
                uint8_t *p = t + c * 4;
                const uint8_t all = p[0] ^ p[1] ^ p[2] ^ p[3];
                const uint8_t first = p[0];
                p[0] ^= all ^ xtime(p[0] ^ p[1]);
                p[1] ^= all ^ xtime(p[1] ^ p[2]);
                p[2] ^= all ^ xtime(p[2] ^ p[3]);
                p[3] ^= all ^ xtime(p[3] ^ first);
            }
        }
        // Next round key
        rk[0] ^= SBOX[rk[13]] ^ rcon;
        rk[1] ^= SBOX[rk[14]];
        rk[2] ^= SBOX[rk[15]];
        rk[3] ^= SBOX[rk[12]];
        for (int i = 4; i < 16; i++) {
            rk[i] ^= rk[i - 4];
        }
        rcon = xtime(rcon);
        for (int i = 0; i < 16; i++) {
            s[i] = t[i] ^ rk[i];
        }
    }
    memcpy(out, s, 16);
}

void reverse16(const uint8_t in[16], uint8_t out[16]) {
    for (int i = 0; i < 16; i++) {
        out[i] = in[15 - i];
    }
}

// --- Console requests --------------------------------------------------------

constexpr uint8_t KEY_B1[16] = { // the controller's half of the key, the same on every controller
    0x5c, 0xf6, 0xee, 0x79, 0x2c, 0xdf, 0x05, 0xe1, 0xba, 0x2b, 0x63, 0x25, 0xc4, 0x1a, 0x5f, 0x10,
};

uint32_t get_u32(const uint8_t *p) {
    return p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

void put_u32(uint8_t *p, uint32_t v) {
    for (int i = 0; i < 4; i++) {
        p[i] = static_cast<uint8_t>(v >> (8 * i));
    }
}

void trace(TraceSource source, uint8_t command, uint8_t subcommand) {
    session->request_seen = true;
    RegisterResult &r = session->result;
    if (r.trace_len < REGISTER_TRACE_MAX) {
        uint8_t *entry = r.trace[r.trace_len++];
        entry[0] = source;
        entry[1] = command;
        entry[2] = subcommand;
    }
}

// The controller's flash: only the blocks a console reads while registering.
void flash_block(uint32_t address, uint8_t out[0x40]) {
    static constexpr uint8_t KEY[] = {
        0x8c, 0xce, 0xda, 0x41, 0x5e, 0xff, 0x4a, 0x3b, 0xa9, 0x91, 0xde, 0x3b, 0x62, 0x57, 0x0a, 0xbb,
    };
    static constexpr uint8_t STICK_PREFIX[0x28] = {
        0x01, 0xad, 0xd9, 0x9a, 0x55, 0x56, 0x65, 0xa0, 0x00, 0x0a, 0xa0, 0x00, 0x0a, 0xe2, 0x20, 0x0e,
        0xe2, 0x20, 0x0e, 0x9a, 0xad, 0xd9, 0x9a, 0xad, 0xd9, 0x0a, 0xa5, 0x50, 0x0a, 0xa5, 0x50, 0x2f,
        0xf6, 0x62, 0x2f, 0xf6, 0x62, 0x0a, 0xff, 0xff,
    };
    static constexpr uint8_t STICK_LEFT[9] = {0xaa, 0x27, 0x82, 0x6a, 0x96, 0x5f, 0x33, 0x66, 0x62};
    static constexpr uint8_t STICK_RIGHT[9] = {0x4e, 0x98, 0x84, 0xee, 0xa5, 0x65, 0x4c, 0x06, 0x64};
    static constexpr uint8_t MOTION[0x18] = {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xd5, 0x30, 0xa3, 0xb9, 0x96, 0x95, 0xdc, 0x3d, 0x59, 0x3b, 0x1d, 0x41,
    };
    static constexpr char BOARD_SERIAL[] = "17152528LD1743101";
    static constexpr uint8_t BOARD_20[] = {0x01, 0x02, 0x02, 0x02};
    static constexpr uint8_t BOARD_30[] = {0x03, 0x02, 0x04, 0x01, 0x05, 0x02, 0x06, 0x02, 0x07, 0x02};
    static constexpr uint8_t USER[] = {0x02, 0x00, 0x02, 0x00, 0x01, 0x00, 0x11, 0x03};

    memset(out, 0xff, 0x40);
    switch (address) {
        case 0x13000:
            memcpy(out, DEVICE_INFO, sizeof(DEVICE_INFO));
            out[0x10] = 0xff;
            out[0x11] = 0xff;
            break;
        case 0x13040:
            memcpy(out, KEY, sizeof(KEY));
            break;
        case 0x13080:
        case 0x130c0:
            memcpy(out, STICK_PREFIX, sizeof(STICK_PREFIX));
            memcpy(out + 0x28, address == 0x13080 ? STICK_LEFT : STICK_RIGHT, 9);
            break;
        case 0x13100:
            memset(out, 0, 0x40);
            memcpy(out, MOTION, sizeof(MOTION));
            break;
        case 0x13e00:
            memset(out, 0, 0x40);
            memcpy(out, BOARD_SERIAL, sizeof(BOARD_SERIAL) - 1);
            memcpy(out + 0x20, BOARD_20, sizeof(BOARD_20));
            memcpy(out + 0x30, BOARD_30, sizeof(BOARD_30));
            break;
        case 0x1fb000:
            memcpy(out, USER, sizeof(USER));
            break;
        case 0x13060:
        case 0x1fc000:
        case 0x1fc040:
        case 0x1fc080:
            break;
        default:
            memset(out, 0, 0x40);
            break;
    }
}

bool address_usable(const uint8_t addr[6]) {
    bool zero = true;
    bool ones = true;
    for (int i = 0; i < 6; i++) {
        zero = zero && addr[i] == 0x00;
        ones = ones && addr[i] == 0xff;
    }
    return !zero && !ones;
}

// Returns the reply length, 0 when the data is not a request.
uint8_t handle_request(TraceSource source, const uint8_t *req, uint16_t size, uint8_t out[REPLY_MAX]) {
    if (size < HEADER || req[1] != DIR_REQUEST) {
        return 0;
    }
    const uint8_t cmd = req[0];
    const uint8_t sub = req[3];
    trace(source, cmd, sub);

    memset(out, 0, REPLY_MAX);
    out[0] = cmd;
    out[1] = DIR_REPLY;
    out[2] = req[2];
    out[3] = sub;
    out[5] = 0xf8;

    // [8] of a request without payload reads as 0.
    const uint8_t arg = size > HEADER ? req[8] : 0;
    const auto fixed = [out](const uint8_t *data, uint8_t len) -> uint8_t {
        memcpy(out + HEADER, data, len);
        return HEADER + len;
    };

    switch (cmd) {
        case 0x01:
            if (sub == 0x0c) {
                static constexpr uint8_t DATA[] = {0x61, 0x12, 0x50, 0x10};
                return fixed(DATA, sizeof(DATA));
            }
            break;

        case 0x02: // flash access
            if (size < 16) {
                break;
            }
            if (sub == 0x01) {
                const uint32_t address = get_u32(req + 12);
                out[8] = 0x40;
                put_u32(out + 12, address);
                flash_block(address, out + 16);
                return 0x50;
            }
            if (sub == 0x04) {
                const uint32_t address = get_u32(req + 12);
                const uint32_t offset = address & 0x3f;
                const uint32_t len = std::min<uint32_t>(req[8], 0x40);
                uint8_t block[0x40];
                flash_block(address & ~0x3fu, block);
                put_u32(out + 8, len);
                put_u32(out + 12, address);
                memcpy(out + 16, block + offset, std::min<uint32_t>(len, 0x40 - offset));
                return 16 + len;
            }
            if (sub == 0x02 || sub == 0x05) {
                return fixed(req + 8, 8);
            }
            if (sub == 0x03) {
                out[5] = 0x78;
                return fixed(req + 8, 4);
            }
            break;

        case 0x03:
            // 03 91 00 0d 00 08 00 00 01 00 <console address, reversed>
            if (sub == 0x0d && size >= 16 && address_usable(req + 10)) {
                memcpy(session->result.console_addr, req + 10, 6);
                session->have_console = true;
            }
            if (sub == 0x03 || sub == 0x0d || sub == 0x0f) {
                out[8] = sub == 0x0f ? 0x05 : sub == 0x0d ? 0x01 : (size > HEADER ? arg : 0x01);
                return 12;
            }
            break;

        case 0x07:
            if (sub == 0x01) {
                return 9;
            }
            break;

        case 0x0b: // battery
            if (sub == 0x03) {
                out[8] = 0xd8; // 3800 mV
                out[9] = 0x0e;
                return 12;
            }
            if (sub == 0x04) {
                out[8] = 0x34;
                out[10] = 0x83;
                return 12;
            }
            if (sub == 0x06) {
                out[8] = 0x11;
                return 12;
            }
            break;

        case 0x0c: // features
            if (sub == 0x01) {
                if (arg & 0x01) out[12] = 0x07; // buttons
                if (arg & 0x02) out[13] = 0x07; // sticks
                if (arg & 0x04) out[14] = 0x01; // motion
                if (arg & 0x10) out[16] = 0x01; // mouse
                if (arg & 0x20) out[17] = 0x03; // rumble
                return 20;
            }
            if (sub == 0x06) {
                out[12] = 0x02;
                out[17] = 0x50;
                return 48;
            }
            return 12;

        case 0x10:
            if (sub == 0x01) { // firmware version
                static constexpr uint8_t DATA[] = {
                    0x02, 0x01, 0x04, 0x02, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x02, 0x03, 0x00,
                };
                return fixed(DATA, sizeof(DATA));
            }
            break;

        case 0x11:
            if (sub == 0x01) {
                static constexpr uint8_t DATA[] = {0x03, 0x00, 0x00, 0x00};
                return fixed(DATA, sizeof(DATA));
            }
            if (sub == 0x03) {
                static constexpr uint8_t DATA[] = {
                    0x01, 0xc0, 0x03, 0x00, 0x00, 0xe7, 0xd0, 0x1c, 0x3b, 0x79, 0x22, 0xa0, 0x3a, 0x0a, 0xe8,
                    0x9c, 0x42, 0x58, 0xa0, 0x0b, 0x42, 0x0a, 0xe8, 0x9c, 0x41, 0x58, 0xa0, 0x0b, 0x41,
                };
                return fixed(DATA, sizeof(DATA));
            }
            break;

        case 0x15: // pairing
            out[8] = 0x01;
            if (sub == 0x01) { // address exchange: this is what the console remembers
                out[9] = 0x04;
                out[10] = 0x01;
                memcpy(out + 11, session->own_wire, 6);
                return 17;
            }
            if (sub == 0x04) { // key = console's half XOR controller's half
                if (size >= HEADER + 17 && arg == 0x00) {
                    for (int i = 0; i < 16; i++) {
                        session->ltk[i] = req[9 + i] ^ KEY_B1[i];
                    }
                    session->have_ltk = true;
                }
                memcpy(out + 9, KEY_B1, 16);
                return 25;
            }
            if (sub == 0x02) { // prove we have the key
                if (session->have_ltk && size >= HEADER + 17 && arg == 0x00) {
                    uint8_t key[16];
                    uint8_t challenge[16];
                    reverse16(session->ltk, key);
                    reverse16(req + 9, challenge);
                    aes128_encrypt(key, challenge, out + 9);
                    session->confirmed = true;
                }
                return 25;
            }
            if (sub == 0x03) {
                session->finalized = session->confirmed;
            }
            return 9;

        case 0x16:
            if (sub == 0x01) {
                return 32;
            }
            break;

        case 0x18:
            if (sub == 0x01) {
                static constexpr uint8_t DATA[] = {0x00, 0x00, 0x40, 0xf0, 0x00, 0x00, 0x60, 0x00};
                return fixed(DATA, sizeof(DATA));
            }
            break;

        default:
            break;
    }
    return HEADER; // plain acknowledgement
}

void build_input(uint8_t out[HID_REPORT_LEN]) {
    memset(out, 0, HID_REPORT_LEN);
    out[0] = session->counter++;
    out[1] = 0x23; // USB power, full
    // Two centred 12-bit sticks
    for (int offset : {5, 8}) {
        out[offset] = 0x00;
        out[offset + 1] = 0x08;
        out[offset + 2] = 0x80;
    }
    out[11] = 0x30;
}

void poll_bulk() {
    uint8_t request[64];
    while (tud_vendor_available() > 0) {
        const uint32_t n = tud_vendor_read(request, sizeof(request));
        if (n == 0) {
            return;
        }
        uint8_t reply[REPLY_MAX];
        const uint8_t len = handle_request(SRC_BULK, request, static_cast<uint16_t>(n), reply);
        // The TX FIFO holds 64 bytes and a flash reply is 80: writing a full FIFO
        // moves it to the endpoint, which makes room for the rest.
        uint32_t sent = 0;
        while (sent < len) {
            const uint32_t written = tud_vendor_write(reply + sent, len - sent);
            if (written == 0) {
                printf("[Register] reply truncated at %lu of %u\n", static_cast<unsigned long>(sent), len);
                break;
            }
            sent += written;
        }
        if (len > 0) {
            tud_vendor_write_flush();
        }
    }
}

void detach() {
    wake_note_usb_reconnect(); // the bus going quiet is not the host going to sleep
    switch_pro_usb_reset();
    tud_disconnect();
}

void finish(uint32_t now) {
    RegisterResult &r = session->result;
    r.outcome = !session->request_seen ? RegisterOutcome::NoRequest
              : !session->have_console ? RegisterOutcome::TimedOut
              : !session->finalized    ? RegisterOutcome::AddressOnly
                                       : RegisterOutcome::Registered;
    printf("[Register] outcome=%u requests=%u\n", static_cast<unsigned>(r.outcome), r.trace_len);
    detach();
    session->phase = Phase::Return;
    session->phase_ms = now;
}

} // namespace

bool switch_register_active() {
    return session != nullptr;
}

bool switch_register_busy() {
    if (session != nullptr) {
        return true;
    }
    if (returned_ms != 0 && now_ms() - returned_ms >= RETURN_GRACE_MS) {
        returned_ms = 0;
    }
    return returned_ms != 0;
}

bool switch_register_start(const uint8_t own_addr[6]) {
    if (switch_register_busy() || !address_usable(own_addr)) {
        return false;
    }
    auto *s = static_cast<Session *>(calloc(1, sizeof(Session)));
    if (s == nullptr) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        s->own_wire[i] = own_addr[5 - i];
    }
    s->phase = Phase::Detach;
    s->phase_ms = now_ms();
    detach();
    session = s;
    printf("[Register] start\n");
    return true;
}

void switch_register_task() {
    if (session == nullptr) {
        return;
    }
    const uint32_t now = now_ms();
    const uint32_t elapsed = now - session->phase_ms;
    switch (session->phase) {
        case Phase::Detach:
            if (elapsed >= DETACH_MS) {
                session->phase = Phase::Exchange;
                session->phase_ms = now;
                tud_connect();
            }
            return;

        case Phase::Exchange:
            poll_bulk();
            if (session->finalized && session->finish_ms == 0) {
                session->finish_ms = now;
            }
            if ((session->finish_ms != 0 && now - session->finish_ms >= FINISH_GRACE_MS) ||
                (!session->request_seen && elapsed >= NO_REQUEST_MS) || elapsed >= TIMEOUT_MS) {
                finish(now);
                return;
            }
            if (!tud_hid_ready()) {
                return;
            }
            if (session->hid_reply_pending) {
                session->hid_reply_pending = false;
                tud_hid_report(session->hid_reply[0], session->hid_reply + 1, HID_REPORT_LEN);
            } else if (now - session->last_input_ms >= INPUT_INTERVAL_MS) {
                session->last_input_ms = now;
                uint8_t report[HID_REPORT_LEN];
                build_input(report);
                tud_hid_report(0x09, report, sizeof(report));
            }
            return;

        case Phase::Return:
            if (elapsed >= DETACH_MS) {
                free(finished);
                finished = static_cast<RegisterResult *>(malloc(sizeof(RegisterResult)));
                if (finished != nullptr) {
                    *finished = session->result;
                }
                free(session);
                session = nullptr; // descriptors are the normal Pro Controller's again
                returned_ms = now;
                tud_connect();
            }
            return;
    }
}

bool switch_register_take_result(RegisterResult &out) {
    if (finished == nullptr) {
        return false;
    }
    out = *finished;
    free(finished);
    finished = nullptr;
    return true;
}

const uint8_t *switch_register_device_descriptor() {
    return reinterpret_cast<const uint8_t *>(&DEVICE_DESCRIPTOR);
}

const uint8_t *switch_register_config_descriptor() {
    return CONFIG_DESCRIPTOR;
}

const uint8_t *switch_register_hid_descriptor() {
    return HID_DESCRIPTOR;
}

const char *switch_register_string(uint8_t index) {
    switch (index) {
        case 1: return "Nintendo";
        case 2: return "Switch 2 Pro Controller";
        case 3: return SERIAL;
        default: return nullptr;
    }
}

// Before it uses the bulk endpoints the console asks for device info (0x03) and
// the controller's address (0x02), and sends 0x04. A stall here ends the attempt.
bool switch_register_vendor_control(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request) {
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }
    if (request->bmRequestType_bit.recipient != TUSB_REQ_RCPT_DEVICE) {
        return false;
    }
    trace(SRC_CONTROL, request->bRequest, request->bmRequestType);
    if (request->bmRequestType_bit.direction == TUSB_DIR_IN) {
        if (request->wValue != 0 || request->wIndex != 0) {
            return false;
        }
        if (request->bRequest == 0x03) {
            static constexpr auto INFO = [] {
                struct { uint8_t b[64]; } info{};
                for (int i = 0; i < 64; i++) {
                    info.b[i] = i < static_cast<int>(sizeof(DEVICE_INFO)) ? DEVICE_INFO[i] : 0xff;
                }
                return info;
            }();
            return tud_control_xfer(rhport, request, const_cast<uint8_t *>(INFO.b), sizeof(INFO.b));
        }
        if (request->bRequest == 0x02) {
            static constexpr uint8_t DATA[10] = {0x02, 0x01, 0x04, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x02, 0x03};
            memcpy(session->vendor_info, DATA, sizeof(DATA));
            memcpy(session->vendor_info + 10, session->own_wire, 6);
            return tud_control_xfer(rhport, request, session->vendor_info, sizeof(session->vendor_info));
        }
        return false;
    }
    if (request->bRequest == 0x04 && request->wLength == 0) {
        return tud_control_status(rhport, request);
    }
    return false;
}

void switch_register_hid_out(uint8_t report_id, const uint8_t *buffer, uint16_t len) {
    if (session == nullptr || len == 0) {
        return;
    }
    uint8_t request[64]{};
    uint16_t size = 0;
    if (report_id != 0) {
        request[size++] = report_id;
    }
    const uint16_t n = std::min<uint16_t>(len, sizeof(request) - size);
    memcpy(request + size, buffer, n);
    size += n;
    uint8_t reply[REPLY_MAX];
    if (handle_request(SRC_HID, request, size, reply) > 0) {
        memcpy(session->hid_reply, reply, sizeof(session->hid_reply));
        session->hid_reply_pending = true;
    }
}

uint16_t switch_register_get_report(uint8_t report_id, uint8_t *buffer, uint16_t reqlen) {
    if (session == nullptr || (report_id != 0x05 && report_id != 0x09)) {
        return 0;
    }
    uint8_t report[HID_REPORT_LEN];
    build_input(report);
    const uint16_t n = std::min<uint16_t>(reqlen, sizeof(report));
    memcpy(buffer, report, n);
    return n;
}
