#pragma once

#include <cstdint>

namespace grok_ble {

static constexpr const char *kDeviceName = "StackChan-Grok";

// 128-bit UUIDs (standard string form):
// Service: a8e50001-7c3b-4f92-9a1e-5b74c20f8d10
// Ctrl:    a8e50002-7c3b-4f92-9a1e-5b74c20f8d10
// Status:  a8e50003-7c3b-4f92-9a1e-5b74c20f8d10
// NimBLE 128-bit UUIDs are stored little-endian (reversed byte order).
static constexpr uint8_t kSvcUuid128[16] = {
    0x10, 0x8d, 0x0f, 0xc2, 0x74, 0x5b, 0x1e, 0x9a,
    0x92, 0x4f, 0x3b, 0x7c, 0x01, 0x00, 0xe5, 0xa8,
};

static constexpr uint8_t kCtrlChrUuid128[16] = {
    0x10, 0x8d, 0x0f, 0xc2, 0x74, 0x5b, 0x1e, 0x9a,
    0x92, 0x4f, 0x3b, 0x7c, 0x02, 0x00, 0xe5, 0xa8,
};

static constexpr uint8_t kStatusChrUuid128[16] = {
    0x10, 0x8d, 0x0f, 0xc2, 0x74, 0x5b, 0x1e, 0x9a,
    0x92, 0x4f, 0x3b, 0x7c, 0x03, 0x00, 0xe5, 0xa8,
};

static constexpr uint8_t kCtrlMagic   = 0xA5;
static constexpr uint8_t kStatusMagic = 0x5A;
static constexpr uint8_t kProtoVer    = 1;

enum BtnBits : uint8_t {
    BTN_WINK_LEFT   = (1u << 0),
    BTN_WINK_RIGHT  = (1u << 1),
    BTN_MANUAL_MODE = (1u << 2),
    BTN_L3_HELD     = (1u << 3),
    BTN_R3_HELD     = (1u << 4),
};

enum ActionCmd : uint8_t {
    ACT_NONE          = 0,
    ACT_BLINK         = 1,
    ACT_NOD           = 2,
    ACT_BOUNCE_WIGGLE = 3,
    ACT_CENTER_HOME   = 4,
    ACT_EXPR_PREV     = 5,
    ACT_EXPR_NEXT     = 6,
};

enum ExpressionId : uint8_t {
    EXPR_NEUTRAL   = 0,
    EXPR_HAPPY     = 1,
    EXPR_SURPRISED = 2,
    EXPR_CURIOUS   = 3,
    EXPR_ANGRY     = 4,
    EXPR_DROWSY    = 5,
    EXPR_RECOIL    = 6,
    EXPR_PROTECT   = 7,
    EXPR_EXCITED   = 8,
    EXPR_COUNT     = 9,
};

static inline const char *expression_name(uint8_t id) {
    static const char *kNames[EXPR_COUNT] = {
        "NEUTRAL", "HAPPY", "SURPRISED", "CURIOUS", "ANGRY",
        "DROWSY", "RECOIL", "PROTECT", "EXCITED",
    };
    return (id < EXPR_COUNT) ? kNames[id] : "UNKNOWN";
}

struct __attribute__((packed)) CtrlPacket {
    uint8_t magic;       // kCtrlMagic
    uint8_t version;     // kProtoVer
    uint8_t seq;         // monotonic packet counter
    int8_t  pan_x;       // Left stick X [-100..+100] -> neck yaw
    int8_t  tilt_y;      // Left stick Y [-100..+100] -> neck pitch
    int8_t  gaze_x;      // Right stick X [-100..+100] -> eye gaze X
    int8_t  gaze_y;      // Right stick Y [-100..+100] -> eye gaze Y
    uint8_t buttons;     // BtnBits
    uint8_t expr_cmd;    // 0xFF = unchanged, 0..8 = direct set
    uint8_t action_cmd;  // ActionCmd
    uint8_t action_seq;  // increments only on new discrete action
    uint8_t checksum;    // XOR of bytes 0..10
};

struct __attribute__((packed)) StatusPacket {
    uint8_t magic;       // kStatusMagic
    uint8_t version;     // kProtoVer
    uint8_t expr_id;     // ExpressionId
    uint8_t flags;       // bit0: manual_mode, bit1: wifi_online, bit2: head_touched
    int8_t  yaw_deg;     // [-90..+90]
    int8_t  pitch_deg;   // [0..90]
    uint8_t battery_pct; // 0..100 or 255
    uint8_t checksum;    // XOR of bytes 0..6
};

static inline uint8_t xor_checksum(const uint8_t *data, int len) {
    uint8_t x = 0;
    for (int i = 0; i < len; ++i) x ^= data[i];
    return x;
}

static inline bool validate_ctrl(const CtrlPacket &p) {
    if (p.magic != kCtrlMagic || p.version != kProtoVer) return false;
    return p.checksum == xor_checksum(reinterpret_cast<const uint8_t *>(&p), sizeof(CtrlPacket) - 1);
}

static inline void finalize_ctrl(CtrlPacket &p) {
    p.magic = kCtrlMagic;
    p.version = kProtoVer;
    p.checksum = xor_checksum(reinterpret_cast<const uint8_t *>(&p), sizeof(CtrlPacket) - 1);
}

static inline bool validate_status(const StatusPacket &p) {
    if (p.magic != kStatusMagic || p.version != kProtoVer) return false;
    return p.checksum == xor_checksum(reinterpret_cast<const uint8_t *>(&p), sizeof(StatusPacket) - 1);
}

static inline void finalize_status(StatusPacket &p) {
    p.magic = kStatusMagic;
    p.version = kProtoVer;
    p.checksum = xor_checksum(reinterpret_cast<const uint8_t *>(&p), sizeof(StatusPacket) - 1);
}

}  // namespace grok_ble
