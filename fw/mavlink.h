// MAVLink 2, just what the search payload needs: talk to a PX4 / ArduPilot flight controller
// over a serial port (its TELEM port set to MAVLink 2, 115200 baud), no library.
//
// A frame: 0xFD, payload length, incompat flags, compat flags, sequence, system id,
// component id, message id (3 bytes, little-endian), the payload, a CRC-16/MCRF4XX (X.25)
// over everything after 0xFD plus the message's CRC_EXTRA byte, and 13 signature bytes if
// incompat flag 1 is set (read past, not checked). Senders drop trailing zero bytes of the
// payload; the receiver here puts them back, so a payload is always its full length.
//
// Received (anything else, including MAVLink 1 frames, is skipped):
//   HEARTBEAT (0)              the autopilot's armed flag and that it's alive
//   GLOBAL_POSITION_INT (33)   lat/lon (1e-7 deg), relative_alt (mm), hdg (0.01 deg)
//   COMMAND_LONG (76)          commands for the payload (fw/sar.c)
// Sent: HEARTBEAT, COMMAND_ACK (77), STATUSTEXT (253: the alerts, which QGroundControl and
// Mission Planner show and read aloud).
// No MMIO here: the includer defines MAV_PUTC(c), and fw/test_sar.py runs this on the PC
// against sar/mavlink_lite.py and pymavlink.
#pragma once
#include <stdint.h>

#define MAV_STX 0xFD
#define MAV_MSG_HEARTBEAT 0
#define MAV_MSG_GLOBAL_POSITION_INT 33
#define MAV_MSG_COMMAND_LONG 76
#define MAV_MSG_COMMAND_ACK 77
#define MAV_MSG_STATUSTEXT 253
#define MAV_MSG_ESC_STATUS 291                  // PX4: rpm int32[4] at 8, index at 56
#define MAV_MSG_ESC_TELEMETRY_1_TO_4 11030      // ArduPilot: rpm uint16[4] at 24

// full payload lengths and CRC_EXTRA of the messages known here; 0 = unknown
static uint8_t mav_info(uint32_t id, uint8_t *extra) {
    switch (id) {
    case MAV_MSG_HEARTBEAT:           *extra = 50;  return 9;
    case MAV_MSG_GLOBAL_POSITION_INT: *extra = 104; return 28;
    case MAV_MSG_COMMAND_LONG:        *extra = 152; return 33;
    case MAV_MSG_COMMAND_ACK:         *extra = 143; return 10;
    case MAV_MSG_STATUSTEXT:          *extra = 83;  return 54;
    case MAV_MSG_ESC_STATUS:          *extra = 10;  return 57;
    case MAV_MSG_ESC_TELEMETRY_1_TO_4: *extra = 144; return 44;
    default: return 0;
    }
}

static uint16_t mav_crc(uint16_t crc, uint8_t b) {
    uint8_t t = b ^ (uint8_t)crc;
    t ^= (uint8_t)(t << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

typedef struct {
    uint8_t  st;               // 0 hunting for 0xFD, 1 header, 2 payload, 3 CRC, 4 signature
    uint8_t  n;                // bytes of the current part so far
    uint8_t  hdr[9];           // len, incompat, compat, seq, sysid, compid, msgid x3
    uint8_t  pay[255];
    uint8_t  crc_lo;
    uint16_t crc;
    // the last good message
    uint32_t msgid;
    uint8_t  sysid, compid, len;
    uint32_t n_ok, n_bad;      // good frames of known messages, CRC failures
} mav_rx_t;

static uint32_t mav_u32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t mav_u16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

// one byte in; 1 when it completes a good frame of a known message (then rx->pay holds the
// payload at full length, zero-filled, and msgid/sysid/compid are set)
static int mav_rx_byte(mav_rx_t *rx, uint8_t b) {
    switch (rx->st) {
    case 0:
        if (b == MAV_STX) { rx->st = 1; rx->n = 0; rx->crc = 0xFFFF; }
        return 0;
    case 1:
        rx->hdr[rx->n++] = b;
        rx->crc = mav_crc(rx->crc, b);
        if (rx->n == 9) { rx->n = 0; rx->st = rx->hdr[0] ? 2 : 3; }
        return 0;
    case 2:
        rx->pay[rx->n++] = b;
        rx->crc = mav_crc(rx->crc, b);
        if (rx->n == rx->hdr[0]) { rx->n = 0; rx->st = 3; }
        return 0;
    case 3:
        if (rx->n == 0) { rx->crc_lo = b; rx->n = 1; return 0; }
        {
            uint8_t extra;
            uint32_t id = rx->hdr[6] | (uint32_t)rx->hdr[7] << 8 | (uint32_t)rx->hdr[8] << 16;
            uint8_t full = mav_info(id, &extra);
            int ok = 0;
            if (full) {
                uint16_t c = mav_crc(rx->crc, extra);
                if (c == (uint16_t)(rx->crc_lo | b << 8) && rx->hdr[0] <= full) {
                    for (uint32_t i = rx->hdr[0]; i < full; i++) rx->pay[i] = 0;
                    rx->msgid = id; rx->sysid = rx->hdr[4]; rx->compid = rx->hdr[5]; rx->len = full;
                    rx->n_ok++;
                    ok = 1;
                } else {
                    rx->n_bad++;
                }
            }
            rx->n = 0;
            rx->st = (rx->hdr[1] & 1) ? 4 : 0;
            return ok;
        }
    default:                    // the signature: 13 bytes, not checked
        if (++rx->n == 13) rx->st = 0;
        return 0;
    }
}

// ---- sending ------------------------------------------------------------------------------
static uint8_t mav_seq, mav_sysid = 1, mav_compid = 100;   // MAV_COMP_ID_CAMERA

static void mav_send(uint32_t msgid, const uint8_t *pay, uint8_t len) {
    uint8_t extra = 0;
    mav_info(msgid, &extra);
    uint8_t h[9] = {len, 0, 0, mav_seq++, mav_sysid, mav_compid,
                    (uint8_t)msgid, (uint8_t)(msgid >> 8), (uint8_t)(msgid >> 16)};
    uint16_t crc = 0xFFFF;
    MAV_PUTC(MAV_STX);
    for (int i = 0; i < 9; i++) { MAV_PUTC(h[i]); crc = mav_crc(crc, h[i]); }
    for (int i = 0; i < len; i++) { MAV_PUTC(pay[i]); crc = mav_crc(crc, pay[i]); }
    crc = mav_crc(crc, extra);
    MAV_PUTC((uint8_t)crc);
    MAV_PUTC((uint8_t)(crc >> 8));
}


// HEARTBEAT as an onboard camera payload: MAV_TYPE_CAMERA (30), MAV_AUTOPILOT_INVALID (8),
// MAV_STATE_ACTIVE (4), MAVLink version 3
static void mav_heartbeat(void) {
    static const uint8_t p[9] = {0, 0, 0, 0, 30, 8, 0, 4, 3};
    mav_send(MAV_MSG_HEARTBEAT, p, 9);
}

// COMMAND_ACK: command, result (0 accepted, 1 temporarily rejected, 2 denied, 3 unsupported,
// 4 failed), to the sender
static void mav_ack(uint16_t cmd, uint8_t result, uint8_t to_sys, uint8_t to_comp) {
    uint8_t p[10] = {(uint8_t)cmd, (uint8_t)(cmd >> 8), result, 0, 0, 0, 0, 0, to_sys, to_comp};
    mav_send(MAV_MSG_COMMAND_ACK, p, 10);
}

// STATUSTEXT: severity (2 critical, 4 warning, 6 info), text up to 50 characters
static void mav_text(uint8_t sev, const char *s) {
    uint8_t p[54];
    p[0] = sev;
    int i = 0;
    for (; i < 50 && s[i]; i++) p[1 + i] = (uint8_t)s[i];
    for (; i < 53; i++) p[1 + i] = 0;
    mav_send(MAV_MSG_STATUSTEXT, p, 54);
}

// a COMMAND_LONG float parameter (IEEE single) rounded to the nearest integer, without the
// soft-float library: values beyond +-2^30 saturate, NaN reads 0
static int32_t mav_f2i(const uint8_t *p) {
    uint32_t b = mav_u32(p);
    int32_t e = (int32_t)((b >> 23) & 0xFF) - 127;
    uint32_t m = (b & 0x7FFFFF) | 0x800000;
    int32_t v;
    if (e < -1 || ((b >> 23) & 0xFF) == 0xFF) v = 0;
    else if (e > 29) v = 1 << 30;
    else if (e >= 23) v = (int32_t)(m << (e - 23));
    else v = (int32_t)((m + (1u << (22 - e))) >> (23 - e));     // round half away from zero
    return (b >> 31) ? -v : v;
}
