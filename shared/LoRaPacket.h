/**
 * @file LoRaPacket.h
 * @brief Shared packet definitions for the RC link protocol.
 *
 *  The same byte layout is used over both LoRa and WiFi/UDP —
 *  the transport is transparent to the packet format.
 *
 *  All multi-byte fields are little-endian (native ESP32 byte order).
 *  Structs are packed to guarantee identical layout regardless of
 *  compiler alignment settings.
 *
 *  Both aircraft and ground must be compiled with the same version
 *  of this file (enforced by LORA_PROTOCOL_VERSION).
 */
#ifndef LORA_PACKET_H
#define LORA_PACKET_H

#include <stdint.h>
#include <stddef.h>

/* ── Protocol identity ──────────────────────────────── */
#define LORA_MAGIC             0xA5
#define LORA_PROTOCOL_VERSION  0x02

/* ── Packet type codes ──────────────────────────────── */
#define PKT_TELEMETRY          0x01   /* aircraft → ground */
#define PKT_COMMAND            0x02   /* ground → aircraft */

/* ── Command flag bits ──────────────────────────────── */
#define CMD_FLAG_ESTOP         0x01   /* emergency stop    */

/* ── Control range ──────────────────────────────────── */
/* roll_cmd / pitch_cmd / yaw_cmd span ±STICK_RANGE. */
#define STICK_RANGE            1000

/* ── Flight modes ───────────────────────────────────── */
enum FlightMode : uint8_t {
    MODE_DISARMED  = 0,
    MODE_MANUAL    = 1,
    MODE_STABILIZE = 2,
    MODE_FAILSAFE  = 3,
};

/* ── Common packet header ───────────────────────────── */
struct __attribute__((packed)) PacketHeader {
    uint8_t magic;    /* must equal LORA_MAGIC            */
    uint8_t version;  /* must equal LORA_PROTOCOL_VERSION */
    uint8_t type;     /* PKT_TELEMETRY or PKT_COMMAND     */
    uint8_t seq;      /* wrapping TX sequence number      */
};

/* ── Telemetry packet (aircraft → ground) ───────────── */
struct __attribute__((packed)) TelemetryPacket {
    PacketHeader hdr;

    /* Attitude (degrees × 10, so 123 = 12.3°) */
    int16_t  roll_deg10;
    int16_t  pitch_deg10;
    int16_t  yaw_deg10;

    /* Body rates (deg/s) */
    int16_t  roll_rate;
    int16_t  pitch_rate;
    int16_t  yaw_rate;

    /* System state */
    uint8_t  throttle_pct;   /* output throttle 0–100        */
    int8_t   rssi;           /* link RSSI in dBm             */
    uint8_t  mode;           /* FlightMode                   */
    uint8_t  armed;          /* 0 = disarmed, 1 = armed      */
    uint16_t batt_mv;        /* battery mV (0 = no sensor)   */
    uint8_t  flags;          /* reserved — set to 0          */

    uint8_t  crc;            /* CRC-8 over all preceding bytes */
};

/* ── Command packet (ground → aircraft) ─────────────── */
struct __attribute__((packed)) CommandPacket {
    PacketHeader hdr;

    int16_t  roll_cmd;    /* ±STICK_RANGE */
    int16_t  pitch_cmd;   /* ±STICK_RANGE */
    int16_t  yaw_cmd;     /* ±STICK_RANGE */
    uint8_t  throttle;    /* 0–100 %      */
    uint8_t  mode;        /* FlightMode   */
    uint8_t  armed;       /* 0/1          */
    uint8_t  flags;       /* CMD_FLAG_*   */

    uint8_t  crc;         /* CRC-8 over all preceding bytes */
};

/* ── CRC-8 (poly 0x31, init 0x00) ──────────────────── */

static inline uint8_t _lp_crc8_byte(uint8_t crc, uint8_t b) {
    crc ^= b;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x80u) ? ((crc << 1) ^ 0x31u) : (crc << 1);
    return crc;
}

/** Compute CRC over bytes [0 .. len-2] and write result into byte [len-1]. */
static inline void lora_set_crc(void *pkt, size_t len) {
    uint8_t *p = reinterpret_cast<uint8_t *>(pkt);
    uint8_t crc = 0;
    for (size_t i = 0; i < len - 1u; i++)
        crc = _lp_crc8_byte(crc, p[i]);
    p[len - 1u] = crc;
}

/** Return true if the CRC in byte [len-1] matches the computed value. */
static inline bool lora_check_crc(const void *pkt, size_t len) {
    const uint8_t *p = reinterpret_cast<const uint8_t *>(pkt);
    uint8_t crc = 0;
    for (size_t i = 0; i < len - 1u; i++)
        crc = _lp_crc8_byte(crc, p[i]);
    return p[len - 1u] == crc;
}

#endif /* LORA_PACKET_H */
