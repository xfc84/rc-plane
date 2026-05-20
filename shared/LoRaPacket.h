/**
 * @file    LoRaPacket.h
 * @brief   Shared wire-format for the RC plane link.
 *          Identical copy on aircraft and ground. Both sides MUST compile
 *          against the exact same version of this file.
 */
#ifndef LORA_PACKET_H
#define LORA_PACKET_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ───────────────────── Constants ───────────────────── */
#define LORA_PROTOCOL_VERSION   0x01
#define LORA_MAGIC              0xA5

#define STICK_RANGE             500
#define ANGLE_SCALE             10
#define VOLTAGE_SCALE           10

/* Status flag bits (TelemetryPacket.status_flags) */
#define STATUS_FAILSAFE         (1u << 0)
#define STATUS_IMU_OK           (1u << 1)
#define STATUS_BATT_LOW         (1u << 2)
#define STATUS_ARMED            (1u << 3)

/* Command flag bits (CommandPacket.flags) */
#define CMD_FLAG_ESTOP          (1u << 0)
#define CMD_FLAG_CAL_REQ        (1u << 1)

/* ───────────────────── Enums ───────────────────────── */
typedef enum {
    PKT_COMMAND   = 0x01,
    PKT_TELEMETRY = 0x02,
    PKT_HEARTBEAT = 0x03
} PacketType;

typedef enum {
    MODE_DISARMED  = 0,
    MODE_MANUAL    = 1,
    MODE_STABILIZE = 2,
    MODE_FAILSAFE  = 3
} FlightMode;

/* ───────────────────── Packets ─────────────────────── */
#pragma pack(push, 1)

typedef struct {
    uint8_t magic;
    uint8_t version;
    uint8_t type;
    uint8_t seq;
} PacketHeader;

/** Ground → Aircraft. 16 bytes total. */
typedef struct {
    PacketHeader hdr;
    int16_t  roll_cmd;
    int16_t  pitch_cmd;
    int16_t  yaw_cmd;
    uint8_t  throttle;
    uint8_t  mode;
    uint8_t  armed;
    uint8_t  flags;
    uint16_t crc;
} CommandPacket;

/** Aircraft → Ground. 18 bytes total. */
typedef struct {
    PacketHeader hdr;
    int16_t  roll_deg_x10;
    int16_t  pitch_deg_x10;
    int16_t  yaw_deg_x10;
    uint8_t  throttle;
    uint8_t  mode;
    uint8_t  armed;
    uint8_t  battery_v_x10;
    int8_t   rssi;
    uint8_t  status_flags;
    uint16_t crc;
} TelemetryPacket;

#pragma pack(pop)

/* Compile-time size assertions */
typedef char _check_cmd_size [(sizeof(CommandPacket)   == 16) ? 1 : -1];
typedef char _check_tel_size [(sizeof(TelemetryPacket) == 18) ? 1 : -1];

/* ───────────────────── CRC-16/CCITT-FALSE ──────────── */
static inline uint16_t lora_crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static inline void lora_set_crc(void *pkt, uint16_t size) {
    uint8_t *p = (uint8_t *)pkt;
    uint16_t c = lora_crc16(p, (uint16_t)(size - 2));
    p[size - 2] = (uint8_t)(c & 0xFF);
    p[size - 1] = (uint8_t)(c >> 8);
}

static inline int lora_check_crc(const void *pkt, uint16_t size) {
    const uint8_t *p = (const uint8_t *)pkt;
    uint16_t expect = lora_crc16(p, (uint16_t)(size - 2));
    uint16_t got    = (uint16_t)p[size - 2] | ((uint16_t)p[size - 1] << 8);
    return expect == got;
}

#ifdef __cplusplus
}
#endif
#endif /* LORA_PACKET_H */
