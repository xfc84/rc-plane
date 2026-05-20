/**
 * @file Telemetry.h
 * @brief Converts FlightState into a TelemetryPacket for transmission.
 *
 *  Angles are stored as integer × 10 (e.g., 123 → 12.3°) to avoid
 *  floating-point in the packet struct while keeping 0.1° resolution.
 *  Header and CRC are NOT filled here — the transport layer does that.
 */
#pragma once
#include "LoRaPacket.h"
#include "FlightController.h"   /* FlightState */

class Telemetry {
public:
    static TelemetryPacket build(const FlightState &s, int rssi) {
        TelemetryPacket t = {};
        t.roll_deg10   = (int16_t)(s.roll_deg   * 10.0f);
        t.pitch_deg10  = (int16_t)(s.pitch_deg  * 10.0f);
        t.yaw_deg10    = (int16_t)(s.yaw_deg    * 10.0f);
        t.roll_rate    = (int16_t)s.roll_rate;
        t.pitch_rate   = (int16_t)s.pitch_rate;
        t.yaw_rate     = (int16_t)s.yaw_rate;
        t.throttle_pct = s.throttle_pct;
        t.rssi         = (int8_t)constrain(rssi, -127, 127);
        t.mode         = s.mode;
        t.armed        = s.armed;
        t.batt_mv      = s.batt_mv;
        t.flags        = 0;
        return t;
    }
};
