#include "Telemetry.h"
#include "MathUtils.h"

TelemetryPacket Telemetry::build(const FlightState &s, int rssi) {
    TelemetryPacket p = {};
    p.roll_deg_x10  = (int16_t)mu::clamp<float>(s.roll_deg  * ANGLE_SCALE, -1800.0f, 1800.0f);
    p.pitch_deg_x10 = (int16_t)mu::clamp<float>(s.pitch_deg * ANGLE_SCALE, -900.0f,  900.0f);
    p.yaw_deg_x10   = (int16_t)mu::clamp<float>(s.yaw_deg   * ANGLE_SCALE, -1800.0f, 1800.0f);
    p.throttle      = s.throttle_pct;
    p.mode          = s.mode;
    p.armed         = s.armed;
    p.battery_v_x10 = (uint8_t)mu::clamp<float>(s.battery_v * VOLTAGE_SCALE, 0.0f, 255.0f);
    p.rssi          = (int8_t)mu::clamp<int>(rssi, -128, 127);
    p.status_flags  = s.status_flags;
    return p;
}
