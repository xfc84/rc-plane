/**
 * @file types.h
 * @brief Internal types shared across aircraft libs.
 */
#ifndef AIRCRAFT_TYPES_H
#define AIRCRAFT_TYPES_H

#include <stdint.h>

struct FlightTarget {
    float roll_angle_deg;
    float pitch_angle_deg;
    float roll_rate_dps;
    float pitch_rate_dps;
    float yaw_rate_dps;
    uint8_t throttle_pct;
};

struct FlightState {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float roll_rate_dps;
    float pitch_rate_dps;
    float yaw_rate_dps;
    float battery_v;
    uint8_t throttle_pct;
    uint8_t mode;
    uint8_t armed;
    uint8_t status_flags;
};

struct ServoOutputs {
    uint16_t esc_us;
    uint16_t aileron_l_us;
    uint16_t aileron_r_us;
    uint16_t elevator_us;
    uint16_t rudder_us;
};

#endif
