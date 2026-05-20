/**
 * @file FlightController.h
 * @brief IMU reading, attitude estimation, PID loops, and servo/ESC output.
 *
 *  Sensor:   MPU6050 via I2C (electroniccats/MPU6050)
 *  Attitude: Complementary filter (gyro + accelerometer).
 *  Modes:
 *    STABILIZE — stick → target angle → PID → servo
 *    MANUAL    — stick → direct servo deflection (no PID)
 *  Output:   LEDC 50 Hz PWM (ESP32 Arduino 3.x pin-based API)
 */
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <math.h>
#include "config.h"
#include "pins.h"
#include "LoRaPacket.h"

/* ── LEDC helpers (ESP32 Arduino 3.x pin-based API) ─────────────── */
static constexpr uint8_t  FC_LEDC_BITS       = 14;
static constexpr uint32_t FC_LEDC_PERIOD_US  = 20000u;   /* 1 / 50 Hz */
static constexpr uint32_t FC_LEDC_MAX        = (1u << FC_LEDC_BITS) - 1u;

static inline uint32_t fc_us_to_duty(uint16_t us) {
    return (uint32_t)us * FC_LEDC_MAX / FC_LEDC_PERIOD_US;
}

/* ── Simple PID controller ───────────────────────────────────────── */
struct PID {
    float kp, ki, kd, out_max;
    float integr    = 0.f;
    float prev_err  = 0.f;

    float update(float err, float dt) {
        integr   += err * dt;
        float iclamp = (ki > 0.f) ? out_max / ki : 1e6f;
        integr    = constrain(integr, -iclamp, iclamp);
        float deriv = (dt > 1e-6f) ? (err - prev_err) / dt : 0.f;
        prev_err  = err;
        return constrain(kp * err + ki * integr + kd * deriv, -out_max, out_max);
    }

    void reset() { integr = 0.f; prev_err = 0.f; }
};

/* ── Flight state (shared with Telemetry) ────────────────────────── */
struct FlightState {
    float    roll_deg   = 0.f;
    float    pitch_deg  = 0.f;
    float    yaw_deg    = 0.f;
    float    roll_rate  = 0.f;   /* deg/s */
    float    pitch_rate = 0.f;
    float    yaw_rate   = 0.f;
    uint8_t  throttle_pct = 0;
    uint8_t  mode   = MODE_DISARMED;
    uint8_t  armed  = 0;
    uint16_t batt_mv = 0;        /* 0 when FEATURE_BATTERY=0 */
};

/* ── FlightController ────────────────────────────────────────────── */
class FlightController {
public:
    /* ── Init ── */

    bool begin() {
        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
        mpu_.initialize();
        if (!mpu_.testConnection()) {
            Serial.println(F("[fc] MPU6050 not found"));
            return false;
        }
        mpu_.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
        mpu_.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
        Serial.println(F("[fc] MPU6050 OK"));

        /* Attach PWM outputs — 50 Hz, 14-bit resolution. */
        ledcAttach(PIN_ESC_THROTTLE, ESC_PWM_FREQ_HZ,   FC_LEDC_BITS);
        ledcAttach(PIN_SERVO_AIL_L,  SERVO_PWM_FREQ_HZ, FC_LEDC_BITS);
        ledcAttach(PIN_SERVO_AIL_R,  SERVO_PWM_FREQ_HZ, FC_LEDC_BITS);
        ledcAttach(PIN_SERVO_ELEV,   SERVO_PWM_FREQ_HZ, FC_LEDC_BITS);
        ledcAttach(PIN_SERVO_RUD,    SERVO_PWM_FREQ_HZ, FC_LEDC_BITS);

        /* Safe initial positions. */
        writeEsc(ESC_PWM_MIN_US);
        writeServo(PIN_SERVO_AIL_L, SERVO_PWM_CENTER_US);
        writeServo(PIN_SERVO_AIL_R, SERVO_PWM_CENTER_US);
        writeServo(PIN_SERVO_ELEV,  SERVO_PWM_CENTER_US);
        writeServo(PIN_SERVO_RUD,   SERVO_PWM_CENTER_US);

        pid_roll_  = {PID_ROLL_KP,  PID_ROLL_KI,  PID_ROLL_KD,  PID_ROLL_OUT_MAX};
        pid_pitch_ = {PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, PID_PITCH_OUT_MAX};
        pid_yaw_   = {PID_YAW_KP,   PID_YAW_KI,   PID_YAW_KD,   PID_YAW_OUT_MAX};
        return true;
    }

    /* ── Runtime ── */

    const FlightState &state() const { return state_; }

    void applyCommand(const CommandPacket &cmd) { cmd_ = cmd; }

    void enterFailsafe() {
        cmd_       = {};
        cmd_.mode  = MODE_FAILSAFE;
        state_.mode  = MODE_FAILSAFE;
        state_.armed = 0;
        writeEsc(ESC_PWM_MIN_US);
        pid_roll_.reset(); pid_pitch_.reset(); pid_yaw_.reset();
    }

    /** Called at 2 Hz (slow tasks — battery, etc.). */
    void slowTick() {
        /* Battery reading handled by Battery lib when FEATURE_BATTERY=1. */
        state_.batt_mv = 0;
    }

    /** Called at 200 Hz from the real-time flight task. */
    void tick(float dt) {
        readImu(dt);

        state_.mode  = cmd_.mode;
        state_.armed = cmd_.armed;

        /* Disarmed / failsafe — zero all outputs and reset PIDs. */
        if (!cmd_.armed
            || cmd_.mode == MODE_FAILSAFE
            || cmd_.mode == MODE_DISARMED) {
            writeEsc(ESC_PWM_MIN_US);
            writeServo(PIN_SERVO_AIL_L, SERVO_PWM_CENTER_US);
            writeServo(PIN_SERVO_AIL_R, SERVO_PWM_CENTER_US);
            writeServo(PIN_SERVO_ELEV,  SERVO_PWM_CENTER_US);
            writeServo(PIN_SERVO_RUD,   SERVO_PWM_CENTER_US);
            pid_roll_.reset(); pid_pitch_.reset(); pid_yaw_.reset();
            state_.throttle_pct = 0;
            return;
        }

        /* Throttle — always direct regardless of mode. */
        uint16_t thr_us = ESC_PWM_MIN_US
            + (uint32_t)cmd_.throttle * (ESC_PWM_MAX_US - ESC_PWM_MIN_US) / 100u;
        writeEsc(thr_us);
        state_.throttle_pct = cmd_.throttle;

        if (cmd_.mode == MODE_STABILIZE) {
            /* Angle → PID → control surface. */
            float tgt_roll  = (float)cmd_.roll_cmd  / STICK_RANGE * MAX_ROLL_ANGLE_DEG;
            float tgt_pitch = (float)cmd_.pitch_cmd / STICK_RANGE * MAX_PITCH_ANGLE_DEG;
            float tgt_yrate = (float)cmd_.yaw_cmd   / STICK_RANGE * MAX_YAW_RATE_DPS;

            float roll_out  = pid_roll_.update(tgt_roll  - state_.roll_deg,  dt);
            float pitch_out = pid_pitch_.update(tgt_pitch - state_.pitch_deg, dt);
            float yaw_out   = pid_yaw_.update(tgt_yrate  - state_.yaw_rate,  dt);

            writeServo(PIN_SERVO_AIL_L, SERVO_PWM_CENTER_US + (int)roll_out);
            writeServo(PIN_SERVO_AIL_R, SERVO_PWM_CENTER_US - (int)roll_out);
            writeServo(PIN_SERVO_ELEV,  SERVO_PWM_CENTER_US + (int)pitch_out);
            writeServo(PIN_SERVO_RUD,   SERVO_PWM_CENTER_US + (int)yaw_out);

        } else { /* MODE_MANUAL — direct stick-to-surface */
            constexpr int HALF = SERVO_PWM_MAX_US - SERVO_PWM_CENTER_US; /* 500 */
            int ail  = (int)cmd_.roll_cmd  * HALF / STICK_RANGE;
            int elev = (int)cmd_.pitch_cmd * HALF / STICK_RANGE;
            int rud  = (int)cmd_.yaw_cmd   * HALF / STICK_RANGE;

            writeServo(PIN_SERVO_AIL_L, SERVO_PWM_CENTER_US + ail);
            writeServo(PIN_SERVO_AIL_R, SERVO_PWM_CENTER_US - ail);
            writeServo(PIN_SERVO_ELEV,  SERVO_PWM_CENTER_US + elev);
            writeServo(PIN_SERVO_RUD,   SERVO_PWM_CENTER_US + rud);
            pid_roll_.reset(); pid_pitch_.reset(); pid_yaw_.reset();
        }
    }

private:
    MPU6050     mpu_;
    FlightState state_;
    CommandPacket cmd_ = {};
    PID pid_roll_, pid_pitch_, pid_yaw_;

    static void writeEsc(uint16_t us) {
        ledcWrite(PIN_ESC_THROTTLE, fc_us_to_duty(us));
    }

    static void writeServo(uint8_t pin, int us) {
        us = constrain(us, (int)SERVO_PWM_MIN_US, (int)SERVO_PWM_MAX_US);
        ledcWrite(pin, fc_us_to_duty((uint16_t)us));
    }

    void readImu(float dt) {
        int16_t ax, ay, az, gx, gy, gz;
        mpu_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

        /* Gyro rates — ±250 °/s full-scale → 131 LSB/(°/s). */
        constexpr float GS = 1.0f / 131.0f;
        state_.roll_rate  = gx * GS;
        state_.pitch_rate = gy * GS;
        state_.yaw_rate   = gz * GS;

        /* Accel angles — ±2 g full-scale → 16384 LSB/g. */
        constexpr float AS = 1.0f / 16384.0f;
        float ax_g = ax * AS, ay_g = ay * AS, az_g = az * AS;
        float accel_roll  = atan2f(ay_g, az_g)                         * (180.0f / (float)M_PI);
        float accel_pitch = atan2f(-ax_g, sqrtf(ay_g*ay_g + az_g*az_g)) * (180.0f / (float)M_PI);

        /* Complementary filter. */
        state_.roll_deg  = COMP_FILTER_ALPHA * (state_.roll_deg  + state_.roll_rate  * dt)
                         + (1.0f - COMP_FILTER_ALPHA) * accel_roll;
        state_.pitch_deg = COMP_FILTER_ALPHA * (state_.pitch_deg + state_.pitch_rate * dt)
                         + (1.0f - COMP_FILTER_ALPHA) * accel_pitch;
        /* Yaw: gyro integration only (no magnetometer). */
        state_.yaw_deg  += state_.yaw_rate * dt;
    }
};
