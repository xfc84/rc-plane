#include "FlightController.h"
#include "pins.h"
#include "MathUtils.h"

/* ── helpers ──────────────────────────────────────────────────────────────
 *
 *  srv(center, deflection, reversed)
 *    Returns the µs pulse to send for a given deflection from center.
 *    reversed = true  → deflection is negated (servo horn faces wrong way).
 *    Result is clamped to 1000–2000 µs.
 *
 *  Differential ailerons are implemented by the caller:
 *    AIL_L  gets  +deflection   (positive roll = left wing up)
 *    AIL_R  gets  -deflection   (right wing goes the other way)
 *
 * ────────────────────────────────────────────────────────────────────── */
static uint16_t srv(int16_t center, int16_t defl, bool rev) {
    int32_t us = (int32_t)center + (int32_t)(rev ? -defl : defl);
    if (us < 1000) us = 1000;
    if (us > 2000) us = 2000;
    return (uint16_t)us;
}

/* Per-channel trimmed centers — compile-time constants. */
static constexpr int16_t kAilLCtr = (int16_t)(1500 + SERVO_TRIM_AIL_L_DEG * SERVO_US_PER_DEG);
static constexpr int16_t kAilRCtr = (int16_t)(1500 + SERVO_TRIM_AIL_R_DEG * SERVO_US_PER_DEG);
static constexpr int16_t kElevCtr = (int16_t)(1500 + SERVO_TRIM_ELEV_DEG  * SERVO_US_PER_DEG);
static constexpr int16_t kRudCtr  = (int16_t)(1500 + SERVO_TRIM_RUD_DEG   * SERVO_US_PER_DEG);

/* Maximum throw in µs for each surface. */
static constexpr int16_t kAilMax  = (int16_t)(SERVO_MAX_AIL_DEG  * SERVO_US_PER_DEG);
static constexpr int16_t kElevMax = (int16_t)(SERVO_MAX_ELEV_DEG * SERVO_US_PER_DEG);
static constexpr int16_t kRudMax  = (int16_t)(SERVO_MAX_RUD_DEG  * SERVO_US_PER_DEG);

/* ── FlightController ───────────────────────────────────────────────── */

FlightController::FlightController()
: mux_(portMUX_INITIALIZER_UNLOCKED) {

    state_  = {};
    target_ = {};

    state_.mode  = MODE_STABILIZE;
    state_.armed = 1;
}

bool FlightController::begin() {

    bool ok = true;

    ok &= imu_.begin();
    Serial.println(ok ? "IMU OK" : "IMU FAILED");

    if (ok) imu_.calibrateGyro();

    pidRoll_.setGains(PID_ROLL_KP, PID_ROLL_KI, PID_ROLL_KD);
    pidPitch_.setGains(PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD);
    pidYaw_.setGains(PID_YAW_KP, PID_YAW_KI, PID_YAW_KD);

    pidRoll_.setOutputLimit(400);
    pidPitch_.setOutputLimit(400);
    pidYaw_.setOutputLimit(400);

    ok &= esc_.begin(PIN_ESC_THROTTLE);

    ok &= servos_.begin(PIN_SERVO_AIL_L,
                        PIN_SERVO_AIL_R,
                        PIN_SERVO_ELEV,
                        PIN_SERVO_RUD);

    servos_.neutral();

#if FEATURE_BATTERY
    ok &= batt_.begin(PIN_BATT_ADC);
#endif

    state_.status_flags = ok ? STATUS_IMU_OK : 0;

    return ok;
}

void FlightController::applyCommand(const CommandPacket &cmd) {

    FlightTarget t = {};
    t.throttle_pct = cmd.throttle;

    if (cmd.mode == MODE_MANUAL) {

        t.roll_rate_dps  = (cmd.roll_cmd  / (float)STICK_RANGE) * MAX_ROLL_RATE_DPS;
        t.pitch_rate_dps = (cmd.pitch_cmd / (float)STICK_RANGE) * MAX_PITCH_RATE_DPS;
        t.yaw_rate_dps   = (cmd.yaw_cmd   / (float)STICK_RANGE) * MAX_YAW_RATE_DPS;

    } else if (cmd.mode == MODE_STABILIZE) {

        t.roll_angle_deg  = (cmd.roll_cmd  / (float)STICK_RANGE) * MAX_ROLL_ANGLE_DEG;
        t.pitch_angle_deg = (cmd.pitch_cmd / (float)STICK_RANGE) * MAX_PITCH_ANGLE_DEG;
        t.yaw_rate_dps    = (cmd.yaw_cmd   / (float)STICK_RANGE) * MAX_YAW_RATE_DPS;
    }

    portENTER_CRITICAL(&mux_);
    target_ = t;
    state_.mode = cmd.mode;
    state_.armed = cmd.armed;
    portEXIT_CRITICAL(&mux_);
}

void FlightController::enterFailsafe() {
    portENTER_CRITICAL(&mux_);
    target_            = {};
    state_.mode        = MODE_FAILSAFE;
    state_.armed       = 0;
    state_.status_flags |= STATUS_FAILSAFE;
    portEXIT_CRITICAL(&mux_);
    pidRoll_.reset(); pidPitch_.reset(); pidYaw_.reset();
}

void FlightController::tick(float dt) {

    imu_.update(dt);

    state_.roll_rate_dps  = imu_.rollRate();
    state_.pitch_rate_dps = imu_.pitchRate();
    state_.yaw_rate_dps   = imu_.yawRate();

    state_.roll_deg  = imu_.roll();
    state_.pitch_deg = imu_.pitch();
    state_.yaw_deg   = imu_.yaw();

    uint8_t mode, armed;

    portENTER_CRITICAL(&mux_);
    mode  = state_.mode;
    armed = state_.armed;
    portEXIT_CRITICAL(&mux_);

    if (!armed || mode == MODE_DISARMED || mode == MODE_FAILSAFE) {

        esc_.cut();
        servos_.neutral();
        state_.throttle_pct = 0;

        static uint8_t lastMode = 255;
        if (lastMode != mode) {
            pidRoll_.reset();
            pidPitch_.reset();
            pidYaw_.reset();
            lastMode = mode;
        }

        return;
    }

    if (mode == MODE_STABILIZE) runStabilize(dt);
    else                        runManual(dt);
}

void FlightController::runManual(float /*dt*/) {

    FlightTarget t;
    portENTER_CRITICAL(&mux_); t = target_; portEXIT_CRITICAL(&mux_);

    /* Normalise stick → [-1, +1] then scale to max throw in µs. */
    int16_t ail  = (int16_t)mu::clamp(
        (t.roll_rate_dps  / MAX_ROLL_RATE_DPS)  * (float)kAilMax,
        (float)-kAilMax,  (float)kAilMax);

    int16_t elev = (int16_t)mu::clamp(
        (t.pitch_rate_dps / MAX_PITCH_RATE_DPS) * (float)kElevMax,
        (float)-kElevMax, (float)kElevMax);

    int16_t rud  = (int16_t)mu::clamp(
        (t.yaw_rate_dps   / MAX_YAW_RATE_DPS)   * (float)kRudMax,
        (float)-kRudMax,  (float)kRudMax);

    state_.throttle_pct = t.throttle_pct;
    esc_.setThrottlePct(state_.throttle_pct);

    /* Differential ailerons: L and R always move in opposite directions.
     * SERVO_REVERSE_AIL_L/R flips the signal if the servo horn is backwards. */
    servos_.writeUs(ServoControl::AIL_L, srv(kAilLCtr, +ail, SERVO_REVERSE_AIL_L));
    servos_.writeUs(ServoControl::AIL_R, srv(kAilRCtr, -ail, SERVO_REVERSE_AIL_R));
    servos_.writeUs(ServoControl::ELEV,  srv(kElevCtr, +elev, SERVO_REVERSE_ELEV));
    servos_.writeUs(ServoControl::RUD,   srv(kRudCtr,  +rud,  SERVO_REVERSE_RUD));
}

void FlightController::runStabilize(float dt) {

    FlightTarget t;
    portENTER_CRITICAL(&mux_); t = target_; portEXIT_CRITICAL(&mux_);

    float rollOut  = pidRoll_.update(t.roll_angle_deg,  state_.roll_deg,      dt);
    float pitchOut = pidPitch_.update(t.pitch_angle_deg, state_.pitch_deg,    dt);
    float yawOut   = pidYaw_.update(t.yaw_rate_dps,     state_.yaw_rate_dps, dt);

    state_.throttle_pct = t.throttle_pct;

    mixAndOutput(rollOut, pitchOut, yawOut);
}

void FlightController::mixAndOutput(float rollOut, float pitchOut, float yawOut) {

    esc_.setThrottlePct(state_.throttle_pct);

    int16_t ail  = (int16_t)mu::clamp(rollOut  * 20.0f, (float)-kAilMax,  (float)kAilMax);
    int16_t elev = (int16_t)mu::clamp(pitchOut * 20.0f, (float)-kElevMax, (float)kElevMax);
    int16_t rud  = (int16_t)mu::clamp(yawOut   * 20.0f, (float)-kRudMax,  (float)kRudMax);

    servos_.writeUs(ServoControl::AIL_L, srv(kAilLCtr, +ail, SERVO_REVERSE_AIL_L));
    servos_.writeUs(ServoControl::AIL_R, srv(kAilRCtr, -ail, SERVO_REVERSE_AIL_R));
    servos_.writeUs(ServoControl::ELEV,  srv(kElevCtr, +elev, SERVO_REVERSE_ELEV));
    servos_.writeUs(ServoControl::RUD,   srv(kRudCtr,  +rud,  SERVO_REVERSE_RUD));
}

void FlightController::slowTick() {
#if FEATURE_BATTERY
    batt_.update();
    state_.battery_v = batt_.voltage();
    if (batt_.isLow()) state_.status_flags |= STATUS_BATT_LOW;
    else               state_.status_flags &= ~STATUS_BATT_LOW;
#else
    state_.battery_v = 0.0f;
    state_.status_flags &= ~STATUS_BATT_LOW;
#endif

    if (state_.armed)   state_.status_flags |= STATUS_ARMED;
    else                state_.status_flags &= ~STATUS_ARMED;
    if (imu_.healthy()) state_.status_flags |= STATUS_IMU_OK;
    else                state_.status_flags &= ~STATUS_IMU_OK;
}
