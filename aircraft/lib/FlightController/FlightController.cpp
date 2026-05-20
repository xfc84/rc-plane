#include "FlightController.h"
#include "pins.h"
#include "MathUtils.h"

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

    ok &= esc_.begin(PIN_ESC_THROTTLE, 0);

    ok &= servos_.begin(PIN_SERVO_AIL_L,
                        PIN_SERVO_AIL_R,
                        PIN_SERVO_ELEV,
                        PIN_SERVO_RUD,
                        4);

    /* Apply per-surface trims from config.h (degrees → µs conversion).
       neutral() is called inside begin(), but trims must be set first so
       begin() parks at the trimmed position; we call neutral() again here. */
    servos_.setTrim(ServoControl::AIL_L, (int16_t)(SERVO_TRIM_AIL_L_DEG * SERVO_US_PER_DEG));
    servos_.setTrim(ServoControl::AIL_R, (int16_t)(SERVO_TRIM_AIL_R_DEG * SERVO_US_PER_DEG));
    servos_.setTrim(ServoControl::ELEV,  (int16_t)(SERVO_TRIM_ELEV_DEG  * SERVO_US_PER_DEG));
    servos_.setTrim(ServoControl::RUD,   (int16_t)(SERVO_TRIM_RUD_DEG   * SERVO_US_PER_DEG));

    servos_.setReverse(ServoControl::AIL_L, SERVO_REVERSE_AIL_L != 0);
    servos_.setReverse(ServoControl::AIL_R, SERVO_REVERSE_AIL_R != 0);
    servos_.setReverse(ServoControl::ELEV,  SERVO_REVERSE_ELEV  != 0);
    servos_.setReverse(ServoControl::RUD,   SERVO_REVERSE_RUD   != 0);

    servos_.neutral();   /* re-park at trimmed + reversed positions */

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

    /* Direct passthrough — no PID.
     *
     * The stick value is stored normalised in the rate fields:
     *   t.roll_rate_dps  = (raw_stick / STICK_RANGE) * MAX_ROLL_RATE_DPS
     * Dividing back by MAX_ROLL_RATE_DPS gives a ±1 normalised value,
     * then multiply by the configured max throw to get µs deflection.
     *
     * Aileron differential:
     *   Left aileron  → center + ail   (e.g. stick right → left  wing rises)
     *   Right aileron → center − ail   (e.g. stick right → right wing drops)
     */
    int16_t ail  = (int16_t)mu::clamp(
        (t.roll_rate_dps  / MAX_ROLL_RATE_DPS)  * (float)MANUAL_AIL_MAX_US,
        -(float)MANUAL_AIL_MAX_US,  (float)MANUAL_AIL_MAX_US);

    int16_t elev = (int16_t)mu::clamp(
        (t.pitch_rate_dps / MAX_PITCH_RATE_DPS) * (float)MANUAL_ELEV_MAX_US,
        -(float)MANUAL_ELEV_MAX_US, (float)MANUAL_ELEV_MAX_US);

    int16_t rud  = (int16_t)mu::clamp(
        (t.yaw_rate_dps   / MAX_YAW_RATE_DPS)   * (float)MANUAL_RUD_MAX_US,
        -(float)MANUAL_RUD_MAX_US,  (float)MANUAL_RUD_MAX_US);

    state_.throttle_pct = t.throttle_pct;

    esc_.setThrottlePct(state_.throttle_pct);
    servos_.writeUs(ServoControl::AIL_L, servos_.center(ServoControl::AIL_L) + ail);
    servos_.writeUs(ServoControl::AIL_R, servos_.center(ServoControl::AIL_R) - ail);
    servos_.writeUs(ServoControl::ELEV,  servos_.center(ServoControl::ELEV)  + elev);
    servos_.writeUs(ServoControl::RUD,   servos_.center(ServoControl::RUD)   + rud);
}

void FlightController::runStabilize(float dt) {

    FlightTarget t;

    portENTER_CRITICAL(&mux_);
    t = target_;
    portEXIT_CRITICAL(&mux_);

    /* PID::update(setpoint, measurement, dt) → error = setpoint − measurement.
       Setpoint is the target angle/rate from the stick; measurement is the
       current angle/rate from the IMU.  Order was previously swapped which
       caused all surfaces to deflect in the wrong direction in stabilize mode. */
    float rollOut  = pidRoll_.update(t.roll_angle_deg,  state_.roll_deg,       dt);
    float pitchOut = pidPitch_.update(t.pitch_angle_deg, state_.pitch_deg,     dt);
    float yawOut   = pidYaw_.update(t.yaw_rate_dps,     state_.yaw_rate_dps,  dt);

    state_.throttle_pct = t.throttle_pct;

    mixAndOutput(rollOut, pitchOut, yawOut);
}

void FlightController::mixAndOutput(float rollOut, float pitchOut, float yawOut) {
    esc_.setThrottlePct(state_.throttle_pct);

    int16_t ail  = (int16_t)mu::clamp(rollOut  * 20.0f, -500.0f, 500.0f);
    int16_t elev = (int16_t)mu::clamp(pitchOut * 20.0f, -500.0f, 500.0f);
    int16_t rud  = (int16_t)mu::clamp(yawOut   * 20.0f, -500.0f, 500.0f);

    servos_.writeUs(ServoControl::AIL_L, servos_.center(ServoControl::AIL_L) + ail);
    servos_.writeUs(ServoControl::AIL_R, servos_.center(ServoControl::AIL_R) - ail);
    servos_.writeUs(ServoControl::ELEV,  servos_.center(ServoControl::ELEV)  + elev);
    servos_.writeUs(ServoControl::RUD,   servos_.center(ServoControl::RUD)   + rud);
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
