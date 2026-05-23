/**
 * @file config.h
 * @brief All tunable parameters in one place + feature flag defaults.
 *
 *  Feature flags can be overridden via build_flags in platformio.ini.
 *  Defaults here are what you get if you compile without any -D overrides.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ──────────── FEATURE FLAGS (defaults) ──────────── */
/* These can be overridden by platformio.ini build_flags. */

#ifndef FEATURE_BATTERY
#define FEATURE_BATTERY     0   /* Battery voltage monitor */
#endif

#ifndef FEATURE_STATUS_LED
#define FEATURE_STATUS_LED  1   /* Onboard alive-indicator LED */
#endif

/**
 * FEATURE_WIFI — compile in the WiFiTransport driver.
 *
 *  0 → LoRa only.  WiFiTransport code not compiled; smaller binary.
 *  1 → Both transports compiled.  Active medium selected at runtime
 *      by the physical switch on PIN_TRANSPORT_SEL (see pins.h).
 *
 * When FEATURE_WIFI=1 the system boots on the medium the switch
 * is pointing at.  Flipping the switch mid-flight triggers a
 * graceful handover via TransportManager.
 */
#ifndef FEATURE_WIFI
#define FEATURE_WIFI        0
#endif

/* ──────────── LOOP RATES ──────────── */
#define FAST_LOOP_HZ        200
#define FAST_LOOP_US        (1000000UL / FAST_LOOP_HZ)
#define COMM_LOOP_HZ        20
#define COMM_LOOP_MS        (1000UL / COMM_LOOP_HZ)   /* 50 ms → 20 Hz TX */
#define SLOW_LOOP_MS        500 //500

/* ──────────── SAFETY TIMING ──────────── */
#define FAILSAFE_TIMEOUT_MS 1000
#define ARM_MIN_THROTTLE_MS 200

/* ──────────── ESC PWM ──────────── */
#define ESC_PWM_MIN_US      1100
#define ESC_PWM_MAX_US      2000
#define ESC_PWM_FREQ_HZ     50

/* ──────────── SERVO PWM ──────────── */
#define SERVO_PWM_MIN_US    1000
#define SERVO_PWM_MAX_US    2000
#define SERVO_PWM_CENTER_US 1500
#define SERVO_PWM_FREQ_HZ   50

/* ──────────── SERVO TRIM (degrees offset from neutral) ──────────── */
/*
 *  Use these to correct for mechanical misalignment.
 *  Same idea as IMU_MOUNT_ROLL_DEG / IMU_MOUNT_PITCH_DEG — enter the
 *  angle the surface sits at when it should be perfectly neutral, and
 *  the code corrects it automatically.
 *
 *  SERVO_US_PER_DEG converts degrees to µs for the servo signal.
 *  11.1 µs/° is standard for a 180° servo (1000 µs travel / 90° from center).
 *  Adjust if your servos have a different mechanical range.
 *
 *  Examples:
 *    Elevator droops 3°  → SERVO_TRIM_ELEV_DEG   3.0f
 *    Rudder veers right 5° → SERVO_TRIM_RUD_DEG  -5.0f  (flip sign if wrong)
 *
 *  The trim is applied at rest/disarmed AND during flight, so all
 *  in-flight deflections are relative to the trimmed neutral.
 *
 *  Can be overridden per-build in platformio.ini:
 *    build_flags = -DSERVO_TRIM_ELEV_DEG=3.0f -DSERVO_TRIM_RUD_DEG=-5.0f
 */
#ifndef SERVO_US_PER_DEG
#define SERVO_US_PER_DEG      11.1f
#endif

#ifndef SERVO_TRIM_AIL_L_DEG
#define SERVO_TRIM_AIL_L_DEG  0.0f
#endif
#ifndef SERVO_TRIM_AIL_R_DEG
#define SERVO_TRIM_AIL_R_DEG  0.0f
#endif
#ifndef SERVO_TRIM_ELEV_DEG
#define SERVO_TRIM_ELEV_DEG   0.0f
#endif
#ifndef SERVO_TRIM_RUD_DEG
#define SERVO_TRIM_RUD_DEG    0.0f
#endif

/* ──────────── SERVO REVERSAL ──────────── */
/*
 *  Set to 1 to reverse a channel — the servo will move in the opposite
 *  direction for the same command.  Use this when a servo is physically
 *  mounted or linked in the opposite orientation.
 *
 *  Reversal is applied AFTER trim, so the trim still defines the correct
 *  neutral position; only the direction of deflection is flipped.
 *
 *  Example: rudder moves right on yaw-left command → set SERVO_REVERSE_RUD 1
 */
#ifndef SERVO_REVERSE_AIL_L
#define SERVO_REVERSE_AIL_L   0
#endif
#ifndef SERVO_REVERSE_AIL_R
#define SERVO_REVERSE_AIL_R   1
#endif
#ifndef SERVO_REVERSE_ELEV
#define SERVO_REVERSE_ELEV    1   /* elevator mounted reversed — flip to allow down movement */
#endif
#ifndef SERVO_REVERSE_RUD
#define SERVO_REVERSE_RUD     1   /* rudder servo is physically reversed */
#endif

/* ──────────── STICK → SETPOINT LIMITS ──────────── */
#define MAX_ROLL_ANGLE_DEG    45.0f
#define MAX_PITCH_ANGLE_DEG   30.0f
#define MAX_ROLL_RATE_DPS    180.0f
#define MAX_PITCH_RATE_DPS   180.0f
#define MAX_YAW_RATE_DPS      90.0f

/* ──────────── SURFACE THROW LIMITS (degrees, symmetric) ──────────── */
/*
 *  Maximum deflection for each control surface, in degrees.
 *  The code clips to ±this value symmetrically so both directions
 *  always have exactly equal throw — no more asymmetric surfaces.
 *
 *  Set each value to the largest angle you can physically achieve in
 *  BOTH directions from the trimmed neutral.  Start conservatively
 *  (15°) and increase only after confirming equal travel.
 *
 *  Ailerons move differentially: when the left wing goes +X° the
 *  right wing simultaneously goes −X°.  One number controls both.
 *
 *  This limit applies in both manual (direct) and stabilise modes.
 */
#ifndef SERVO_MAX_AIL_DEG
#define SERVO_MAX_AIL_DEG   25.0f
#endif
#ifndef SERVO_MAX_ELEV_DEG
#define SERVO_MAX_ELEV_DEG  25.0f
#endif
#ifndef SERVO_MAX_RUD_DEG
#define SERVO_MAX_RUD_DEG   25.0f
#endif

/* ──────────── PID GAINS ──────────── */
#define PID_ROLL_KP         2.5f
#define PID_ROLL_KI         0.05f
#define PID_ROLL_KD         0.08f
#define PID_ROLL_OUT_MAX  500.0f

#define PID_PITCH_KP        2.5f
#define PID_PITCH_KI        0.05f
#define PID_PITCH_KD        0.08f
#define PID_PITCH_OUT_MAX 500.0f

#define PID_YAW_KP          2.0f
#define PID_YAW_KI          0.02f
#define PID_YAW_KD          0.0f
#define PID_YAW_OUT_MAX   500.0f

/* ──────────── IMU FILTERING ──────────── */
#define COMP_FILTER_ALPHA   0.98f

/* ──────────── IMU MOUNTING OFFSETS ──────────── */
/*
 *  If the IMU PCB is not perfectly level with the aircraft frame,
 *  set these to the roll/pitch the IMU reports when the plane is
 *  sitting flat on a level surface.  Those values will be subtracted
 *  from every reading so that level-flight = 0° throughout the system.
 *
 *  How to measure:
 *    1. Place the plane on a flat surface.
 *    2. Boot and wait for gyro calibration to finish.
 *    3. Read the roll/pitch from the serial telemetry.
 *    4. Enter those values below (e.g. if it reads roll=3.2° enter 3.2f).
 *
 *  Positive roll  → right wing low.
 *  Positive pitch → nose up.
 */
#ifndef IMU_MOUNT_ROLL_DEG
#define IMU_MOUNT_ROLL_DEG   0.0f
#endif
#ifndef IMU_MOUNT_PITCH_DEG
#define IMU_MOUNT_PITCH_DEG  0.0f
#endif

/* ──────────── LORA RADIO ──────────── */
#define LORA_FREQ_HZ        868E6
#define LORA_TX_POWER_DBM   17
#define LORA_SPREADING      7
#define LORA_BANDWIDTH      250E3
#define LORA_CODING_RATE    5
#define LORA_SYNC_WORD      0xA5

/* ──────────── BATTERY (only used if FEATURE_BATTERY=1) ──────────── */
#define BATT_CELL_COUNT     3
#define BATT_DIVIDER_RATIO  4.0f
#define BATT_LOW_VOLT       (3.5f * BATT_CELL_COUNT)
#define BATT_CRIT_VOLT      (3.3f * BATT_CELL_COUNT)

#endif /* CONFIG_H */
