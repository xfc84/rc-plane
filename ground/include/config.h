/**
 * @file config.h
 * @brief Ground station tunables + feature flag defaults.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ──────────── FEATURE FLAGS (defaults) ──────────── */
/* Override via platformio.ini build_flags. */

#ifndef FEATURE_DISPLAY
#define FEATURE_DISPLAY     0   /* ILI9486 TFT */
#endif

#ifndef FEATURE_BATTERY
#define FEATURE_BATTERY     1   /* Ground-side battery monitor */
#endif

#ifndef FEATURE_STATUS_LED
#define FEATURE_STATUS_LED  1   /* Onboard alive blink */
#endif

/**
 * FEATURE_WIFI — compile in WiFiTransport.
 * Same semantics as on the aircraft side.
 * Both boards must be compiled with the same value.
 */
#ifndef FEATURE_WIFI
#define FEATURE_WIFI        0
#endif

/* ──────────── TASK PERIODS (ms) ──────────── */
#define TASK_INPUTS_MS      10      /* 100 Hz */
#define TASK_LORA_TX_MS     50      /*  20 Hz */
#define TASK_LORA_RX_MS     20      /*  50 Hz */
#define TASK_UI_MS          50      /*  20 Hz */
#define TASK_SLOW_MS       500      /*   2 Hz */

/* ──────────── LINK TIMING ──────────── */
#define TELEM_TIMEOUT_MS    1000    /* No telemetry this long → "LINK LOST" */

/* ──────────── INPUT TUNING ──────────── */
#define ADC_RAW_MAX         4095
#define ADC_CENTER          2048
#define JOY_DEADZONE        150     /* counts around center → output 0 */
#define BTN_DEBOUNCE_MS     30

/* Arming: throttle must be at zero this long before ARM is accepted. */
#define ARM_MIN_THROTTLE_MS 200
#define THROTTLE_ZERO_PCT   3       /* anything ≤ this counts as "zero" */
#define THROTTLE_STEP_PCT   10      /* digital throttle increment/decrement step % */

/* ──────────── LORA RADIO (must match aircraft) ──────────── */
#define LORA_FREQ_HZ        868E6
#define LORA_TX_POWER_DBM   17
#define LORA_SPREADING      7
#define LORA_BANDWIDTH      250E3
#define LORA_CODING_RATE    5
#define LORA_SYNC_WORD      0xA5

/* ──────────── BATTERY (only if FEATURE_BATTERY=1) ──────────── */
#define BATT_CELL_COUNT     1
#define BATT_DIVIDER_RATIO  2.0f
#define BATT_LOW_VOLT       5.5f
#define BATT_CRIT_VOLT      5.0f

#endif /* CONFIG_H */
