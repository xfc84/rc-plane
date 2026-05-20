/**
 * @file pins.h
 * @brief Centralised pin map for the ESP32 aircraft.
 *
 *  ESP32 GPIO notes:
 *    - GPIO 6-11 are wired to SPI flash; do NOT use.
 *    - GPIO 0, 2, 12, 15 are strapping pins. Avoid driving them at boot.
 *    - GPIO 34-39 are input-only (ADC1, no pull-ups). Good for battery sense.
 */
#ifndef PINS_H
#define PINS_H

/* ── LoRa SX1276 (VSPI) ───────────────────────── */
#define PIN_LORA_SCK    18
#define PIN_LORA_MISO   19
#define PIN_LORA_MOSI   23
#define PIN_LORA_SS      5
#define PIN_LORA_RST    14
#define PIN_LORA_DIO0   26

/* ── MPU6050 IMU (I2C bus 0) ──────────────────── */
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22

/* ── ESC + Servos (LEDC PWM 50 Hz, 1000-2000 µs) ─ */
#define PIN_ESC_THROTTLE 25
#define PIN_SERVO_AIL_L  27
#define PIN_SERVO_AIL_R  32
#define PIN_SERVO_ELEV   33
#define PIN_SERVO_RUD    13

/* ── Optional: battery sense ──────────────────── */
#define PIN_BATT_ADC     34

/* ── Misc ─────────────────────────────────────── */
#define PIN_STATUS_LED    2

/**
 * Transport select switch.
 * LOW  (switch towards GND)  = LoRa
 * HIGH (switch open/pulled)  = WiFi
 *
 * Wire a SPDT toggle switch between this pin and GND.
 * The internal INPUT_PULLUP means floating = WiFi; grounded = LoRa.
 * You can invert this logic in TransportManager if you prefer otherwise.
 *
 * GPIO 35 is input-only — ideal for a passive switch, no accidental drive.
 */
#define PIN_TRANSPORT_SEL 35

#endif /* PINS_H */
