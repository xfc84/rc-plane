/**
 * @file pins.h
 * @brief Centralised pin map for the ESP32 ground station.
 *
 *  ESP32 GPIO notes:
 *    - GPIO 6-11 are SPI flash; never use.
 *    - GPIO 34-39 are input-only (no internal pull-up); use for ADC.
 *    - GPIO 0/2/12/15 are strapping pins. Avoid driving at boot.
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

/* ── Joystick (ADC1) ──────────────────────────── */
#define PIN_JOY_X       36   /* ADC1_CH0 — input-only, fine for stick */
#define PIN_JOY_Y       39   /* ADC1_CH3 */

/* ── Buttons (with internal pull-up) ──────────── */
#define PIN_BTN_A       13   /* Button A: Accelerate */
#define PIN_BTN_B       15   /* Button B: Decelerate */
#define PIN_BTN_C        4   /* Button C: Pivot Right (Yaw Right) */
#define PIN_BTN_D       16   /* Button D: Pivot Left (Yaw Left) */
#define PIN_BTN_E       17   /* Button E: Change Flight Modes */
#define PIN_BTN_ARM     32   /* Dedicated Arm Button (Button F) */
#define PIN_BTN_ESTOP   25   /* Emergency Stop */

/* ── Optional: battery sense ──────────────────── */
#define PIN_BATT_ADC    27   /* shared with backlight on display builds — */
                              /* reassign if you enable both. */

/* ── Status LED ────────────────────────────────── */
#define PIN_STATUS_LED   2

/**
 * Transport select switch.
 * LOW  (switch towards GND)  = LoRa
 * HIGH (switch open/pulled)  = WiFi
 *
 * Use a SPDT toggle switch between this pin and GND.
 * Both sides (aircraft + ground) must be switched simultaneously,
 * OR wire a single switch that drives both boards if they're co-located.
 *
 * GPIO 33 has an internal pull-up and is not input-only.
 */
#define PIN_TRANSPORT_SEL 33

#endif /* PINS_H */
