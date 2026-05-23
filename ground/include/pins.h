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

/* ── LCD 1602A HD44780 (4-bit mode) ───────────────────────────────────
 *  Reuses the LoRa GPIOs, which are unpopulated in wifi_only builds.
 *  Safe when FEATURE_LORA=0. Do NOT enable LoRa and display together.
 *
 *  Wiring (16-pin bare connector, no I2C backpack):
 *    Pin 1  VSS  → GND
 *    Pin 2  VDD  → 5 V
 *    Pin 3  V0   → wiper of a 10 kΩ pot (ends to 5 V / GND) for contrast
 *    Pin 4  RS   → GPIO 19
 *    Pin 5  RW   → GND  (write-only; 3.3 V GPIOs safe)
 *    Pin 6  E    → GPIO 18
 *    Pin 7-10 D0-D3 → leave unconnected (4-bit mode)
 *    Pin 11 D4   → GPIO 23
 *    Pin 12 D5   → GPIO 26
 *    Pin 13 D6   → GPIO 14
 *    Pin 14 D7   → GPIO 27  (conflicts with PIN_BATT_ADC; ok when FEATURE_BATTERY=0)
 *    Pin 15 A    → 5 V via 100 Ω  (backlight anode)
 *    Pin 16 K    → GND           (backlight cathode)
 * ──────────────────────────────────────────────────────────────────── */
#define PIN_LCD_RS    19   /* was LoRa MISO */
#define PIN_LCD_EN    18   /* was LoRa SCK  */
#define PIN_LCD_D4    23   /* was LoRa MOSI */
#define PIN_LCD_D5    26   /* was LoRa DIO0 */
#define PIN_LCD_D6    14   /* was LoRa RST  */
#define PIN_LCD_D7    27   /* was PIN_BATT_ADC; safe when FEATURE_BATTERY=0 */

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
