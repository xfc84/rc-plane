/**
 * @file main.cpp
 * @brief Ground station entry point — v2 with dual-transport support.
 *
 *  Four FreeRTOS tasks:
 *     Core 1 → inputTask  (100 Hz)   joystick + buttons + arming logic
 *     Core 0 → commTask   (20 Hz TX, 50 Hz RX poll)
 *     Core 0 → uiTask     (20 Hz)    only if FEATURE_DISPLAY
 *     Core 0 → slowTask   (2 Hz)     battery + status LED + transport switch
 *
 *  Transport:
 *     PIN_TRANSPORT_SEL LOW  → LoRa
 *     PIN_TRANSPORT_SEL HIGH → WiFi  (only if FEATURE_WIFI=1)
 *
 *  IMPORTANT: flip both the aircraft and ground switches at the same time.
 *  The TransportManager 500 ms blackout gives you a brief window of
 *  silence; the failsafe timer on the aircraft will fire if it takes
 *  longer than FAILSAFE_TIMEOUT_MS (1000 ms).  Switch quickly.
 */
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

#include "config.h"
#include "pins.h"
#include "LoRaPacket.h"
#include "Joystick.h"
#include "Buttons.h"

/* ── Transport layer ── */
#include "ITransport.h"
#include "TransportManager.h"

#if !defined(FEATURE_LORA) || FEATURE_LORA
#  include "LoRaTransport.h"
#endif

#if FEATURE_WIFI
#  include "WiFiTransport.h"
#endif

#if FEATURE_BATTERY
#  include "Battery.h"
#endif

#if FEATURE_DISPLAY
#  include <LiquidCrystal.h>
#endif

/* ───────── Transport objects ───────── */
#if !defined(FEATURE_LORA) || FEATURE_LORA
static LoRaTransport loraTransport;
#endif

#if FEATURE_WIFI
static WiFiTransport  wifiTransport;
#endif

/* Transport construction — three cases:
 *   LORA + WIFI  → dual transport, physical switch selects medium
 *   WIFI only    → both slots point to wifiTransport, boots into WiFi
 *   LORA only    → both slots point to loraTransport */
#if ((!defined(FEATURE_LORA) || FEATURE_LORA)) && FEATURE_WIFI
static TransportManager transport(
    &loraTransport,
    &wifiTransport,
    PIN_TRANSPORT_SEL
);
#elif FEATURE_WIFI
static TransportManager transport(
    &wifiTransport,
    &wifiTransport,
    PIN_TRANSPORT_SEL,
    TransportMedium::WIFI
);
#else
static TransportManager transport(
    &loraTransport,
    &loraTransport,
    PIN_TRANSPORT_SEL
);
#endif

/* ───────── Peripheral objects ───────── */
static Joystick   joy;
static Buttons    btns;
#if FEATURE_BATTERY
static Battery    batt;
#endif
#if FEATURE_DISPLAY
static LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_EN,
                          PIN_LCD_D4, PIN_LCD_D5,
                          PIN_LCD_D6, PIN_LCD_D7);
#endif

/* ───────── Shared state ───────── */
static FlightMode        s_mode  = MODE_DISARMED;
static uint8_t           s_armed = 0;
static uint8_t           s_estop = 0;
static TelemetryPacket   s_last_tel = {};
static volatile uint32_t s_last_tel_ms = 0;
static volatile uint8_t  s_link_ok = 0;
static uint32_t          s_throttle_zero_since_ms = 0;

static volatile int16_t  s_yaw_cmd      = 0;
static volatile uint8_t  s_throttle_pct = 0;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* ───────── Helpers ───────── */
static bool can_arm() {
    if (s_throttle_pct > THROTTLE_ZERO_PCT)  return false;
    if (s_estop)                             return false;
    if (millis() - s_throttle_zero_since_ms < ARM_MIN_THROTTLE_MS) return false;
    return true;
}

/* ───────── Input task (Core 1, 100 Hz) ─── unchanged ─ */
static void inputTask(void *) {
    TickType_t last = xTaskGetTickCount();

    static uint32_t btn_a_hold_start_ms = 0;
    static uint32_t btn_b_hold_start_ms = 0;
    static uint32_t last_ramp_ms = 0;
    static int16_t prev_target_yaw = 0;

    for (;;) {
        joy.read();
        btns.update();

        // 1. Digital Throttle Ramping & Discrete Steps (Buttons A & B)
        if (btns.pressed(Buttons::BTN_A)) {
            portENTER_CRITICAL(&s_mux);
            s_throttle_pct = min(100, s_throttle_pct + THROTTLE_STEP_PCT);
            uint8_t current_throttle = s_throttle_pct;
            portEXIT_CRITICAL(&s_mux);
            Serial.printf("[input] Throttle +%u%% -> %u%%\n", THROTTLE_STEP_PCT, current_throttle);
            btn_a_hold_start_ms = millis();
        } else if (btns.held(Buttons::BTN_A)) {
            if (millis() - btn_a_hold_start_ms > 400) {
                if (millis() - last_ramp_ms >= 50) {
                    portENTER_CRITICAL(&s_mux);
                    if (s_throttle_pct < 100) {
                        s_throttle_pct++;
                        uint8_t current_throttle = s_throttle_pct;
                        portEXIT_CRITICAL(&s_mux);
                        Serial.printf("[input] Throttle ramping UP -> %u%%\n", current_throttle);
                    } else {
                        portEXIT_CRITICAL(&s_mux);
                    }
                    last_ramp_ms = millis();
                }
            }
        }

        if (btns.pressed(Buttons::BTN_B)) {
            portENTER_CRITICAL(&s_mux);
            s_throttle_pct = (s_throttle_pct >= THROTTLE_STEP_PCT)
                             ? (s_throttle_pct - THROTTLE_STEP_PCT) : 0;
            uint8_t current_throttle = s_throttle_pct;
            portEXIT_CRITICAL(&s_mux);
            Serial.printf("[input] Throttle -%u%% -> %u%%\n", THROTTLE_STEP_PCT, current_throttle);
            btn_b_hold_start_ms = millis();
        } else if (btns.held(Buttons::BTN_B)) {
            if (millis() - btn_b_hold_start_ms > 400) {
                if (millis() - last_ramp_ms >= 50) {
                    portENTER_CRITICAL(&s_mux);
                    if (s_throttle_pct > 0) {
                        s_throttle_pct--;
                        uint8_t current_throttle = s_throttle_pct;
                        portEXIT_CRITICAL(&s_mux);
                        Serial.printf("[input] Throttle ramping DOWN -> %u%%\n", current_throttle);
                    } else {
                        portEXIT_CRITICAL(&s_mux);
                    }
                    last_ramp_ms = millis();
                }
            }
        }

        if (s_throttle_pct > THROTTLE_ZERO_PCT) {
            s_throttle_zero_since_ms = millis();
        }

        // 2. Yaw command deflection (Buttons C & D)
        int16_t target_yaw = 0;
        if (btns.held(Buttons::BTN_C))       target_yaw =  STICK_RANGE;
        else if (btns.held(Buttons::BTN_D))  target_yaw = -STICK_RANGE;

        portENTER_CRITICAL(&s_mux);
        s_yaw_cmd = target_yaw;
        portEXIT_CRITICAL(&s_mux);

        if (target_yaw != prev_target_yaw) {
            Serial.printf("[input] Yaw change: %d -> %d\n", prev_target_yaw, target_yaw);
            prev_target_yaw = target_yaw;
        }

        // 3. Emergency Stop
        if (btns.pressed(Buttons::BTN_ESTOP)) {
            portENTER_CRITICAL(&s_mux);
            s_estop = 1;
            s_armed = 0;
            s_mode  = MODE_FAILSAFE;
            portEXIT_CRITICAL(&s_mux);
            Serial.println(F("[input] ESTOP TRIGGERED!"));
        }

        // 4. Flight Mode switching (Button E)
        if (btns.pressed(Buttons::BTN_E) && !s_estop) {
            portENTER_CRITICAL(&s_mux);
            if      (s_mode == MODE_MANUAL)    s_mode = MODE_STABILIZE;
            else if (s_mode == MODE_STABILIZE) s_mode = MODE_MANUAL;
            else if (s_mode == MODE_DISARMED)  s_mode = MODE_MANUAL;
            uint8_t current_mode = s_mode;
            portEXIT_CRITICAL(&s_mux);
            Serial.printf("[input] Flight mode toggled -> %u\n", current_mode);
        }

        // 5. Arm button
        if (btns.pressed(Buttons::BTN_ARM)) {
            bool print_disarmed = false, print_armed = false, print_rejected = false;
            uint8_t print_throttle = 0;

            portENTER_CRITICAL(&s_mux);
            if (s_armed) {
                s_armed        = 0;
                s_throttle_pct = 0;   /* always cut throttle on disarm */
                if (s_mode != MODE_FAILSAFE) s_mode = MODE_DISARMED;
                print_disarmed = true;
            } else if (can_arm()) {
                s_armed = 1;
                s_estop = 0;
                if (s_mode == MODE_DISARMED) s_mode = MODE_MANUAL;
                print_armed = true;
            } else {
                print_rejected = true;
                print_throttle = s_throttle_pct;
            }
            portEXIT_CRITICAL(&s_mux);

            if (print_disarmed)       Serial.println(F("[input] Disarmed."));
            else if (print_armed)     Serial.println(F("[input] ARMED."));
            else if (print_rejected)
                Serial.printf("[input] ARM REJECTED — thr=%u%%\n", print_throttle);
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(TASK_INPUTS_MS));
    }
}

/* ───────── Comm task (Core 0) ───────── */
static void commTask(void *) {
    uint32_t lastTx = millis();
    for (;;) {
        /* RX */
        TelemetryPacket t;
        if (transport.tryReceiveTelemetry(t)) {
            s_last_tel    = t;
            s_last_tel_ms = millis();
            s_link_ok     = 1;
        }
        if (millis() - s_last_tel_ms > TELEM_TIMEOUT_MS) {
            s_link_ok = 0;
        }

        /* TX */
        uint32_t now = millis();
        if (now - lastTx >= TASK_LORA_TX_MS) {
            lastTx = now;
            CommandPacket cmd = {};
            uint8_t mode, armed, estop;
            int16_t yaw;
            uint8_t throttle;
            portENTER_CRITICAL(&s_mux);
            mode     = s_mode;
            armed    = s_armed;
            estop    = s_estop;
            yaw      = s_yaw_cmd;
            throttle = s_throttle_pct;
            portEXIT_CRITICAL(&s_mux);

            cmd.roll_cmd  = joy.rollScaled();
            cmd.pitch_cmd = joy.pitchScaled();
            cmd.yaw_cmd   = yaw;
            cmd.throttle  = armed ? throttle : 0;
            cmd.mode      = mode;
            cmd.armed     = armed;
            cmd.flags     = estop ? CMD_FLAG_ESTOP : 0;
            transport.sendCommand(cmd);
        }

        vTaskDelay(pdMS_TO_TICKS(TASK_LORA_RX_MS));
    }
}

/* ───────── Slow task (Core 0, 2 Hz) ───────── */
static void slowTask(void *) {
    TickType_t last = xTaskGetTickCount();
    bool led_on = false;
    for (;;) {
#if FEATURE_BATTERY
        batt.update();
#endif
#if FEATURE_STATUS_LED
        led_on = !led_on;
        digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
#endif

        /* Poll transport switch. */
        transport.update();

        /* Diagnostic serial */
        uint8_t mode, armed;
        int16_t yaw;
        uint8_t throttle;
        portENTER_CRITICAL(&s_mux);
        mode     = s_mode;
        armed    = s_armed;
        yaw      = s_yaw_cmd;
        throttle = s_throttle_pct;
        portEXIT_CRITICAL(&s_mux);

        Serial.printf("[%lu] medium=%s mode=%u armed=%u link=%u rx=%lu"
                      " joy=(%d,%d) yaw=%d thr=%u%%\n",
                      (unsigned long)millis(),
                      transport.currentMedium() == TransportMedium::LORA
                          ? "LoRa" : "WiFi",
                      mode, armed, s_link_ok,
                      (unsigned long)transport.rxCount(),
                      joy.rollScaled(), joy.pitchScaled(), yaw,
                      throttle);

#if FEATURE_DISPLAY
        /* ── LCD 1602A update (16 × 2) ──────────────────────────────────
         *
         *  Row 0:  "MANUAL  ARMED   "   (mode 8 chars | arm status 8 chars)
         *  Row 1:  "THR: 50% LINK:OK"   (throttle % right-aligned 3 digits)
         * ──────────────────────────────────────────────────────────────── */
        {
            static const char* const kModeNames[] = {
                "DISARMD", "MANUAL", "STABILIZ", "FAILSAFE"
            };
            const char* modeStr = (mode < 4) ? kModeNames[mode] : "UNKNOWN";

            char row0[17], row1[17];
            snprintf(row0, sizeof(row0), "%-8s%-8s",
                     modeStr, armed ? "ARMED" : "DISARM");
            snprintf(row1, sizeof(row1), "THR:%3u%% %-7s",
                     throttle, s_link_ok ? "LINK:OK" : "NO LINK");

            lcd.setCursor(0, 0);
            lcd.print(row0);
            lcd.setCursor(0, 1);
            lcd.print(row1);
        }
#endif

        vTaskDelayUntil(&last, pdMS_TO_TICKS(TASK_SLOW_MS));
    }
}

/* ───────── Boot ───────── */
void setup() {
    Serial.begin(115200);
    delay(100);

#if FEATURE_STATUS_LED
    pinMode(PIN_STATUS_LED, OUTPUT);
#endif

    Serial.println(F("[boot] ground ZZ starting"));
#if FEATURE_BATTERY
    Serial.println(F("[boot] FEATURE_BATTERY    = ON"));
#endif
#if FEATURE_DISPLAY
    Serial.println(F("[boot] FEATURE_DISPLAY    = ON (LCD 1602A)"));
#endif
#if !defined(FEATURE_LORA) || FEATURE_LORA
    Serial.println(F("[boot] FEATURE_LORA       = ON"));
#else
    Serial.println(F("[boot] FEATURE_LORA       = OFF"));
#endif
#if FEATURE_WIFI && ((!defined(FEATURE_LORA) || FEATURE_LORA))
    Serial.println(F("[boot] FEATURE_WIFI       = ON (dual transport)"));
#elif FEATURE_WIFI
    Serial.println(F("[boot] FEATURE_WIFI       = ON (WiFi only)"));
#else
    Serial.println(F("[boot] FEATURE_WIFI       = OFF (LoRa only)"));
#endif

#if FEATURE_DISPLAY
    lcd.begin(16, 2);
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("  RC PLANE  v2  ");
    lcd.setCursor(0, 1);
    lcd.print("  BOOTING...    ");
#endif

    joy.begin(PIN_JOY_X, PIN_JOY_Y);
    btns.begin(PIN_BTN_A, PIN_BTN_B, PIN_BTN_C, PIN_BTN_D,
               PIN_BTN_E, PIN_BTN_ARM, PIN_BTN_ESTOP);

#if FEATURE_BATTERY
    batt.begin(PIN_BATT_ADC);
#endif

    if (!transport.begin()) {
        Serial.println(F("[boot] transport begin FAILED"));
    }

    xTaskCreatePinnedToCore(inputTask, "input", 4096, nullptr, 2, nullptr, 1);
    xTaskCreatePinnedToCore(commTask,  "comm",  4096, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(slowTask,  "slow",  4096, nullptr, 1, nullptr, 0);

    Serial.println(F("[boot] tasks running"));
}

void loop() {
    vTaskDelete(nullptr);
}
