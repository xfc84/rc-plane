/**
 * @file main.cpp
 * @brief Aircraft entry point — v2 with dual-transport support.
 *
 * Two FreeRTOS tasks pinned to ESP32 cores:
 *   Core 1 → flightTask @ 200 Hz  (real-time control — unchanged)
 *   Core 0 → commTask   @ ~20 Hz  (transport + telemetry)
 *
 * Transport selection:
 *   PIN_TRANSPORT_SEL LOW  → LoRa  (only if FEATURE_LORA != 0)
 *   PIN_TRANSPORT_SEL HIGH → WiFi  (only if FEATURE_WIFI=1)
 *   wifi_only build        → always WiFi AP, switch ignored
 *
 * The comm task talks exclusively through TransportManager.
 * FlightController is completely unaware of the transport layer.
 */

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "config.h"
#include "pins.h"
#include "FlightController.h"
#include "Telemetry.h"

/* ── Transport layer ── */
#include "ITransport.h"
#include "TransportManager.h"

#if !defined(FEATURE_LORA) || FEATURE_LORA
#  include "LoRaTransport.h"
#endif

#if FEATURE_WIFI
#  include "WiFiTransport.h"
#endif

/* ── Static objects ── */
static FlightController fc;

#if !defined(FEATURE_LORA) || FEATURE_LORA
static LoRaTransport  loraTransport;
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

static volatile uint32_t g_lastCmdMs = 0;

/* ───────── COMM TASK (Core 0) ───────── */
static void commTask(void *) {

    uint32_t lastTx   = millis();
    uint32_t lastSlow = millis();

    for (;;) {

        /* ── Receive ── */
        CommandPacket cmd;
        if (transport.tryReceiveCommand(cmd)) {
            fc.applyCommand(cmd);
            g_lastCmdMs = millis();
        }

        uint32_t now = millis();

        /* ── Telemetry TX (20 Hz) ── */
        if (now - lastTx >= COMM_LOOP_MS) {
            lastTx = now;
            TelemetryPacket t = Telemetry::build(fc.state(), transport.lastRssi());
            transport.sendTelemetry(t);
        }

        /* ── Slow tasks (battery, LED, transport switch poll) ── */
        if (now - lastSlow >= SLOW_LOOP_MS) {
            lastSlow = now;

            fc.slowTick();

            /* Poll the physical medium-select switch. */
            transport.update();

#if FEATURE_STATUS_LED
            digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
#endif

            /* Servo diagnostic: shows the exact µs being sent to each
               surface so you can confirm commands are reaching hardware.
               Roll cmd / pitch cmd / yaw cmd in the state are also shown. */
            Serial.printf("[srv] AIL_L=%u AIL_R=%u ELEV=%u RUD=%u"
                          "  roll=%.1f pitch=%.1f  mode=%u armed=%u\n",
                          fc.servoUs(ServoControl::AIL_L),
                          fc.servoUs(ServoControl::AIL_R),
                          fc.servoUs(ServoControl::ELEV),
                          fc.servoUs(ServoControl::RUD),
                          fc.state().roll_deg,
                          fc.state().pitch_deg,
                          fc.state().mode,
                          fc.state().armed);

#if FEATURE_WIFI
            Serial.printf("[comm] medium=%s rx=%lu crcErr=%lu\n",
                          transport.currentMedium() == TransportMedium::LORA
                              ? "LoRa" : "WiFi",
                          transport.rxCount(),
                          transport.crcErrors());
#endif
        }

        vTaskDelay(1);
    }
}

/* ───────── FLIGHT TASK (Core 1) ── unchanged from v1 ─ */
static void flightTask(void *) {

    uint32_t lastUs = micros();
    const TickType_t delayTicks = pdMS_TO_TICKS(5);

    for (;;) {

        if (millis() - g_lastCmdMs > FAILSAFE_TIMEOUT_MS) {
            fc.enterFailsafe();
        }

        uint32_t nowUs = micros();
        float dt = (nowUs - lastUs) * 1e-6f;
        lastUs = nowUs;

        if (dt < 0.0005f) dt = 0.0005f;
        if (dt > 0.05f)   dt = 0.05f;

        fc.tick(dt);

        vTaskDelay(delayTicks);
    }
}

/* ───────── SETUP ───────── */
void setup() {

    Serial.begin(115200);
    delay(200);

#if FEATURE_STATUS_LED
    pinMode(PIN_STATUS_LED, OUTPUT);
#endif

    Serial.println(F("[boot] aircraft v2 starting"));

#if FEATURE_BATTERY
    Serial.println(F("[boot] FEATURE_BATTERY    = ON"));
#endif
#if FEATURE_STATUS_LED
    Serial.println(F("[boot] FEATURE_STATUS_LED = ON"));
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

    /* Init flight controller (IMU, PIDs, ESC, servos). */
    if (!fc.begin()) {
        Serial.println(F("[boot] FlightController::begin FAILED"));
    }

    /* Init transport layer — reads the switch pin and activates the
     * correct medium.  Falls back to LoRa if WiFi fails. */
    if (!transport.begin()) {
        Serial.println(F("[boot] transport begin FAILED — check hardware"));
    }

    xTaskCreatePinnedToCore(commTask,   "comm",   4096, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(flightTask, "flight", 8192, nullptr, 3, nullptr, 1);

    Serial.println(F("[boot] tasks running"));
}

/* ───────── LOOP ───────── */
void loop() {
    vTaskDelay(portMAX_DELAY);
}
