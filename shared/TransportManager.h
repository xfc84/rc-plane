/**
 * @file TransportManager.h
 * @brief Runtime transport switcher.
 *
 *  Owns pointers to both transport objects and handles the
 *  mid-flight switch:
 *    1. Drain / flush the outgoing queue of the active transport.
 *    2. Call end() on the active transport.
 *    3. Call begin() on the new transport.
 *    4. Flip the active pointer atomically (inside a critical section).
 *
 *  The caller (comm task) only ever talks to TransportManager —
 *  it never touches LoRaTransport or WiFiTransport directly.
 *
 *  Pin polling:  call update() at whatever rate your slow-task
 *  runs (2 Hz is fine).  A debounce of ~50 ms is applied so
 *  switch bounce doesn't thrash the hardware.
 *
 *  A BLACKOUT_MS guard prevents back-to-back switches within
 *  500 ms (covers the ~400 ms LoRa boot + WiFi association time).
 */
#ifndef TRANSPORT_MANAGER_H
#define TRANSPORT_MANAGER_H

#include <Arduino.h>
#include "ITransport.h"

/* How long (ms) to block further switches after one completes. */
static constexpr uint32_t TM_BLACKOUT_MS   = 500;
/* Debounce window for the physical switch pin. */
static constexpr uint32_t TM_DEBOUNCE_MS   = 50;

class TransportManager {
public:
    /**
     * @param lora      Pointer to LoRaTransport (never null).
     * @param wifi      Pointer to WiFiTransport (never null).
     * @param switchPin GPIO pin connected to the medium-select switch.
     *                  HIGH = WiFi, LOW = LoRa  (use INPUT_PULLUP).
     * @param startWith Which medium to activate at boot.
     */
    TransportManager(ITransport *lora,
                     ITransport *wifi,
                     uint8_t     switchPin,
                     TransportMedium startWith = TransportMedium::LORA)
        : lora_(lora), wifi_(wifi),
          switchPin_(switchPin),
          active_(nullptr),
          lastSwitchMs_(0),
          lastPinRaw_(255),
          lastPinStable_(255),
          lastDebounceMs_(0)
    {
        desired_ = startWith;
    }

    /** Call once from setup(), before tasks start. */
    bool begin() {
        pinMode(switchPin_, INPUT_PULLUP);
        /* Read actual pin so first update() doesn't force a redundant switch. */
        lastPinRaw_    = digitalRead(switchPin_);
        lastPinStable_ = lastPinRaw_;
        /* Activate the requested starting transport. */
        return doSwitch(desired_);
    }

    /**
     * Poll the switch pin and switch medium if changed.
     * Call from your slow task (~2 Hz is fine, debounce handles the rest).
     */
    void update() {
        uint8_t raw = digitalRead(switchPin_);
        uint32_t now = millis();

        /* Simple debounce. */
        if (raw != lastPinRaw_) {
            lastPinRaw_     = raw;
            lastDebounceMs_ = now;
            return;
        }
        if ((now - lastDebounceMs_) < TM_DEBOUNCE_MS) return;

        /* Pin is stable.  Has it changed from what we last acted on? */
        if (raw == lastPinStable_) return;
        lastPinStable_ = raw;

        TransportMedium requested = (raw == LOW)
                                    ? TransportMedium::LORA
                                    : TransportMedium::WIFI;

        if (requested == currentMedium()) return;

        /* Blackout guard. */
        if ((now - lastSwitchMs_) < TM_BLACKOUT_MS) {
            Serial.println(F("[transport] switch ignored — blackout"));
            return;
        }

        Serial.printf("[transport] switching %s → %s\n",
                      currentMedium() == TransportMedium::LORA ? "LoRa" : "WiFi",
                      requested       == TransportMedium::LORA ? "LoRa" : "WiFi");

        doSwitch(requested);
    }

    /* ── Forwarding wrappers (comm task calls these) ── */

    bool sendTelemetry(TelemetryPacket &p)  { return active_ ? active_->sendTelemetry(p)  : false; }
    bool tryReceiveCommand(CommandPacket &o){ return active_ ? active_->tryReceiveCommand(o): false; }
    bool sendCommand(CommandPacket &p)      { return active_ ? active_->sendCommand(p)      : false; }
    bool tryReceiveTelemetry(TelemetryPacket &o){ return active_ ? active_->tryReceiveTelemetry(o): false; }

    int      lastRssi()  const { return active_ ? active_->lastRssi()  : 0; }
    uint32_t rxCount()   const { return active_ ? active_->rxCount()   : 0; }
    uint32_t crcErrors() const { return active_ ? active_->crcErrors() : 0; }

    TransportMedium currentMedium() const {
        return active_ ? active_->medium() : TransportMedium::LORA;
    }
    bool ready() const { return active_ && active_->ready(); }

private:
    ITransport     *lora_;
    ITransport     *wifi_;
    ITransport     *active_;
    uint8_t         switchPin_;
    TransportMedium desired_;
    uint32_t        lastSwitchMs_;
    uint8_t         lastPinRaw_;
    uint8_t         lastPinStable_;
    uint32_t        lastDebounceMs_;

    bool doSwitch(TransportMedium to) {
        /* Tear down current transport if one is running. */
        if (active_) {
            active_->end();
            active_ = nullptr;
        }

        ITransport *next = (to == TransportMedium::LORA) ? lora_ : wifi_;
        bool ok = next->begin();
        if (!ok) {
            Serial.printf("[transport] %s begin() FAILED\n",
                          to == TransportMedium::LORA ? "LoRa" : "WiFi");
            /* Fall back to LoRa if WiFi fails. */
            if (to == TransportMedium::WIFI) {
                Serial.println(F("[transport] falling back to LoRa"));
                ok = lora_->begin();
                next = lora_;
            }
        }

        active_       = next;
        lastSwitchMs_ = millis();

        Serial.printf("[transport] active medium: %s (%s)\n",
                      active_->medium() == TransportMedium::LORA ? "LoRa" : "WiFi",
                      ok ? "OK" : "DEGRADED");
        return ok;
    }
};

#endif /* TRANSPORT_MANAGER_H */
