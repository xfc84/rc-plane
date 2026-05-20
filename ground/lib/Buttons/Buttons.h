/**
 * @file Buttons.h
 * @brief 7-button active-low driver with software debounce.
 *
 *  All buttons use internal pull-up.  Pressed = GPIO LOW.
 *
 *  pressed(id)  → true for exactly one call after a LOW transition.
 *  held(id)     → true while the button is held down.
 *
 *  Call update() at your input task rate (100 Hz).
 */
#pragma once
#include <Arduino.h>
#include "config.h"   /* BTN_DEBOUNCE_MS */

class Buttons {
public:
    enum Id {
        BTN_A = 0,   /* Throttle up        */
        BTN_B,       /* Throttle down      */
        BTN_C,       /* Yaw right          */
        BTN_D,       /* Yaw left           */
        BTN_E,       /* Flight mode toggle */
        BTN_ARM,     /* Arm / disarm       */
        BTN_ESTOP,   /* Emergency stop     */
        BTN_COUNT
    };

    void begin(uint8_t a, uint8_t b, uint8_t c, uint8_t d,
               uint8_t e, uint8_t arm, uint8_t estop) {
        pins_[BTN_A]     = a;
        pins_[BTN_B]     = b;
        pins_[BTN_C]     = c;
        pins_[BTN_D]     = d;
        pins_[BTN_E]     = e;
        pins_[BTN_ARM]   = arm;
        pins_[BTN_ESTOP] = estop;
        for (int i = 0; i < BTN_COUNT; i++) {
            pinMode(pins_[i], INPUT_PULLUP);
            uint8_t v = digitalRead(pins_[i]);
            raw_[i] = stable_[i] = state_[i] = prev_[i] = v;
            debounce_ms_[i] = 0;
        }
    }

    /** Must be called every task tick.  Handles debounce internally. */
    void update() {
        uint32_t now = millis();
        for (int i = 0; i < BTN_COUNT; i++) {
            uint8_t r = digitalRead(pins_[i]);
            if (r != raw_[i]) {
                raw_[i]         = r;
                debounce_ms_[i] = now;
            }
            if ((now - debounce_ms_[i]) >= BTN_DEBOUNCE_MS) {
                prev_[i]  = state_[i];
                state_[i] = raw_[i];
            }
        }
    }

    /** True on the single tick when the button transitions to pressed. */
    bool pressed(Id id) const { return prev_[id] == HIGH && state_[id] == LOW; }
    /** True on every tick the button is held down. */
    bool held(Id id)    const { return state_[id] == LOW; }

private:
    uint8_t  pins_[BTN_COUNT]        = {};
    uint8_t  raw_[BTN_COUNT]         = {};
    uint8_t  stable_[BTN_COUNT]      = {};
    uint8_t  state_[BTN_COUNT]       = {};
    uint8_t  prev_[BTN_COUNT]        = {};
    uint32_t debounce_ms_[BTN_COUNT] = {};
};
