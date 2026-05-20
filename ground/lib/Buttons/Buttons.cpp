#include "Buttons.h"
#include "config.h"

Buttons::Buttons() {
    for (int i = 0; i < COUNT; i++) {
        btns_[i] = { 0, 0, 1, 0, 0 };
    }
}

bool Buttons::begin(uint8_t pinA, uint8_t pinB, uint8_t pinC, uint8_t pinD, uint8_t pinE, uint8_t pinArm, uint8_t pinEstop) {
    btns_[BTN_A].pin     = pinA;
    btns_[BTN_B].pin     = pinB;
    btns_[BTN_C].pin     = pinC;
    btns_[BTN_D].pin     = pinD;
    btns_[BTN_E].pin     = pinE;
    btns_[BTN_ARM].pin   = pinArm;
    btns_[BTN_ESTOP].pin = pinEstop;

    for (int i = 0; i < COUNT; i++) {
        pinMode(btns_[i].pin, INPUT_PULLUP);
    }
    return true;
}

void Buttons::update() {
    uint32_t now = millis();
    for (int i = 0; i < COUNT; i++) {
        Btn &b = btns_[i];
        uint8_t raw = (digitalRead(b.pin) == LOW) ? 1 : 0;  /* active-low */

        if (raw != b.last_raw) {
            b.last_raw = raw;
            b.last_change = now;
        } else if ((now - b.last_change) >= BTN_DEBOUNCE_MS) {
            if (b.state != raw) {
                if (raw == 1 && b.state == 0) b.edge_press = 1;
                b.state = raw;
            }
        }
    }
}

bool Buttons::held(Id id) const {
    if (id >= COUNT) return false;
    return btns_[id].state != 0;
}

bool Buttons::pressed(Id id) {
    if (id >= COUNT) return false;
    bool e = btns_[id].edge_press != 0;
    btns_[id].edge_press = 0;
    return e;
}
