#ifndef BUTTONS_H
#define BUTTONS_H

#include <Arduino.h>

class Buttons {
public:
    enum Id {
        BTN_A = 0,
        BTN_B,
        BTN_C,
        BTN_D,
        BTN_E,
        BTN_ARM,
        BTN_ESTOP,
        COUNT
    };

    Buttons();
    bool begin(uint8_t pinA, uint8_t pinB, uint8_t pinC, uint8_t pinD, uint8_t pinE, uint8_t pinArm, uint8_t pinEstop);

    /** Call at ~100 Hz. */
    void update();

    bool held(Id id)    const;
    /** True once per press (edge-triggered). Auto-cleared on read. */
    bool pressed(Id id);

private:
    struct Btn {
        uint8_t  pin;
        uint8_t  state;      /* debounced; 1 = pressed */
        uint8_t  last_raw;
        uint32_t last_change;
        uint8_t  edge_press;
    };
    Btn btns_[COUNT];
};

#endif
