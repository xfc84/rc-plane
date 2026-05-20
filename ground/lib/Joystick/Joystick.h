/**
 * @file Joystick.h
 * @brief Two-axis analog joystick — deadzone + linear scaling to ±STICK_RANGE.
 */
#pragma once
#include <Arduino.h>
#include "config.h"
#include "LoRaPacket.h"   /* STICK_RANGE */

class Joystick {
public:
    void begin(uint8_t pin_x, uint8_t pin_y) {
        pin_x_ = pin_x;
        pin_y_ = pin_y;
        /* Pins 36/39 are input-only — no pinMode call required. */
    }

    /** Read both axes.  Call at task rate (100 Hz). */
    void read() {
        roll_  = scale(analogRead(pin_x_));
        pitch_ = scale(analogRead(pin_y_));
    }

    int16_t rollScaled()  const { return roll_;  }
    int16_t pitchScaled() const { return pitch_; }

private:
    uint8_t pin_x_ = 0, pin_y_ = 0;
    int16_t roll_  = 0, pitch_ = 0;

    static int16_t scale(int raw) {
        int c = raw - ADC_CENTER;
        if      (c >  (int)JOY_DEADZONE) c -= JOY_DEADZONE;
        else if (c < -(int)JOY_DEADZONE) c += JOY_DEADZONE;
        else return 0;
        long r = (long)c * STICK_RANGE / (ADC_CENTER - (int)JOY_DEADZONE);
        if (r >  STICK_RANGE) r =  STICK_RANGE;
        if (r < -STICK_RANGE) r = -STICK_RANGE;
        return (int16_t)r;
    }
};
