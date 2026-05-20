#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <Arduino.h>

class Joystick {
public:
    Joystick();
    bool begin(uint8_t pinX, uint8_t pinY);

    /** Sample stick at center. Call after user releases stick. ~50 ms blocking. */
    void calibrateCenter();

    /** Read 2 channels. Call from input task. */
    void read();

    int16_t rollScaled()  const;     /* -500..+500 */
    int16_t pitchScaled() const;

    /* Raw values for debug. */
    uint16_t rawX()       const { return raw_[0]; }
    uint16_t rawY()       const { return raw_[1]; }

private:
    uint8_t  pins_[2];
    uint16_t raw_[2];
    uint16_t center_[2];   /* X, Y centers */
};

#endif
