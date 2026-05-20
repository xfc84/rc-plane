#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <Arduino.h>

class ServoControl {
public:
    enum Channel { AIL_L = 0, AIL_R = 1, ELEV = 2, RUD = 3, NUM_SERVOS = 4 };

    ServoControl();
    bool begin(uint8_t pinAilL, uint8_t pinAilR,
               uint8_t pinElev, uint8_t pinRud,
               uint8_t ledcChanStart = 4);
    void writeUs(Channel ch, uint16_t us);
    void writeDeflection(Channel ch, int16_t deflection);
    void neutral();
    uint16_t currentUs(Channel ch) const { return us_[ch]; }

private:
    uint8_t  chans_[NUM_SERVOS];
    uint8_t  pins_[NUM_SERVOS];
    uint16_t us_[NUM_SERVOS];
    bool     initialised_;
};

#endif
