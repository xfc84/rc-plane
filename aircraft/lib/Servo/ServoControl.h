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

    /** Set per-channel trim (µs offset from 1500).  Call before neutral(). */
    void setTrim(Channel ch, int16_t trimUs) {
        if (ch < NUM_SERVOS) trims_[ch] = trimUs;
    }

    /** Trimmed neutral pulse for channel ch (1500 + trim). */
    uint16_t center(Channel ch) const {
        return (uint16_t)(1500 + (ch < NUM_SERVOS ? trims_[ch] : 0));
    }

    /**
     * Reverse the direction of a channel.
     * When reversed, a pulse X µs above center becomes X µs below center
     * (and vice-versa).  Trim still defines the correct neutral — only
     * the direction of deflection is flipped.
     */
    void setReverse(Channel ch, bool rev) {
        if (ch < NUM_SERVOS) reversed_[ch] = rev;
    }

    void writeUs(Channel ch, uint16_t us);
    void writeDeflection(Channel ch, int16_t deflection);

    /** Park all surfaces at their trimmed neutral positions. */
    void neutral();

    uint16_t currentUs(Channel ch) const { return us_[ch]; }

private:
    uint8_t  chans_[NUM_SERVOS];
    uint8_t  pins_[NUM_SERVOS];
    uint16_t us_[NUM_SERVOS];
    int16_t  trims_[NUM_SERVOS];    /* µs offset from 1500 per channel */
    bool     reversed_[NUM_SERVOS]; /* true → deflection direction flipped */
    bool     initialised_;
};

#endif
