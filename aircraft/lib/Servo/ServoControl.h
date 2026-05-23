#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <Arduino.h>
#include <ESP32Servo.h>

/**
 * Dead-simple 4-channel servo driver using ESP32Servo.
 * No LEDC channels, no timers to manage — just attach and write µs.
 */
class ServoControl {
public:
    enum Channel { AIL_L = 0, AIL_R = 1, ELEV = 2, RUD = 3, NUM_SERVOS = 4 };

    ServoControl();

    bool begin(uint8_t pinAilL, uint8_t pinAilR,
               uint8_t pinElev, uint8_t pinRud);

    /** Write a pulse width in µs (clamped to 1000–2000). */
    void writeUs(Channel ch, uint16_t us);

    /** Park all surfaces at 1500 µs (geometric centre). */
    void neutral();

    /** Last written pulse width for diagnostics. */
    uint16_t currentUs(Channel ch) const {
        return (ch < NUM_SERVOS) ? us_[ch] : 1500u;
    }

private:
    Servo    sv_[NUM_SERVOS];
    uint16_t us_[NUM_SERVOS];
};

#endif /* SERVO_CONTROL_H */
