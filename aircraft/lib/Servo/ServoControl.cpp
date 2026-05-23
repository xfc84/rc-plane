#include "ServoControl.h"
#include <ESP32PWM.h>

ServoControl::ServoControl() {
    for (int i = 0; i < NUM_SERVOS; i++) us_[i] = 1500;
}

bool ServoControl::begin(uint8_t pinAilL, uint8_t pinAilR,
                         uint8_t pinElev, uint8_t pinRud) {
    /* Allocate all four hardware timers so ESP32Servo can assign them. */
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    const uint8_t pins[NUM_SERVOS] = { pinAilL, pinAilR, pinElev, pinRud };
    for (int i = 0; i < NUM_SERVOS; i++) {
        sv_[i].setPeriodHertz(50);          /* standard 50 Hz servo signal */
        sv_[i].attach(pins[i], 1000, 2000); /* min 1000 µs, max 2000 µs   */
        sv_[i].writeMicroseconds(1500);
        us_[i] = 1500;
    }
    return true;
}

void ServoControl::writeUs(Channel ch, uint16_t us) {
    if (ch >= NUM_SERVOS) return;
    if (us < 1000) us = 1000;
    if (us > 2000) us = 2000;
    sv_[ch].writeMicroseconds(us);
    us_[ch] = us;
}

void ServoControl::neutral() {
    for (int i = 0; i < NUM_SERVOS; i++) writeUs((Channel)i, 1500);
}
