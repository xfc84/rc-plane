#include "Joystick.h"
#include "config.h"

Joystick::Joystick() {
    for (int i = 0; i < 2; i++) { pins_[i] = 0; raw_[i] = ADC_CENTER; }
    center_[0] = center_[1] = ADC_CENTER;
}

bool Joystick::begin(uint8_t pinX, uint8_t pinY) {
    pins_[0] = pinX;  pins_[1] = pinY;

    analogReadResolution(12);                    /* 0..4095 */
    for (int i = 0; i < 2; i++) {
        analogSetPinAttenuation(pins_[i], ADC_11db);   /* full 0..3.3 V range */
    }

    read();
    calibrateCenter();
    return true;
}

void Joystick::calibrateCenter() {
    uint32_t sx = 0, sy = 0;
    const int N = 32;
    for (int i = 0; i < N; i++) {
        sx += analogRead(pins_[0]);
        sy += analogRead(pins_[1]);
        delay(2);
    }
    center_[0] = sx / N;
    center_[1] = sy / N;
}

void Joystick::read() {
    for (int i = 0; i < 2; i++) {
        raw_[i] = analogRead(pins_[i]);
    }
}

/* Apply deadzone then map to ±500. */
static int16_t scale_axis(uint16_t raw, uint16_t center) {
    int32_t v = (int32_t)raw - (int32_t)center;
    if (v >  JOY_DEADZONE) v -= JOY_DEADZONE;
    else if (v < -JOY_DEADZONE) v += JOY_DEADZONE;
    else v = 0;

    int32_t span = ADC_CENTER - JOY_DEADZONE;
    int32_t out  = (v * 500) / span;
    if (out >  500) out =  500;
    if (out < -500) out = -500;
    return (int16_t)out;
}

int16_t Joystick::rollScaled()  const { return scale_axis(raw_[0], center_[0]); }
int16_t Joystick::pitchScaled() const { return scale_axis(raw_[1], center_[1]); }
