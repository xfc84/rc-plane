#include "ESC.h"
#include "config.h"

ESC::ESC() : current_us_(ESC_PWM_MIN_US) {}

bool ESC::begin(uint8_t pin) {
    sv_.setPeriodHertz(50);
    sv_.attach(pin, ESC_PWM_MIN_US, ESC_PWM_MAX_US);
    sv_.writeMicroseconds(ESC_PWM_MIN_US);
    current_us_ = ESC_PWM_MIN_US;
    return true;
}

void ESC::setThrottlePct(uint8_t pct) {
    if (pct > 100) pct = 100;
    uint16_t us = (uint16_t)(ESC_PWM_MIN_US +
                  (uint32_t)pct * (ESC_PWM_MAX_US - ESC_PWM_MIN_US) / 100u);
    sv_.writeMicroseconds(us);
    current_us_ = us;
}

void ESC::cut() {
    sv_.writeMicroseconds(ESC_PWM_MIN_US);
    current_us_ = ESC_PWM_MIN_US;
}
