#include "ESC.h"
#include "config.h"
#include "MathUtils.h"

static constexpr uint8_t  LEDC_RES_BITS = 16;
static constexpr uint32_t LEDC_MAX      = (1u << LEDC_RES_BITS) - 1u;
static constexpr uint32_t PERIOD_US     = 1000000u / ESC_PWM_FREQ_HZ;

ESC::ESC() : pin_(0), chan_(0), current_us_(ESC_PWM_MIN_US), initialised_(false) {}

bool ESC::begin(uint8_t pin, uint8_t ledcChan) {
    pin_ = pin; chan_ = ledcChan;
    ledcSetup(chan_, ESC_PWM_FREQ_HZ, LEDC_RES_BITS);
    ledcAttachPin(pin_, chan_);
    writeUs(ESC_PWM_MIN_US);
    initialised_ = true;
    return true;
}

void ESC::arm() {
    writeUs(ESC_PWM_MIN_US);
    delay(2200);
}

void ESC::setThrottlePct(uint8_t pct) {
    pct = mu::clamp<uint8_t>(pct, 0, 100);
    writeUs(ESC_PWM_MIN_US + (uint16_t)(pct * 10));
}

void ESC::cut() { writeUs(ESC_PWM_MIN_US); }

void ESC::writeUs(uint16_t us) {
    if (!initialised_) return;
    us = mu::clamp<uint16_t>(us, ESC_PWM_MIN_US, ESC_PWM_MAX_US);
    uint32_t duty = (uint32_t)us * LEDC_MAX / PERIOD_US;
    ledcWrite(chan_, duty);
    current_us_ = us;
}
