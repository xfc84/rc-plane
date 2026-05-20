#include "config.h"

#if FEATURE_BATTERY

#include "Battery.h"

static constexpr float ADC_REF = 3.3f;

Battery::Battery() : pin_(0), v_(0), lowV_(BATT_LOW_VOLT), critV_(BATT_CRIT_VOLT) {}

bool Battery::begin(uint8_t adcPin) {
    pin_ = adcPin;
    analogReadResolution(12);
    analogSetPinAttenuation(pin_, ADC_11db);
    return true;
}

void Battery::update() {
    int raw = analogRead(pin_);
    float v_at_pin = ((float)raw / ADC_RAW_MAX) * ADC_REF;
    float v_meas   = v_at_pin * BATT_DIVIDER_RATIO;
    /* Simple LPF */
    v_ = 0.9f * v_ + 0.1f * v_meas;
}

#endif /* FEATURE_BATTERY */
