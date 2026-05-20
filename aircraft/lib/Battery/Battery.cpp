#include "config.h"

#if FEATURE_BATTERY

#include "Battery.h"

static constexpr float ADC_REF       = 3.3f;
static constexpr float ADC_MAX_COUNT = 4095.0f;

Battery::Battery()
: pin_(0), v_lpf_(0.05f, 12.0f),
  lowV_(BATT_LOW_VOLT), critV_(BATT_CRIT_VOLT) {}

bool Battery::begin(uint8_t adcPin) {
    pin_ = adcPin;
    analogReadResolution(12);
    analogSetPinAttenuation(pin_, ADC_11db);
    return true;
}

void Battery::update() {
    int raw = analogRead(pin_);
    float vAtPin = (raw / ADC_MAX_COUNT) * ADC_REF;
    float vPack  = vAtPin * BATT_DIVIDER_RATIO;
    v_lpf_.update(vPack);
}

#endif /* FEATURE_BATTERY */
