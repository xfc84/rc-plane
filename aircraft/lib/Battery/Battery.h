#ifndef BATTERY_H
#define BATTERY_H

#include "config.h"

#if FEATURE_BATTERY

#include <Arduino.h>
#include "Filters.h"

class Battery {
public:
    Battery();
    bool  begin(uint8_t adcPin);
    void  update();
    float voltage()    const { return v_lpf_.value(); }
    bool  isLow()      const { return v_lpf_.value() < lowV_;  }
    bool  isCritical() const { return v_lpf_.value() < critV_; }
    void  setThresholds(float low, float crit) { lowV_ = low; critV_ = crit; }

private:
    uint8_t  pin_;
    flt::LPF v_lpf_;
    float    lowV_, critV_;
};

#endif /* FEATURE_BATTERY */
#endif /* BATTERY_H */
