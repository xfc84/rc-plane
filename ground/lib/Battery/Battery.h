#ifndef BATTERY_H
#define BATTERY_H

#include "config.h"

#if FEATURE_BATTERY

#include <Arduino.h>

class Battery {
public:
    Battery();
    bool  begin(uint8_t adcPin);
    void  update();
    float voltage()    const { return v_; }
    bool  isLow()      const { return v_ < lowV_; }
    bool  isCritical() const { return v_ < critV_; }

private:
    uint8_t pin_;
    float   v_;
    float   lowV_, critV_;
};

#endif /* FEATURE_BATTERY */
#endif /* BATTERY_H */
