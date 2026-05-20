#ifndef ESC_H
#define ESC_H

#include <Arduino.h>

class ESC {
public:
    ESC();
    bool begin(uint8_t pin, uint8_t ledcChan = 0);
    void arm();
    void setThrottlePct(uint8_t pct);
    void cut();
    uint16_t currentUs() const { return current_us_; }

private:
    void writeUs(uint16_t us);
    uint8_t  pin_, chan_;
    uint16_t current_us_;
    bool     initialised_;
};

#endif
