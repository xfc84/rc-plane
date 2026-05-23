#ifndef ESC_H
#define ESC_H

#include <Arduino.h>
#include <ESP32Servo.h>

class ESC {
public:
    ESC();
    bool     begin(uint8_t pin);
    void     setThrottlePct(uint8_t pct);   /* 0–100 % */
    void     cut();                          /* immediate 0 throttle */
    uint16_t currentUs() const { return current_us_; }

private:
    Servo    sv_;
    uint16_t current_us_;
};

#endif /* ESC_H */
