#include "ServoControl.h"
#include "config.h"
#include "MathUtils.h"
#include <Arduino.h>

static constexpr uint8_t  LEDC_RES_BITS = 16;
static constexpr uint32_t LEDC_MAX = (1u << LEDC_RES_BITS) - 1;

// Standard servo pulse limits
static constexpr uint16_t SERVO_MIN_US = 1000;
static constexpr uint16_t SERVO_MAX_US = 2000;
static constexpr uint16_t SERVO_CENTER = 1500;

ServoControl::ServoControl() : initialised_(false) {
    for (int i = 0; i < NUM_SERVOS; i++) {
        chans_[i]    = 0;
        pins_[i]     = 0;
        us_[i]       = SERVO_CENTER;
        trims_[i]    = 0;
        reversed_[i] = false;
    }
}

bool ServoControl::begin(uint8_t pinAilL, uint8_t pinAilR,
                         uint8_t pinElev, uint8_t pinRud,
                         uint8_t ledcStartChannel) {

    pins_[AIL_L] = pinAilL;
    pins_[AIL_R] = pinAilR;
    pins_[ELEV]  = pinElev;
    pins_[RUD]   = pinRud;

    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        chans_[i] = ledcStartChannel + i;

        ledcSetup(chans_[i], 50, LEDC_RES_BITS);   // 50Hz servo
        ledcAttachPin(pins_[i], chans_[i]);
    }

    initialised_ = true;
    neutral();
    return true;
}

void ServoControl::writeUs(Channel ch, uint16_t us) {
    if (!initialised_) return;

    /* Reversal: reflect the pulse around the trimmed center so that a
       deflection of +X µs becomes −X µs (and vice-versa). */
    if (reversed_[ch]) {
        int32_t c = (int32_t)(SERVO_CENTER + trims_[ch]);
        us = (uint16_t)mu::clamp<int32_t>(2 * c - (int32_t)us,
                                           SERVO_MIN_US, SERVO_MAX_US);
    } else {
        us = mu::clamp<uint16_t>(us, SERVO_MIN_US, SERVO_MAX_US);
    }

    uint32_t duty =
        (uint32_t)((float)us * 50.0f * (LEDC_MAX + 1)) / 1000000.0f;

    ledcWrite(chans_[ch], duty);

    us_[ch] = us;
}

void ServoControl::neutral() {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        writeUs((Channel)i, (uint16_t)(SERVO_CENTER + trims_[i]));
    }
}
