#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

#include "config.h"
#include "types.h"
#include "LoRaPacket.h"
#include "IMU.h"
#include "PID.h"
#include "ESC.h"
#include "ServoControl.h"

#if FEATURE_BATTERY
  #include "Battery.h"
#endif

class FlightController {
public:
    FlightController();
    bool begin();
    void applyCommand(const CommandPacket &cmd);
    void enterFailsafe();
    void tick(float dt);
    void slowTick();
    const FlightState& state() const { return state_; }

    /** Current pulse width (µs) being sent to a servo channel. */
    uint16_t servoUs(ServoControl::Channel ch) const {
        return servos_.currentUs(ch);
    }

private:
    void runManual(float dt);
    void runStabilize(float dt);
    void mixAndOutput(float rollOut, float pitchOut, float yawOut);

    IMU            imu_;
    PID            pidRoll_, pidPitch_, pidYaw_;
    ESC            esc_;
    ServoControl   servos_;
#if FEATURE_BATTERY
    Battery        batt_;
#endif

    FlightState    state_;
    FlightTarget   target_;
    portMUX_TYPE   mux_;
};

#endif
