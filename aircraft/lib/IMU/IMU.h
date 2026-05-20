#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include "Filters.h"

class IMU {
public:
    IMU();
    bool begin();
    void calibrateGyro(uint16_t samples = 1000);
    void update(float dt);

    float roll()  const { return roll_; }
    float pitch() const { return pitch_; }
    float yaw()   const { return yaw_; }
    float rollRate()  const { return gx_dps_; }
    float pitchRate() const { return gy_dps_; }
    float yawRate()   const { return gz_dps_; }
    bool  healthy() const { return healthy_; }

private:
    MPU6050 mpu_;
    flt::Complementary fRoll_, fPitch_;
    float bx_, by_, bz_;
    float gx_dps_, gy_dps_, gz_dps_;
    float roll_, pitch_, yaw_;
    bool  healthy_;
};

#endif
