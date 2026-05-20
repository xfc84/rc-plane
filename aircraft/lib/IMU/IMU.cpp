#include "IMU.h"
#include "config.h"
#include "pins.h"
#include "MathUtils.h"
#include <math.h>

static constexpr float ACC_LSB_PER_G    = 16384.0f;
static constexpr float GYRO_LSB_PER_DPS = 131.0f;

IMU::IMU()
: fRoll_(COMP_FILTER_ALPHA), fPitch_(COMP_FILTER_ALPHA),
  bx_(0), by_(0), bz_(0),
  gx_dps_(0), gy_dps_(0), gz_dps_(0),
  roll_(0), pitch_(0), yaw_(0),
  healthy_(false) {}

bool IMU::begin() {

    Serial.println("[IMU] =================================");
    Serial.println("[IMU] begin()");
    Serial.printf("[IMU] SDA pin: %d\n", PIN_I2C_SDA);
    Serial.printf("[IMU] SCL pin: %d\n", PIN_I2C_SCL);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);

    Serial.println("[IMU] Wire.begin OK");

    // Scan I2C bus
    Serial.println("[IMU] Scanning I2C bus...");

    uint8_t found = 0;

    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);

        if (Wire.endTransmission() == 0) {
            Serial.printf("[IMU] I2C device found at 0x%02X\n", addr);
            found++;
        }

        delay(2);
    }

    if (found == 0) {
        Serial.println("[IMU] ERROR: No I2C devices found!");
    }

    Serial.println("[IMU] Initializing MPU6050...");

    mpu_.initialize();

    Serial.println("[IMU] Testing connection...");

    healthy_ = true;

// Verify by attempting a real sensor read
int16_t ax, ay, az, gx, gy, gz;

mpu_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

if (ax == 0 && ay == 0 && az == 0 &&
    gx == 0 && gy == 0 && gz == 0) {

    Serial.println("[IMU] no sensor data");
    healthy_ = false;
    return false;
}

Serial.println("[IMU] sensor responding");

    Serial.printf("[IMU] testConnection() = %s\n",
                  healthy_ ? "SUCCESS" : "FAILED");

    if (!healthy_) {
        Serial.println("[IMU] MPU6050 NOT detected!");
        return false;
    }

    Serial.println("[IMU] Configuring ranges...");

    mpu_.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu_.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    mpu_.setDLPFMode(MPU6050_DLPF_BW_42);

    Serial.println("[IMU] Configuration done");
    Serial.println("[IMU] =================================");

    return true;
}

void IMU::calibrateGyro(uint16_t samples) {

    Serial.println("[IMU] Gyro calibration started");

    int32_t sx = 0, sy = 0, sz = 0;
    int16_t ax, ay, az, gx, gy, gz;

    for (uint16_t i = 0; i < samples; i++) {

        mpu_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

        sx += gx;
        sy += gy;
        sz += gz;

        if ((i % 100) == 0) {
            Serial.printf("[IMU] Cal sample %u/%u gx=%d gy=%d gz=%d\n",
                          i, samples, gx, gy, gz);
        }

        delay(1);
    }

    bx_ = (float)sx / samples;
    by_ = (float)sy / samples;
    bz_ = (float)sz / samples;

    Serial.printf("[IMU] Gyro bias X: %.2f\n", bx_);
    Serial.printf("[IMU] Gyro bias Y: %.2f\n", by_);
    Serial.printf("[IMU] Gyro bias Z: %.2f\n", bz_);

    Serial.println("[IMU] Gyro calibration complete");
}

void IMU::update(float dt) {

    int16_t ax, ay, az, gx, gy, gz;

    mpu_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    // Detect dead sensor / frozen bus
    if (ax == 0 && ay == 0 && az == 0 &&
        gx == 0 && gy == 0 && gz == 0) {

        Serial.println("[IMU] WARNING: all sensor values are ZERO");
    }

    float axg = ax / ACC_LSB_PER_G;
    float ayg = ay / ACC_LSB_PER_G;
    float azg = az / ACC_LSB_PER_G;

    gx_dps_ = (gx - bx_) / GYRO_LSB_PER_DPS;
    gy_dps_ = (gy - by_) / GYRO_LSB_PER_DPS;
    gz_dps_ = (gz - bz_) / GYRO_LSB_PER_DPS;

    float accelRoll =
        mu::rad2deg(atan2f(ayg, azg));

    float accelPitch =
        mu::rad2deg(
            atan2f(-axg,
                   sqrtf(ayg * ayg + azg * azg)));

    // NaN detection
    if (isnan(accelRoll) || isnan(accelPitch)) {
        Serial.println("[IMU] ERROR: NaN detected in accel angles");
    }

    roll_  = fRoll_.update(gx_dps_,  accelRoll,  dt) - IMU_MOUNT_ROLL_DEG;
    pitch_ = fPitch_.update(gy_dps_, accelPitch, dt) - IMU_MOUNT_PITCH_DEG;

    yaw_ = mu::wrap180(yaw_ + gz_dps_ * dt);
}
