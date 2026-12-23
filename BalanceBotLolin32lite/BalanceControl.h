#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

#include <cmath>

namespace balance_control {

constexpr float kWheelRadiusMeters = 0.052f;
constexpr float kAngleP = 0.32f;   // V/degree
constexpr float kAngleD = 0.01f;  // V/(degree/s)
constexpr float kSpeedP = 2.0f;   // 1/s
constexpr float kSpeedI = 0.2f;   // 1/s^2
constexpr float kSpeedDeadbandRadPerSec = 0.75f;
constexpr float kGravity = 9.81f;
constexpr float kRadiansToDegrees = 57.29577951308232f;

struct Output {
    float targetAngle;
    float voltage;
};

class Controller {
public:
    Output update(float angle, float gyroRate, float wheelVelocity,
                  float targetWheelVelocity, float dtSeconds, float voltageLimit) {
        float error = targetWheelVelocity - wheelVelocity;
        if (std::fabs(error) < kSpeedDeadbandRadPerSec) {
            error = 0.0f;
        }
        const float speedError = error * kWheelRadiusMeters;
        const float candidateIntegral = speedIntegral_ + speedError * dtSeconds;
        const float candidateAngle = getTargetAngle(speedError, candidateIntegral);
        const float candidateVoltage = getAnglePDVoltage(angle, candidateAngle, gyroRate);

        // Normal angle-tracking error must not disable speed regulation.
        if (std::fabs(candidateVoltage) <= voltageLimit
            || std::fabs(candidateIntegral) < std::fabs(speedIntegral_)) {
            speedIntegral_ = candidateIntegral;
        }

        const float targetAngle = getTargetAngle(speedError, speedIntegral_);
        const float voltage = getAnglePDVoltage(angle, targetAngle, gyroRate);
        return {targetAngle, std::fmax(-voltageLimit, std::fmin(voltage, voltageLimit))};
    }

    void reset() {
        speedIntegral_ = 0.0f;
    }

private:
    static float getTargetAngle(float speedError, float integral) {
        const float acceleration = kSpeedP * speedError + kSpeedI * integral;
        // Preserve the established IMU and motor-direction convention.
        return -std::atan2(acceleration, kGravity) * kRadiansToDegrees;
    }

    static float getAnglePDVoltage(float angle, float targetAngle, float gyroRate) {
        return -kAngleP * (angle - targetAngle) - kAngleD * gyroRate;
    }

    float speedIntegral_ = 0.0f;
};

}  // namespace balance_control

#endif
