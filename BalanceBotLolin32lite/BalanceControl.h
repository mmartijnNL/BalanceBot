#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

#include <cmath>

namespace balance_control {

constexpr float kWheelRadiusMeters = 0.052f;
constexpr float kAngleP = 0.16f;   // V/degree
constexpr float kAngleD = 0.005f;  // V/(degree/s)
constexpr float kSpeedP = 1.0f;   // 1/s
constexpr float kSpeedI = 1.0f;   // 1/s^2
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
        // Discard the old load bias when the operator requests braking or reversal.
        if ((targetWheelVelocity == 0.0f && previousTarget_ != 0.0f)
            || targetWheelVelocity * previousTarget_ < 0.0f) {
            speedIntegral_ = 0.0f;
        }
        previousTarget_ = targetWheelVelocity;

        float error = targetWheelVelocity - wheelVelocity;
        if (std::fabs(error) < kSpeedDeadbandRadPerSec) {
            error = 0.0f;
        }
        const float speedError = error * kWheelRadiusMeters;
        // Old load correction must not override a newly reversed speed error.
        if (speedError * speedIntegral_ < 0.0f) {
            speedIntegral_ = 0.0f;
        }
        const float currentAngle = getTargetAngle(speedError, speedIntegral_);
        const float candidateIntegral = speedIntegral_ + speedError * dtSeconds;
        const float candidateAngle = getTargetAngle(speedError, candidateIntegral);
        const float candidateVoltage = getVoltage(angle, candidateAngle, gyroRate);

        // Do not wind up the speed loop while the body is behind its lean target.
        const bool trackingLean = std::fabs(angle - candidateAngle)
            <= std::fabs(angle - currentAngle);
        if ((trackingLean && std::fabs(candidateVoltage) <= voltageLimit)
            || std::fabs(candidateIntegral) < std::fabs(speedIntegral_)) {
            speedIntegral_ = candidateIntegral;
        }

        const float targetAngle = getTargetAngle(speedError, speedIntegral_);
        const float voltage = getVoltage(angle, targetAngle, gyroRate);
        return {targetAngle, std::fmax(-voltageLimit, std::fmin(voltage, voltageLimit))};
    }

    void reset() {
        speedIntegral_ = 0.0f;
        previousTarget_ = 0.0f;
    }

private:
    static float getTargetAngle(float speedError, float integral) {
        const float acceleration = kSpeedP * speedError + kSpeedI * integral;
        // Preserve the established IMU and motor-direction convention.
        return -std::atan2(acceleration, kGravity) * kRadiansToDegrees;
    }

    static float getVoltage(float angle, float targetAngle, float gyroRate) {
        return -kAngleP * (angle - targetAngle) - kAngleD * gyroRate;
    }

    float speedIntegral_ = 0.0f;
    float previousTarget_ = 0.0f;
};

}  // namespace balance_control

#endif
