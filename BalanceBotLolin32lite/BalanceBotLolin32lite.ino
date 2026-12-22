#ifndef BALANCE_BOT_LOLIN32LITE_INO
#define BALANCE_BOT_LOLIN32LITE_INO

#include <Arduino.h>
#include <SimpleFOC.h>
#include <MPU6050_light.h>
#include <Wire.h>
#include <cmath>
#include <cstdio>

namespace {

// PID tuning values
constexpr float kP = 0.16f;  // Proportional: stiffness, how hard the bot fights tilt
constexpr float kI = 0.0f;  // Integral: corrects steady-state lean / drift
constexpr float kD = 0.005f;  // Derivative: damping, reduces oscillation

// Outer speed loop: RC throttle commands a target wheel velocity; this loop
// converts velocity error into the lean angle needed to accelerate toward it.
// Inverted-pendulum physics: leaning θ makes the wheels accelerate at ~g·tan(θ),
// so the required lean is θ = atan(a / g). Release the throttle -> target
// velocity 0 -> target angle 0 -> the bot brakes itself to a stop (no coasting,
// no need to hold reverse).
constexpr float kOuterLoopVelocityGain = 4.0f;  // 1/s: velocity error -> desired acceleration
constexpr float kMaxTargetTiltDeg = 25.0f;      // Limit commanded tilt (fall-over check trips at ±60°)
constexpr float kGravity = 9.81f;

constexpr float kWheelVelocityDampingGain = 0.06f;

constexpr float kSupplyVoltage = 16.8f;         // 4S LiPo: full=16.8 low=14
constexpr float kMotorVoltageLimit = 12.0f;
constexpr float kLeftMotorDirection =   1.0f;   // Reverse if needed
constexpr float kRightMotorDirection =  -1.0f;  // Reverse if needed

// Radio Control
constexpr float kRcThrottleSpeedGain =  75.0f;   // Maps rcThrottle ±1 -> target wheel speed ±75 rad/s
constexpr float kRcSteerTorqueGain =    0.8f;

constexpr bool kEnableTelemetry = true;
constexpr unsigned long kTelemetryPeriodMs = 50UL;
constexpr unsigned long kSerialBaudRate = 460800UL;
constexpr float kDegreesToRadians =     0.017453292519943295f;
constexpr float kRadiansToDegrees =     57.29577951308232f;

TwoWire i2cLeft = TwoWire(0);
TwoWire i2cRight = TwoWire(1);

MagneticSensorI2C leftSensor = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C rightSensor = MagneticSensorI2C(AS5600_I2C);
MPU6050 imu = MPU6050(i2cLeft);

BLDCMotor leftMotor = BLDCMotor(7);     // 7 pole pairs
BLDCDriver3PWM leftDriver = BLDCDriver3PWM(23, 18, 5, 17);

BLDCMotor rightMotor = BLDCMotor(7);    // 7 pole pairs
BLDCDriver3PWM rightDriver = BLDCDriver3PWM(25, 26, 27, 14);

float errorAngleIntegral = 0.0f;
float lastErrorAngle = 0.0f;
unsigned long lastTelemetryMs = 0UL;
unsigned long lastLoopMs = 0UL;

float clampAbs(float value, float limit) {
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static float nearestEquivalentAngle(float referenceDeg, float candidateDeg) {
    float best = candidateDeg;
    float bestErr = fabsf(referenceDeg - candidateDeg);

    const float cands[5] = {
        candidateDeg + 180.0f,
        candidateDeg - 180.0f,
        -candidateDeg,
        -candidateDeg + 180.0f,
        -candidateDeg - 180.0f,
    };

    for (float c : cands) {
        const float err = fabsf(referenceDeg - c);
        if (err < bestErr) {
            bestErr = err;
            best = c;
        }
    }
    return best;
}

float normalizeAngle(float angle) {
    if (angle > 180.0f) {
        angle -= 360.0f;
    } else if (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

static float startAccAngle = 0.0f;
float getAccAngle() {

    // Acc angle (no drift, but weird)
    const float accAngle = atan2f(imu.getAccY(), imu.getAccZ()) * 180.0f / PI;

    if (startAccAngle == 0.0f) {
        startAccAngle = accAngle;
    }

    return normalizeAngle(accAngle - startAccAngle);
}

// Returns an angle in degrees.
float getAngle() {
    static unsigned long lastMicros = micros();
    const unsigned long nowMicros = micros();
    float dt = (nowMicros - lastMicros) * 1.0e-6f;
    constexpr unsigned long kTelemetryPeriodMs = 100UL;
    constexpr float alpha = 0.99f; // based towards gyro
    static float fusedAngle = 0.0f;

    lastMicros = nowMicros;

    float gyroRate = imu.getGyroX();
    fusedAngle += gyroRate * dt;
    float accAngle = getAccAngle();

    fusedAngle = alpha * fusedAngle + (1.0f - alpha) * accAngle;

    float angle  = normalizeAngle(fusedAngle);

    return angle;
}

// RC receiver state — written in ISRs, read in loop()
volatile unsigned long rcThrottleRiseUs = 0UL;
volatile unsigned long rcThrottlePulseUs = 1500UL;
volatile unsigned long rcThrottleLastUpdateUs = 0UL;
volatile unsigned long rcSteerRiseUs = 0UL;
volatile unsigned long rcSteerPulseUs = 1500UL;
volatile unsigned long rcSteerLastUpdateUs = 0UL;

void IRAM_ATTR onRcThrottleChange() {
    const unsigned long now = micros();
    if (digitalRead(39) == HIGH) {
        rcThrottleRiseUs = now;
    } else if (rcThrottleRiseUs != 0UL) {
        rcThrottlePulseUs = now - rcThrottleRiseUs;
        rcThrottleLastUpdateUs = now;
    }
}

void IRAM_ATTR onRcSteerChange() {
    const unsigned long now = micros();
    if (digitalRead(36) == HIGH) {
        rcSteerRiseUs = now;
    } else if (rcSteerRiseUs != 0UL) {
        rcSteerPulseUs = now - rcSteerRiseUs;
        rcSteerLastUpdateUs = now;
    }
}

// Non-blocking RC read — returns 0 if signal is stale (>100 ms)
float getRcChannel(volatile unsigned long& pulseUs, volatile unsigned long& lastUpdateUs) {
    constexpr unsigned long kRcPulseMin = 1000UL;
    constexpr unsigned long kRcPulseMax = 2000UL;
    constexpr unsigned long kRcPulseCenter = 1500UL;
    constexpr unsigned long kRcSignalTimeout = 100000UL;  // 100 ms
    if ((micros() - lastUpdateUs) > kRcSignalTimeout) return 0.0f;
    const unsigned long pulse = pulseUs;
    const unsigned long clamped = (pulse < kRcPulseMin) ? kRcPulseMin
        : (pulse > kRcPulseMax ? kRcPulseMax : pulse);
    return static_cast<float>(static_cast<long>(clamped) - static_cast<long>(kRcPulseCenter)) / 500.0f;
}

// Outer speed loop: turns an RC throttle (expressed as a target wheel velocity)
// into the lean angle the bot should hold. An inverted pendulum that leans by
// angle θ accelerates its wheels at roughly g·tan(θ), so to chase a velocity
// error we want acceleration a = kOuterLoopVelocityGain·(targetVelocity -
// velocity), which corresponds to a lean of θ = atan(a / g).
//
// This is what makes throttle-release stop the bot: when the stick centers,
// targetVelocity snaps to 0, so velocityError = -velocity. A bot still moving
// forward then leans *backward* to brake, decelerating to a stop and returning
// upright on its own — no coasting, no need to hold reverse.
//
// NOTE: the sign of the lean that produces forward motion depends on the IMU
// axis / motor-direction convention. If the bot accelerates the *wrong* way on
// hardware, negate kOuterLoopVelocityGain (or flip a motor direction constant).
float getTargetAngle(float velocity, float targetVelocity, float dtSeconds) {
    (void)dtSeconds;  // reserved for a future velocity-integral term
    const float velocityError = targetVelocity - velocity;
    const float desiredAcceleration = kOuterLoopVelocityGain * velocityError;
    // atan2(a, g) maps acceleration -> lean angle and saturates naturally.
    const float targetAngleRad = atan2f(desiredAcceleration, kGravity);
    const float targetAngleDeg = targetAngleRad * kRadiansToDegrees;
    return clampAbs(targetAngleDeg, kMaxTargetTiltDeg);
}

}  // namespace

void setup() {
    Serial.begin(kSerialBaudRate);
    delay(250);
    Serial.println("\nBalanceBot SimpleFOC boot");

    pinMode(39, INPUT);
    pinMode(36, INPUT);
    attachInterrupt(digitalPinToInterrupt(39), onRcThrottleChange, CHANGE);
    attachInterrupt(digitalPinToInterrupt(36), onRcSteerChange, CHANGE);

    i2cLeft.begin(22, 19, 100000); 
    i2cRight.begin(32, 33, 100000);

    byte imuStatus = imu.begin();
    while (imuStatus != 0) {
        Serial.print("MPU6050 init failed, status=");
        Serial.println(static_cast<int>(imuStatus));
        imuStatus = imu.begin();
    }
    
    imu.calcOffsets(true, false);  // Calibrate gyro only. Do NOT calibrate accelerometer — it shifts the acc axes based on startup orientation, which breaks the atan2 angle formula.

    imu.update();

    leftSensor.init(&i2cLeft);
    rightSensor.init(&i2cRight);

    leftMotor.linkSensor(&leftSensor);
    rightMotor.linkSensor(&rightSensor);

    leftDriver.voltage_power_supply = kSupplyVoltage;
    leftDriver.init();
    rightDriver.voltage_power_supply = kSupplyVoltage;
    rightDriver.init();

    leftMotor.linkDriver(&leftDriver);
    rightMotor.linkDriver(&rightDriver);

    leftMotor.controller = MotionControlType::torque;
    rightMotor.controller = MotionControlType::torque;

    leftMotor.voltage_limit = kMotorVoltageLimit;
    rightMotor.voltage_limit = kMotorVoltageLimit;

    leftMotor.useMonitoring(Serial);
    rightMotor.useMonitoring(Serial);

    leftMotor.init();
    rightMotor.init();
    leftMotor.initFOC();
    rightMotor.initFOC();

    // Init loop timing
    const unsigned long nowMs = millis();
    lastTelemetryMs = nowMs;
    lastLoopMs = nowMs;

    Serial.println("Init done.");
}

void loop() {
    leftMotor.loopFOC();
    rightMotor.loopFOC();

    imu.update();

    const unsigned long nowMs = millis();
    float dtSeconds = static_cast<float>(nowMs - lastLoopMs) * 0.001f;
    lastLoopMs = nowMs;

    const float rcThrottle = getRcChannel(rcThrottlePulseUs, rcThrottleLastUpdateUs);
    const float rcSteer    = getRcChannel(rcSteerPulseUs,    rcSteerLastUpdateUs);

    // Measured velocity and angle
    const float velocity = 0.5f * (kLeftMotorDirection  * leftMotor.shaft_velocity + kRightMotorDirection * rightMotor.shaft_velocity);
    const float angle = getAngle();
    // Target velocity and angle
    float targetVelocity = rcThrottle * kRcThrottleSpeedGain;
    if(targetVelocity < 1.0f && targetVelocity > -1.0f) {
        targetVelocity = 0.0f;
    }
    const float targetAngle = getTargetAngle(velocity, targetVelocity, dtSeconds);

    const float errorAngle = angle - targetAngle;

    // Integral: accumulate error over time
    errorAngleIntegral += errorAngle * dtSeconds;

    // Only balance if the bot didn't fall over yet.
    if(angle < 60.0f && angle > -60.0f)
    { 
        const float balanceTorqueTarget =
            (-kP * errorAngle)                     // Proportional
            - (kI * errorAngleIntegral)                     // Integral
            - (kD * (errorAngle - lastErrorAngle) / dtSeconds);          // Derivative

        lastErrorAngle = errorAngle;
            
        const float steerTorque = rcSteer * kRcSteerTorqueGain;

        float leftTorque = balanceTorqueTarget - steerTorque;
        float rightTorque = balanceTorqueTarget + steerTorque;

        leftMotor.move(kLeftMotorDirection * leftTorque);
        rightMotor.move(kRightMotorDirection * rightTorque);
    }
    else
    {
        // If the bot is falling over, reset the integral term to avoid windup.
        errorAngleIntegral = 0.0f;
        
        const float throttle = rcThrottle * 5.0f;  // Throttle gain for self righting
        const float steerTorque = rcSteer * kRcSteerTorqueGain;

        float leftTorque = throttle - steerTorque;
        float rightTorque = throttle + steerTorque;

        leftMotor.move(-kLeftMotorDirection * leftTorque);
        rightMotor.move(-kRightMotorDirection * rightTorque);
    }

    // Emit telemetry at a fixed period, but don't block the motor loop if the UART TX buffer is full.
    if (!kEnableTelemetry) return;
    if ((nowMs - lastTelemetryMs) < kTelemetryPeriodMs) return;

    char telemetryLine[256];
    const int n = snprintf(
        telemetryLine,
        sizeof(telemetryLine),
        // Keep each line compact so it fits typical UART TX buffers without blocking.
        "a:%.2f,ta:%.2f,v:%.3f,vt:%.3f\n",
        static_cast<double>(angle),
        static_cast<double>(targetAngle),
        static_cast<double>(velocity),
        static_cast<double>(targetVelocity));

    if (n > 0 && n < static_cast<int>(sizeof(telemetryLine))) {
        // Skip rather than block: motor loop timing is more important than telemetry.
        const int available = Serial.availableForWrite();
        if (available <= 0) return;
        if (available < n) return;
        Serial.write(reinterpret_cast<const uint8_t*>(telemetryLine), static_cast<size_t>(n));
        lastTelemetryMs = nowMs;
    }
}

#endif // BALANCE_BOT_LOLIN32LITE_INO