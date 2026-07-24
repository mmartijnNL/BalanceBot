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
constexpr float kP = 0.08f;  // Proportional: stiffness, how hard the bot fights tilt
constexpr float kI = 0.0f;  // Integral: corrects steady-state lean / drift
constexpr float kD = 0.000002f;  // Derivative: damping, reduces oscillation

constexpr float kWheelVelocityDampingGain = 0.06f;

constexpr float kSupplyVoltage = 16.8f;         // 4S LiPo: full=16.8 low=14
constexpr float kMotorVoltageLimit = 8.0f;
constexpr float kLeftMotorDirection =   1.0f;   // Reverse if needed
constexpr float kRightMotorDirection =  -1.0f;  // Reverse if needed

// Radio Control
bool kEnableRcReceiver = false;
constexpr float kRcThrottleAngleGain =  40.0f;
constexpr float kRcSteerTorqueGain =    20.0f;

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

// Returns an angle in degrees. Up = 0, Forward = +90, Backward = -90, Down = weirdness but who cares???.
float getAngle() {
    static constexpr float kComplementaryAlpha = 0.98f;
    static float gyroAngle = 0.0f;
    static float fusedAngle = 0.0f;
    static unsigned long lastMicros = micros();
    const unsigned long nowMicros = micros();
    float dt = (nowMicros - lastMicros) * 1.0e-6f;
    lastMicros = nowMicros;

    // Gyro angle (drifts)
    const float gyroRate = imu.getGyroX();

    // Acc angle (no drift, but weird)
    const float accAngleRaw = atan2f(imu.getAccY(), imu.getAccZ()) * 180.0f / PI;
    // Magically fix acc angle weirdness (mostly)
    const float gyroPredictedAngle = fusedAngle + gyroRate * dt;
    float accAngle = nearestEquivalentAngle(gyroPredictedAngle, accAngleRaw);

    // Use regular complementary filter for non drifting stable angle.
    fusedAngle = kComplementaryAlpha * gyroPredictedAngle
              + (1.0f - kComplementaryAlpha) * accAngle;
    // The result is still a little weird, but if we multiply by 2 it becomes almost pefect. Except for upside down for some reason. But we don't care about that.  
    float angle = fusedAngle * 2.0f;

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

void emitTelemetry(unsigned long nowMs,
    float angle,
    float targetAngle,
    float leftWheelVelocity,
    float rightWheelVelocity) {
    if (!kEnableTelemetry) return;
    if ((nowMs - lastTelemetryMs) < kTelemetryPeriodMs) return;

    char telemetryLine[256];
    const int n = snprintf(
        telemetryLine,
        sizeof(telemetryLine),
        // Keep each line compact so it fits typical UART TX buffers without blocking.
        "angle:%.2f,target:%.2f,left:%.3f,right:%.3f\n",
        static_cast<double>(angle),
        static_cast<double>(targetAngle),
        static_cast<double>(leftWheelVelocity),
        static_cast<double>(rightWheelVelocity));

    if (n > 0 && n < static_cast<int>(sizeof(telemetryLine))) {
        // Skip rather than block: motor loop timing is more important than telemetry.
        const int available = Serial.availableForWrite();
        if (available <= 0) return;
        if (available < n) return;
        Serial.write(reinterpret_cast<const uint8_t*>(telemetryLine), static_cast<size_t>(n));
        lastTelemetryMs = nowMs;
    }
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
    
    imu.calcOffsets(true, true);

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

    // Angle in degrees
    const float angle = getAngle();

    const unsigned long nowMs = millis();
    const float dtSeconds = static_cast<float>(nowMs - lastLoopMs) * 0.001f;
    lastLoopMs = nowMs;

    const float rcThrottle = getRcChannel(rcThrottlePulseUs, rcThrottleLastUpdateUs);
    const float rcSteer    = getRcChannel(rcSteerPulseUs,    rcSteerLastUpdateUs);

    // Auto enable RC control.
    if(!kEnableRcReceiver && (rcThrottle > 0.3f || rcSteer > 0.3f || rcSteer < -0.3f))
    {
        Serial.println("Enabling RC control");
        kEnableRcReceiver = true;
    }

    const float targetAngle = (kEnableRcReceiver ? rcThrottle : 0.0f) * kRcThrottleAngleGain;
    const float errorAngle = angle - targetAngle;

    // Integral: accumulate error over time
    errorAngleIntegral += errorAngle * dtSeconds;

    const float balanceTorqueTarget =
        (-kP * errorAngle)                     // Proportional
        - (kI * errorAngleIntegral)                     // Integral
        - (kD * (errorAngle - lastErrorAngle) / dtSeconds);          // Derivative

    lastErrorAngle = errorAngle;
        
    const float steerTorque = (kEnableRcReceiver ? rcSteer : 0.0f)  * kRcSteerTorqueGain;

    float leftTorque = balanceTorqueTarget - steerTorque;
    float rightTorque = balanceTorqueTarget + steerTorque;

    leftMotor.move(kLeftMotorDirection * leftTorque);
    rightMotor.move(kRightMotorDirection * rightTorque);

    emitTelemetry(
        nowMs,
        angle,
        targetAngle,
        leftMotor.shaft_velocity,
        rightMotor.shaft_velocity);
}

#endif // BALANCE_BOT_LOLIN32LITE_INO