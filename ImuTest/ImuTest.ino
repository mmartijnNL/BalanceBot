#include <Arduino.h>
#include <MPU6050_light.h>
#include <Wire.h>
#include <cmath>

/// This is a temporary project to test the MPU6050. It should be kept simple.

constexpr unsigned long kTelemetryPeriodMs = 100UL;
constexpr float kComplementaryAlpha = 0.98f;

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

// Create Sensors
TwoWire i2cLeft = TwoWire(0);

MPU6050 imu = MPU6050(i2cLeft);

void setup() {
    Serial.begin(460800);
    delay(250);
    Serial.println("\nInitializing");

    // Initialize sensors
    i2cLeft.begin(22, 19, 100000); 

    byte imuStatus = imu.begin();
    while (imuStatus != 0) {
        Serial.print("MPU6050 init failed, status=");
        Serial.println(static_cast<int>(imuStatus));
        imuStatus = imu.begin();
    }
    
    // Calibrate start angle
    imu.calcOffsets(true, true);

    imu.update();

    Serial.println("Initialized.");
}

// Returns an angle in degrees. Up = 0, Forward = +90, Backward = -90, Down = 180/-180.
float getAngle() {
    static unsigned long lastTelemetryMs = 0;
    static float gyroAngle = 0.0f;
    static float fusedAngle = 0.0f;
    static bool filterInitialized = false;
    static unsigned long lastMicros = micros();
    const unsigned long nowMicros = micros();
    float dt = (nowMicros - lastMicros) * 1.0e-6f;
    lastMicros = nowMicros;

    // Use X gyro with Y/Z accelerometer pitch so both sensors represent the same tilt axis.
    const float gyroRate = imu.getGyroX();

    // Gyro-only angle (for telemetry comparison, drifts over time).
    gyroAngle += gyroRate * dt;

    // Accelerometer X-axis pitch: choose the equivalent signed representation
    // that best matches gyro prediction, so forward/backward don't collapse.
    const float accAngleRaw = atan2f(imu.getAccY(), imu.getAccZ()) * 180.0f / PI;
    const float gyroPredictedAngle = fusedAngle + gyroRate * dt;
    float accAngle = nearestEquivalentAngle(gyroPredictedAngle, accAngleRaw);

    // Initialize complementary filter from accelerometer on first call.
    if (!filterInitialized) {
        fusedAngle = accAngle;
        filterInitialized = true;
    }

    // Complementary filter: trust gyro short-term and accelerometer long-term.
    fusedAngle = kComplementaryAlpha * gyroPredictedAngle
              + (1.0f - kComplementaryAlpha) * accAngle;
    float angle = fusedAngle * 2.0f;


    // Do not change that we print all this.
   const unsigned long nowMs = millis();
    if ((nowMs - lastTelemetryMs) >= kTelemetryPeriodMs) {
        Serial.print("a:");
        Serial.print(angle);
        Serial.print(",ga:");
        Serial.print(gyroAngle);  
        Serial.print(",ca:");
        Serial.print(accAngle);  
        Serial.print(",car:");
        Serial.print(accAngleRaw);  
   
        Serial.print("\n");  
        lastTelemetryMs = nowMs;
    }

    return angle;
}

void loop() {

    imu.update();

    // Angle is the important value. It should be an angle around an axis.
    float angle = getAngle();

    static float accXRate = 0.0f;
    accXRate += imu.getGyroX();
    static float accYRate = 0.0f;
    accYRate += imu.getGyroY();
    static float accZRate = 0.0f;
    accZRate += imu.getGyroZ();

}
