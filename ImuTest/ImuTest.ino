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
    
    // Calibrate gyro only. Do NOT calibrate accelerometer — it shifts the acc axes
    // based on startup orientation, which breaks the atan2 angle formula.
    imu.calcOffsets(true, false);

    imu.update();

    Serial.println("Initialized.");
}

// Returns an angle in degrees. Up = 0, Forward = +90, Backward = -90, Down = weirdness but who cares???.
float getAngle() {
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


    // Do not change that we print all this.
    static unsigned long lastTelemetryMs = 0;
    const unsigned long nowMs = millis();
    if ((nowMs - lastTelemetryMs) >= kTelemetryPeriodMs) {
        Serial.print("a:");
        Serial.print(angle);
        Serial.print(",fa:");
        Serial.print(fusedAngle);
        Serial.print(",gpa:");
        Serial.print(gyroPredictedAngle);
        Serial.print(",acc:");
        Serial.print(accAngle);
        Serial.print(",acc:");
        Serial.print(accAngle);
   
        Serial.print("\n");  
        lastTelemetryMs = nowMs;
    }


    return angle;
}

void loop() {

    imu.update();

    // Angle is the important value. It should be an angle around an axis.
    float angle = getAngle();


}
