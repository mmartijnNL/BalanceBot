#include <Arduino.h>
#include <MPU6050_light.h>
#include <Wire.h>
#include <cmath>

/// This is a temporary project to test the MPU6050. It should be kept simple.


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
    constexpr float alpha = 0.98f; // based towards accelerometer
    static float fusedAngle = 0.0f;

    lastMicros = nowMicros;

    float gyroRate = imu.getGyroX();
    fusedAngle += gyroRate * dt;
    float accAngle = getAccAngle();

    fusedAngle = alpha * fusedAngle + (1.0f - alpha) * accAngle;

    float angle  = normalizeAngle(fusedAngle);

    // Do not change that we print all this.
    static unsigned long lastTelemetryMs = 0;
    const unsigned long nowMs = millis();
    if ((nowMs - lastTelemetryMs) >= kTelemetryPeriodMs) {
        Serial.print("a:");
        Serial.print(angle);
        Serial.print(",fusedAngle:");
        Serial.print(fusedAngle);
        Serial.print(",accAngle:");
        Serial.print(accAngle);
        Serial.print(",sAccAngle:");
        Serial.print(startAccAngle);
   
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
