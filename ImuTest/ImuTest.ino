#include <Arduino.h>
#include <MPU6050_light.h>
#include <Wire.h>
#include <cmath>

/// This is a temporary project to test the MPU6050. It should be kept simple.

constexpr unsigned long kTelemetryPeriodMs = 100UL;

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


// Returns an angle in degrees around an axis.
float getAngle() {
    static float gyroAngle = 0.0f;
    static unsigned long lastMicros = micros();
    static bool initialized = false;

    const unsigned long nowMicros = micros();
    float dt = (nowMicros - lastMicros) * 1.0e-6f;
    lastMicros = nowMicros;

    if (!initialized) {
        angle = atan2(
            imu.getAccY(),
            imu.getAccZ()
        ) * 180.0f / PI;
        initialized = true;
    }

    // Gyro angle is flawed because it drifts over time. But it is good for short term changes.
    gyroAngle += imu.getGyroX() * dt;

    // Accelerometer angle is flawed because it does not use normal degrees but rather a range from 0 to 64 which is positive forward and backward, so you cant differentiate.
    float accAngle = atan2(
        imu.getAccY(),
        imu.getAccZ()
    ) * 180.0f / PI;

    // Complementary filter
    float angle = ????????

    return angle;
}

void loop() {
    static unsigned long lastTelemetryMs = 0;

    imu.update();

    // Angle is the important value. It should be an angle around an axis.
    float angle = getAngle();

    static float accXRate = 0.0f;
    accXRate += imu.getGyroX();
    static float accYRate = 0.0f;
    accYRate += imu.getGyroY();
    static float accZRate = 0.0f;
    accZRate += imu.getGyroZ();

    // Do not change that we print all this.
   const unsigned long nowMs = millis();
    if ((nowMs - lastTelemetryMs) >= kTelemetryPeriodMs) {
        Serial.print("a:");
        Serial.print(angle);
        Serial.print(",ax:");
        Serial.print(imu.getAngleX());      // 3
        Serial.print(",ay:");
        Serial.print(imu.getAngleY());      // 4
        Serial.print(",az:");
        Serial.print(imu.getAngleZ());
        Serial.print(",acx:");
        Serial.print(imu.getAccX());
        Serial.print(",acy:");
        Serial.print(imu.getAccY());
        Serial.print(",acz:");
        Serial.print(imu.getAccZ());
        Serial.print(",gx");
        Serial.print(imu.getGyroX());
        Serial.print(",gy");
        Serial.print(imu.getGyroY());
        Serial.print(",gz");
        Serial.print(imu.getGyroZ());
        Serial.print(",rx");
        Serial.print(accXRate);
        Serial.print(",ry");
        Serial.print(accYRate);
        Serial.print(",rz");
        Serial.print(accZRate);

   
        Serial.print("\n");  
        lastTelemetryMs = nowMs;
    }
}
