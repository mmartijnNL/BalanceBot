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


// Returns an angle in degrees. Up = 0, Forward = 90, Backward = -90, Down = 180/-180.
float getAngle() {
    static unsigned long lastTelemetryMs = 0;
    static float gyroAngle = 0.0f;
    static unsigned long lastMicros = micros();
    const unsigned long nowMicros = micros();
    float dt = (nowMicros - lastMicros) * 1.0e-6f;
    lastMicros = nowMicros;

    // Gyro angle is flawed because it drifts over time. But it is good for short term changes.
    gyroAngle += imu.getGyroX() * dt;

    // Accelerometer angle is flawed because it does not use normal degrees but rather a range from 0 to 64 which is positive forward and backward, so you cant differentiate.
    float accAngle = atan2(
        imu.getAccY(),
        imu.getAccZ()
    ) * 180.0f / PI;

    // Calculate the angle.
    float angle = gyroAngle;


    // Do not change that we print all this.
   const unsigned long nowMs = millis();
    if ((nowMs - lastTelemetryMs) >= kTelemetryPeriodMs) {
        Serial.print("a:");
        Serial.print(angle);
        Serial.print(",ga:");
        Serial.print(gyroAngle);  
        Serial.print(",ca:");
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

    static float accXRate = 0.0f;
    accXRate += imu.getGyroX();
    static float accYRate = 0.0f;
    accYRate += imu.getGyroY();
    static float accZRate = 0.0f;
    accZRate += imu.getGyroZ();

}
