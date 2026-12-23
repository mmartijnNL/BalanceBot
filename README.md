
This project now targets a direct motor-control architecture using the `SimpleFOC` library:
- LOLIN32LITE runs both FOC loops and high-level coupling logic
- Two AS5600 magnetic sensors provide shaft feedback over I2C
- Two 3PWM BLDC drivers are controlled directly from the LOLIN32LITE

Balance control
- Throttle commands a travel speed up to certain m/s, converted to wheel rad/s using
  the certain mm wheel radius. Forward stick maps to negative signed wheel speed.
- Full-stick steering mixes opposite 0.88 V offsets into the two motor commands.
- The outer speed PI compares that target with encoder-measured speed and
  computes a lean target. Its integral corrects sustained speed error from load
  or balance bias; at the target speed it retains the lean needed for that load.
- The inner angle PD outputs motor voltage directly, using SimpleFOC
  `MotionControlType::torque` with `TorqueControlType::voltage`. There is no motor
  velocity PID between the balance loop and the wheels. Without current sensing,
  this is voltage-based torque control, not regulated current or measured torque.
- There is no tilt cap or target-angle slew limit. Motor output remains limited
  to 12 V. Speed-integrator anti-windup includes steering's voltage headroom.
  The speed integral resets on throttle release, reversal and falls, so stored
  load correction does not delay braking or carry into recovery.
- Stored speed correction also clears when it opposes the current speed error,
  so it cannot keep demanding acceleration after overspeed. Persistent speed error
  builds correction even while the body is catching up with the requested lean.
  Anti-windup uses motor voltage headroom, not normal angle-tracking error.
- The angle loop does not accumulate torque bias: after a disturbance, zero
  angle error and zero gyro rate produce zero balance voltage.
- The lean sign matches the negative-angle-feedback balance loop. At neutral,
  the target opposes measured travel; do not flip motor directions to tune speed control.
- Inner-loop damping uses the X-axis gyro rate, not changes in the lean target,
  to avoid derivative kicks when throttle changes.
- Controller gains and state live in
  [BalanceControl.h](BalanceBotLolin32lite/BalanceControl.h). Gains require hardware
  tuning; a 3 m/s command is not a guarantee of achievable speed or carpet traction.
- Fallen/self-righting throttle and steering also use voltage commands.

Controller regression tests (host C++ compiler, no robot required):

```sh
g++ -std=c++11 -Wall -Wextra -Werror tests/BalanceControlTest.cpp -o /tmp/balance-control-test
/tmp/balance-control-test
```


Parts list
MPU6050 GY-521 6DOF IMU (3-axis accelerometer + gyroscope)

2x 2804 BLDC hollow-shaft motor 
2x AS5600 magnetic encoder set (FOC support)

2x Simple FOC mini

LOLIN32 Lite (ESP32)
