#include "../BalanceBotLolin32lite/BalanceControl.h"
#include <cassert>
#include <cstdio>

using balance_control::Controller;
using balance_control::Output;

void checkNear(float actual, float expected) {
    assert(std::fabs(actual - expected) < 0.0001f);
}

int main() {
    const float fullSpeed = 2.0f / balance_control::kWheelRadiusMeters;
    Controller forward;
    const Output start = forward.update(0, 0, 0, -fullSpeed, 0, 12);
    const Output halfway = forward.update(0, 0, -fullSpeed / 2, -fullSpeed, 0, 12);
    assert(start.targetAngle > halfway.targetAngle && halfway.targetAngle > 0);
    checkNear(forward.update(0, 0, -fullSpeed, -fullSpeed, 0, 12).targetAngle, 0);
    assert(forward.update(0, 0, -fullSpeed * 1.2f, -fullSpeed, 0, 12).targetAngle < 0);

    Controller reverse;
    const Output reverseStart = reverse.update(0, 0, 0, fullSpeed, 0, 12);
    checkNear(reverseStart.targetAngle, -start.targetAngle);
    checkNear(reverseStart.voltage, -start.voltage);

    // Sustained underspeed must build a correction, symmetrically in both directions.
    float loadAngle = halfway.targetAngle;
    for (int i = 0; i < 200; ++i) {
        const Output tracking = forward.update(
            loadAngle + 0.5f, 0, -fullSpeed / 2, -fullSpeed, 0.01f, 12);
        reverse.update(-loadAngle - 0.5f, 0, fullSpeed / 2, fullSpeed, 0.01f, 12);
        loadAngle = tracking.targetAngle;
    }
    const Output increasedEffort = forward.update(0, 0, -fullSpeed / 2, -fullSpeed, 0, 12);
    assert(std::fabs(increasedEffort.voltage) > std::fabs(halfway.voltage));
    const Output loaded = forward.update(0, 0, -fullSpeed, -fullSpeed, 0, 12);
    const Output reverseLoaded = reverse.update(0, 0, fullSpeed, fullSpeed, 0, 12);
    assert(loaded.targetAngle > 0);
    assert(loaded.targetAngle < 3.0f);
    checkNear(reverseLoaded.targetAngle, -loaded.targetAngle);

    const float directions[] = {-1.0f, 1.0f};
    for (float direction : directions) {
        Controller lowThrottle;
        const float target = direction * 0.6f / balance_control::kWheelRadiusMeters;
        for (int i = 0; i < 100; ++i) {
            lowThrottle.update(0, 0, 0, target, 0.01f, 12);
        }
        const Output atTarget = lowThrottle.update(0, 0, target, target, 0, 12);
        const float justAboveTarget = target
            + direction * 2 * balance_control::kSpeedDeadbandRadPerSec;
        const Output crossing = lowThrottle.update(0, 0, justAboveTarget, target, 0.001f, 12);
        // P may now request braking, but the learned load correction must survive.
        assert(std::fabs(crossing.targetAngle - atTarget.targetAngle) < 1.0f);
        const Output retainedLoad = lowThrottle.update(0, 0, target, target, 0, 12);
        assert(std::fabs(retainedLoad.targetAngle - atTarget.targetAngle) < 0.01f);
    }

    Controller overspeedForward = forward;
    Controller overspeedReverse = reverse;
    assert(overspeedForward.update(0, 0, -fullSpeed * 1.05f, -fullSpeed, 0.001f, 12).targetAngle
           < loaded.targetAngle);
    assert(overspeedReverse.update(0, 0, fullSpeed * 1.05f, fullSpeed, 0.001f, 12).targetAngle
           > reverseLoaded.targetAngle);
    Output forwardBrake = loaded;
    Output reverseBrake = reverseLoaded;
    for (int i = 0; i < 400; ++i) {
        forwardBrake = overspeedForward.update(0, 0, -fullSpeed * 1.5f, -fullSpeed, 0.01f, 12);
        reverseBrake = overspeedReverse.update(0, 0, fullSpeed * 1.5f, fullSpeed, 0.01f, 12);
    }
    assert(forwardBrake.targetAngle < 0);
    assert(reverseBrake.targetAngle > 0);

    Controller pulse;
    for (int i = 0; i < 50; ++i) {
        pulse.update(0, 0, -fullSpeed / 2, -fullSpeed, 0.01f, 12);
    }
    const Output firstBrake = pulse.update(0, 0, -fullSpeed / 2, 0, 0.01f, 12);
    assert(firstBrake.targetAngle < -10.0f);
    Output continuedBrake = firstBrake;
    for (int i = 0; i < 20; ++i) {
        continuedBrake = pulse.update(0, 0, -fullSpeed / 2, 0, 0.01f, 12);
    }
    // Ongoing motion must strengthen braking even if the body has not reached the lean.
    assert(continuedBrake.targetAngle < firstBrake.targetAngle);
    assert(continuedBrake.voltage < firstBrake.voltage);

    Controller pushed;
    const float pushSpeed = 1.0f / balance_control::kWheelRadiusMeters;
    const Output pushBrake = pushed.update(0, 0, pushSpeed, 0, 0, 12);
    assert(pushBrake.targetAngle > 0);
    Controller oppositePush;
    checkNear(oppositePush.update(0, 0, -pushSpeed, 0, 0, 12).targetAngle, -pushBrake.targetAngle);

    Controller changingTarget;
    for (int i = 0; i < 50; ++i) {
        changingTarget.update(0, 0, -fullSpeed / 2, -fullSpeed, 0.01f, 12);
    }
    // A new target changes the demand, but must not silently erase the load estimate.
    Controller released = changingTarget;
    Controller freshRelease;
    const Output release = released.update(0, 0, -fullSpeed / 2, 0, 0, 12);
    const Output coldRelease = freshRelease.update(0, 0, -fullSpeed / 2, 0, 0, 12);
    assert(release.targetAngle < 0);
    assert(release.targetAngle > coldRelease.targetAngle);
    Controller freshReverse;
    const Output reversal = changingTarget.update(0, 0, -fullSpeed / 2, fullSpeed, 0, 12);
    const Output coldReverse = freshReverse.update(0, 0, -fullSpeed / 2, fullSpeed, 0, 12);
    assert(reversal.targetAngle < release.targetAngle);
    assert(reversal.targetAngle > coldReverse.targetAngle);

    Controller saturated;
    for (int i = 0; i < 1000; ++i) {
        const Output output = saturated.update(0, 0, 0, fullSpeed * 100, 0.01f, 11.2f);
        checkNear(output.voltage, -11.2f);
        assert(std::fabs(output.voltage - 0.8f) <= 12);
        assert(std::fabs(output.voltage + 0.8f) <= 12);
        assert(output.targetAngle < -60);  // Voltage saturation is not a tilt cap.
    }
    checkNear(saturated.update(0, 0, fullSpeed * 100, fullSpeed * 100, 0, 12).targetAngle, 0);

    Controller unwind;
    unwind.update(-start.targetAngle - 5, 0, 0, fullSpeed, 0.1f, 12);
    const Output biased = unwind.update(0, 0, fullSpeed, fullSpeed, 0, 12);
    const Output unwound = unwind.update(59, 0, fullSpeed * 1.5f, fullSpeed, 0.1f, 1);
    assert(std::fabs(unwound.voltage) <= 1);
    const Output remainingBias = unwind.update(0, 0, fullSpeed, fullSpeed, 0, 12);
    assert(std::fabs(remainingBias.targetAngle) < std::fabs(biased.targetAngle));
    unwind.reset();
    checkNear(unwind.update(0, 0, fullSpeed, fullSpeed, 0, 12).targetAngle, 0);

    Controller balance;
    checkNear(balance.update(5, 0, 0, 0, 0, 12).voltage, -5 * balance_control::kAngleP);
    checkNear(balance.update(0, 10, 0, 0, 0, 12).voltage, -10 * balance_control::kAngleD);
    checkNear(balance.update(0, 0, 0.5f, 0, 0.01f, 12).targetAngle, 0);

    Controller angleTracking;
    for (int i = 0; i < 200; ++i) {
        angleTracking.update(2, 0, 0, 0, 0.01f, 12);
    }
    // Recovering upright must not leave stored angle-error torque driving a rebound.
    checkNear(angleTracking.update(0, 0, 0, 0, 0, 12).voltage, 0);

    std::puts("PASS: load continuity, continuous target changes, overspeed correction, neutral push response, anti-windup and voltage limits.");
}
