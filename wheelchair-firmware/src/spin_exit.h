#pragma once

// Spin exit into a forward ask (ride 7, 2026-12-09 19:47:41.33, "180 into a
// sprint is way too slow").
//
// setMotorPower shapes the forward (mean) channel with the RPM smoother and the
// turn (half difference) with the turn smoother. Leaving a spin in place straight
// into a sprint, the mean rose at the accel limit while the turn collapsed at its
// own rate, so the forward-moving wheel (forward + turn) sat flat at ~38 RPM for
// 300-350 ms with its target at 116, and the mean clamp (measured mean + 50, the
// measured mean near 0 in a spin) held it there longer.
//
// Fix: on the one tick where a real spin (one wheel commanded forward, the other
// commanded AND rolling backward, both past MinRpm) meets a both-wheels-forward
// ask, the forward channel is re-seated at the forward wheel's command and the
// turn channel at zero. The forward wheel then keeps its command and accelerates
// from it at the normal accel/jerk limits. The backward wheel's command goes
// forward at once: while it still rolls backward it is sent the guard's floor,
// and the stop guard (unchanged) holds and brakes it there, as it does today
// after ~150 ms. Until the wheels catch up each wheel is
// clamped to its OWN measured RPM +- the command limit (the pre-11/22 rule, the
// stricter one) instead of the measured mean, which in a spin sits near zero and
// would pin the forward wheel. That ends on the first tick neither wheel's clamp
// binds (then the mean clamp gives the same commands, no step), or as soon as the
// ask is not both-wheels-forward.
//
// Nothing else triggers it: straight launches and stops, carves (commands never
// opposite), pivots (targets opposite), back-ups and spin exits into reverse or
// a stop (targets not both forward), and slow turns whose inside command wobbles
// through zero (under MinRpm, or the wheel not rolling backward).
//
// Pure logic, no Arduino. Tests: tests/native/spin_exit_test.cpp.

#include <cmath>

#include "drive_constants.h"

namespace spinexit
{
// A spin needs both commands this far either side of zero and the backward
// wheel rolling backward this fast (the NO_PLUG_RPM of setMotorPower).
constexpr float MinRpm = 15.0f;

class SpinExit
{
public:
    // prevLeft/prevRight: last tick's smoothed commands (forward +- turn, before
    // the clamps). Measured and target RPM are this tick's (forward positive).
    // Returns the forward RPM to re-seat the smoothers at, or NAN for no change.
    float reseatAt(float prevLeft, float prevRight, float leftMeasured, float rightMeasured, float targetLeft,
                   float targetRight)
    {
        if (!(targetLeft > 0.0f && targetRight > 0.0f))
        {
            active_ = false;
            return NAN;
        }
        if (active_)
            return NAN;
        const bool leftOuter = prevLeft > prevRight;
        const float outer = leftOuter ? prevLeft : prevRight;
        const float inner = leftOuter ? prevRight : prevLeft;
        const float innerMeasured = leftOuter ? rightMeasured : leftMeasured;
        if (!(outer >= MinRpm && inner <= -MinRpm && innerMeasured <= -MinRpm))
            return NAN;
        active_ = true;
        return outer;
    }

    // While active: clamp each wheel to its own measured RPM +- limit and return
    // true. Returns false (the caller uses its mean clamp) when not active; the
    // mode ends on the first tick neither clamp binds.
    bool clampPerWheel(float &left, float &right, float leftMeasured, float rightMeasured, float limit)
    {
        if (!active_)
            return false;
        const auto clamp = [limit](float command, float measured) {
            // A wheel still rolling backward against the forward ask is sent the
            // guard's own floor: the stop guard holds it there and brakes it
            // exactly as it does when today's path gets there ~150 ms later.
            if (measured <= -MinRpm && command > -common::STOP_GUARD_FLOOR_RPM)
                return -common::STOP_GUARD_FLOOR_RPM;
            return std::fmin(std::fmax(command, measured - limit), measured + limit);
        };
        const float l = clamp(left, leftMeasured);
        const float r = clamp(right, rightMeasured);
        if (l == left && r == right)
            active_ = false;
        left = l;
        right = r;
        return true;
    }

    bool active() const { return active_; }

private:
    bool active_ = false;
};
} // namespace spinexit
