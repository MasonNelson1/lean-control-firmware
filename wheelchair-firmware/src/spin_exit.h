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
// forward at once: while it still rolls backward it is asked for a small forward
// speed, so the stop guard (unchanged) holds it at its floor and brakes it with
// the Reverse brake current. A yaw tether (tether()) keeps the forward wheel from
// outrunning it. Until the wheels catch up each wheel is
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
        leftOuter_ = leftOuter;
        tether_ = outer - innerMeasured;
        return outer;
    }

    // Yaw tether (ride 8, 2026-12-09 20:01-20:14: "spins right, goes straight,
    // the chair goes way too far right"). With the forward wheel free to
    // accelerate at once, the backward wheel sat at -16..-23 RPM for 400 ms under
    // the guard's floor (the chair's rotation dragging it back) and the chair kept
    // turning 60-130 degrees past the exit (ride 7: 10-40). So while active the
    // forward channel may not be more than tether RPM above the backward wheel's
    // MEASURED speed; the tether starts at the difference at the exit and shrinks
    // at decayRpmS to floorRpm. The forward wheel then brakes with the backward
    // one until the rotation is gone, and both go together. The tether lets go
    // once it is at its floor and the backward wheel rolls forward.
    // forward: this tick's forward channel. Returns the value to re-seat the
    // forward smoothers at (never below 0), or NAN to leave them.
    float tether(float forward, float leftMeasured, float rightMeasured, float dt, float decayRpmS, float floorRpm)
    {
        if (!active_ || !(tether_ > 0.0f) || !(decayRpmS > 0.0f) || !(dt > 0.0f))
            return NAN;
        tether_ = std::fmax(tether_ - decayRpmS * dt, floorRpm);
        const float innerMeasured = leftOuter_ ? rightMeasured : leftMeasured;
        if (tether_ <= floorRpm && innerMeasured >= 0.0f)
        {
            tether_ = 0.0f; // let go for the rest of this exit
            return NAN;
        }
        const float cap = std::fmax(innerMeasured + tether_, 0.0f);
        return forward > cap ? cap : NAN;
    }

    // While active: clamp each wheel to its own measured RPM +- limit and return
    // true. Returns false (the caller uses its mean clamp) when not active; the
    // mode ends on the first tick neither clamp binds.
    bool clampPerWheel(float &left, float &right, float leftMeasured, float rightMeasured, float limit)
    {
        if (!active_)
            return false;
        const auto clamp = [limit](float command, float measured) {
            // A wheel still rolling backward against the forward ask is asked for
            // a small FORWARD speed: the stop guard (unchanged) replaces it with
            // its backward floor and, the ask being the other way, brakes the
            // wheel with the Reverse brake current (setting 133, the inside wheel
            // of a 180). Ride 8 sent the floor itself: only the hold brake
            // (0.75 A/RPM x ~12 RPM) acted and the chair's rotation dragged the
            // wheel at -16..-23 RPM for 400 ms.
            if (measured <= -MinRpm && command > -common::STOP_GUARD_FLOOR_RPM)
                return common::STOP_GUARD_FLOOR_RPM;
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
    bool leftOuter_ = true;
    float tether_ = 0.0f; // RPM the forward channel may lead the backward wheel by
};
} // namespace spinexit
