// Host test for yaw_turn.h (the yaw turn layer, Option C).
#include <cmath>
#include <cstdio>

#include "lean_wheel_targets.h"
#include "yaw_turn.h"

static int failures = 0, total = 0;
static void check(bool ok, const char *what)
{
    ++total;
    if (!ok)
    {
        ++failures;
        std::printf("FAIL: %s\n", what);
    }
}
static bool near(float a, float b, float tol = 1e-3f) { return std::fabs(a - b) <= tol; }

static const float M = common::WHEEL_CIRCUMFERENCE_M / 60.0f; // metres per wheel RPM
static const float Dt = 0.005f;

int main()
{
    using namespace yawturn;
    const Params p;
    const float upRpmS = p.accelUpDps2 * DegToRad * TrackM * 0.5f / M;
    const float downRpmS = p.accelDownDps2 * DegToRad * TrackM * 0.5f / M;

    // Units: 900 deg/s^2 of wheel yaw is about 233 RPM/s of half difference.
    check(upRpmS > 225.0f && upRpmS < 240.0f, "900 deg/s^2 -> ~233 half-RPM/s");
    check(near(halfFromYaw(yawFromHalf(37.0f, M), M), 37.0f), "yaw <-> half round trip");
    check(yawFromHalf(10.0f, M) < 0.0f, "positive half (left faster) = turning right = negative yaw");

    // 1. Standing still, a full spin ask: the reference never rises faster than
    // the up limit and gets there.
    {
        Layer l;
        float prev = 0.0f, maxRate = 0.0f;
        uint32_t t = 1000;
        for (int i = 0; i < 200; ++i, t += 5)
        {
            const float r = l.reference(62.0f, 0.0f, Dt, t, p, M);
            maxRate = std::fmax(maxRate, (r - prev) / Dt);
            prev = r;
        }
        check(maxRate <= upRpmS + 1e-2f, "spin-up within the yaw acceleration limit");
        check(near(prev, 62.0f, 0.05f), "spin-up reaches the ask");
        // Let go: comes down at the (faster) down limit.
        float minRate = 0.0f;
        for (int i = 0; i < 200; ++i, t += 5)
        {
            const float r = l.reference(0.0f, 0.0f, Dt, t, p, M);
            minRate = std::fmin(minRate, (r - prev) / Dt);
            prev = r;
        }
        check(minRate >= -downRpmS - 1e-2f && minRate < -upRpmS, "stop at the down limit, faster than spin-up");
        check(near(prev, 0.0f, 0.05f), "stops");
    }

    // 2. A reversal: down limit to zero, then up limit the other way.
    {
        Layer l;
        uint32_t t = 0;
        for (int i = 0; i < 300; ++i, t += 5)
            l.reference(62.0f, 0.0f, Dt, t, p, M);
        float prev = l.reference();
        bool sawDown = false, sawUpAfterZero = false;
        for (int i = 0; i < 300; ++i, t += 5)
        {
            const float r = l.reference(-62.0f, 0.0f, Dt, t, p, M);
            const float rate = (r - prev) / Dt;
            if (prev > 1.0f && near(rate, -downRpmS, 0.5f))
                sawDown = true;
            if (prev < -1.0f && prev > -40.0f && near(rate, -upRpmS, 0.5f))
                sawUpAfterZero = true;
            prev = r;
        }
        check(sawDown && sawUpAfterZero, "reversal: down limit to zero, up limit beyond");
        check(near(prev, -62.0f, 0.05f), "reversal reaches the other way");
    }

    // 3. At speed the reference IS today's turn smoother (tau 0.04 s, 120 RPM/s).
    {
        Layer l;
        leantargets::TurnSmoother old;
        bool same = true;
        uint32_t t = 0;
        for (int i = 0; i < 400; ++i, t += 5)
        {
            const float ask = (i / 60) % 2 ? -25.0f : 28.0f; // S-turns
            const float a = l.reference(ask, 90.0f, Dt, t, p, M);
            const float b = old.update(ask, Dt, t);
            same = same && a == b;
        }
        check(same, "above 60 RPM the reference equals leantargets::TurnSmoother bit for bit");
    }

    // 4. A gap in the calls starts again from zero.
    {
        Layer l;
        l.reference(50.0f, 0.0f, Dt, 0, p, M);
        for (uint32_t t = 5; t < 500; t += 5)
            l.reference(50.0f, 0.0f, Dt, t, p, M);
        const float r = l.reference(50.0f, 0.0f, Dt, 700, p, M);
        check(r < 2.0f, "gap > 100 ms restarts the reference");
    }

    // 5. At speed the wheels are forward +- reference exactly: no lead, no
    // feedback, no middle term, whatever the gyro says.
    {
        Layer l;
        uint32_t t = 0;
        for (int i = 0; i < 50; ++i, t += 5)
            l.reference(20.0f, 80.0f, Dt, t, p, M);
        const Output o = l.wheels(80.0f, 70.0f, 95.0f, 0.3f, 0.3f, Dt, t, p, M);
        check(near(o.left, 80.0f + l.reference()) && near(o.right, 80.0f - l.reference()),
              "at speed: forward +- reference, nothing added");
        check(o.feedback == 0.0f && o.middle == 0.0f, "at speed: no feedback, no middle term");
    }

    // 6. Standing still and spinning up: the lead puts the setpoint ahead.
    {
        Layer l;
        uint32_t t = 0;
        for (int i = 0; i < 20; ++i, t += 5)
            l.reference(62.0f, 0.0f, Dt, t, p, M);
        // Gyro says exactly the reference (no error): only the lead is added.
        const float yaw = yawFromHalf(l.reference(), M) / GyroToWheelYaw;
        const Output o = l.wheels(0.0f, l.reference(), -l.reference(), yaw, yaw, Dt, t, p, M);
        check(o.source == YawSource::Gyro, "fresh agreeing gyros are used");
        check(near(o.half, l.reference() + p.leadS * l.referenceRate(), 0.05f), "lead = leadS x reference rate");
        check(near(o.feedback, 0.0f, 0.05f), "no error, no feedback");
    }

    // 7. A wheel slow to reverse: the gyro says half the turn asked. The
    // feedback adds to the difference, never more than fbMaxRpm.
    {
        Layer l;
        uint32_t t = 0;
        for (int i = 0; i < 200; ++i, t += 5)
            l.reference(60.0f, 0.0f, Dt, t, p, M);
        Output o{};
        float maxFb = 0.0f;
        for (int i = 0; i < 400; ++i, t += 5)
        {
            l.reference(60.0f, 0.0f, Dt, t, p, M);
            const float yaw = yawFromHalf(30.0f, M) / GyroToWheelYaw;
            o = l.wheels(0.0f, 45.0f, -15.0f, yaw, yaw, Dt, t, p, M);
            maxFb = std::fmax(maxFb, o.feedback);
        }
        check(o.feedback > 10.0f, "turn behind the reference: feedback pushes");
        check(maxFb <= p.fbMaxRpm + 1e-3f, "feedback bounded");
        check(near(o.halfMeasured, 30.0f, 0.05f), "measured half from the gyro, scaled to wheel yaw");
    }

    // 8. Gyro selection: disagreeing gyros -> wheels; one stale -> the other.
    {
        Layer l;
        uint32_t t = 0;
        l.reference(10.0f, 0.0f, Dt, t, p, M);
        Output o = l.wheels(0.0f, 10.0f, -10.0f, 1.0f, -1.0f, Dt, t, p, M);
        check(o.source == YawSource::Wheels && near(o.halfMeasured, 10.0f), "gyros disagree: wheels");
        o = l.wheels(0.0f, 10.0f, -10.0f, NAN, -0.5f, Dt, t, p, M);
        check(o.source == YawSource::Gyro && near(o.halfMeasured, halfFromYaw(-0.5f * GyroToWheelYaw, M)),
              "one gyro stale: the other");
        o = l.wheels(0.0f, 10.0f, -10.0f, NAN, NAN, Dt, t, p, M);
        check(o.source == YawSource::Wheels, "no gyro: wheels");
    }

    // 9. Sign check: the wheels say a fast LEFT turn, both gyros a fast RIGHT
    // one, for longer than GyroSignCheckMs -> gyro distrusted until power-off.
    {
        Layer l;
        uint32_t t = 0;
        Output o{};
        for (int i = 0; i < 80; ++i, t += 5)
        {
            l.reference(-40.0f, 0.0f, Dt, t, p, M);
            o = l.wheels(0.0f, -40.0f, 40.0f, -2.5f, -2.5f, Dt, t, p, M);
        }
        check(l.gyroDistrusted() && o.source == YawSource::GyroDistrusted, "wrong-sign gyro distrusted");
        l.reset();
        o = l.wheels(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, Dt, t, p, M);
        check(o.source == YawSource::GyroDistrusted, "distrust survives reset()");
        // A short disagreement (under 250 ms) does not trip it.
        Layer k;
        t = 0;
        for (int i = 0; i < 30; ++i, t += 5)
            o = k.wheels(0.0f, -40.0f, 40.0f, -2.5f, -2.5f, Dt, t, p, M);
        check(!k.gyroDistrusted(), "150 ms of disagreement is not enough");
    }

    // 10. Middle feedback in a pivot: the middle runs 10 RPM ahead of the asked
    // forward speed -> both wheels lose middleGain x 10. Outside a pivot, none.
    {
        Layer l;
        uint32_t t = 0;
        for (int i = 0; i < 200; ++i, t += 5)
            l.reference(50.0f, 0.0f, Dt, t, p, M);
        const float yaw = yawFromHalf(50.0f, M) / GyroToWheelYaw;
        Output o = l.wheels(0.0f, 60.0f, -40.0f, yaw, yaw, Dt, t, p, M);
        check(near(o.middle, -p.middleGain * 10.0f, 0.01f), "pivot: middle pulled back");
        check(near(0.5f * (o.left + o.right), o.middle, 0.01f), "middle term on both wheels");
        Layer c;
        for (int i = 0; i < 200; ++i, t += 5)
            c.reference(10.0f, 5.0f, Dt, t, p, M);
        o = c.wheels(40.0f, 52.0f, 32.0f, NAN, NAN, Dt, t, p, M);
        check(o.middle == 0.0f, "a carve (both wheels forward) has no middle term");
    }

    // 11. Standing still with nothing asked, a gyro offset under the dead zone
    // moves nothing.
    {
        Layer l;
        uint32_t t = 0;
        Output o{};
        for (int i = 0; i < 400; ++i, t += 5)
        {
            l.reference(0.0f, 0.0f, Dt, t, p, M);
            o = l.wheels(0.0f, 0.0f, 0.0f, 0.03f, 0.03f, Dt, t, p, M);
        }
        check(o.left == 0.0f && o.right == 0.0f, "still chair, small gyro offset: nothing");
    }

    // 12. Rolling flick: forward target from the sideways-acceleration limit.
    {
        // Not far over (pivot 0): shape()'s forward, untouched.
        check(flickForward(24.0f, 0.0f, 30.0f, 62.0f, 0.0f, M, p) == 24.0f, "no pivot weight: unchanged");
        // Rolling at 30 RPM (0.95 m/s), full flick: keep 0.8 x 30 = 24, capped at
        // 2.0 m/s^2 / yaw rate.
        const float yaw = std::fabs(yawFromHalf(62.0f, M));
        const float cap = p.flickLateralAccel / yaw / M;
        check(near(flickForward(-12.0f, 0.0f, 30.0f, 62.0f, 1.0f, M, p), cap, 0.01f), "rolling flick: capped by sideways accel");
        check(cap > 13.0f && cap < 17.0f, "cap ~15 RPM (0.48 m/s) at 240 deg/s, the hands' 0.3-0.65 m/s");
        // Not turning yet: keep what the carry rule keeps.
        check(near(flickForward(-12.0f, 0.0f, 30.0f, 0.0f, 1.0f, M, p), 24.0f, 0.01f), "no yaw yet: carry 0.8");
        // Leaning back: obeyed as today.
        check(flickForward(-12.0f, -20.0f, 30.0f, 62.0f, 1.0f, M, p) == -12.0f, "real back lean: shape() forward");
        // Standing still: shape()'s forward (the pivot drift backs off).
        check(flickForward(-12.0f, 0.0f, 4.0f, 62.0f, 1.0f, M, p) == -12.0f, "standing flick: pivot drift kept");
        // Rolling backward: mirrored.
        check(near(flickForward(12.0f, 0.0f, -30.0f, 62.0f, 1.0f, M, p), -cap, 0.01f), "rolling backward: mirrored");
    }

    std::printf("yaw_turn: %d/%d passed\n", total - failures, total);
    return failures ? 1 : 0;
}
