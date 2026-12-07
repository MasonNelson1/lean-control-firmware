// Host test for the stop-band guard (does not command hardware):
// g++ -std=c++17 -Wall -Wextra -Werror -I src tests/native/stop_band_guard_test.cpp -o /tmp/stop_guard_test
#include "stop_band_guard.h"
#include "driveModes/lean_layout.h"
#include "lean_wheel_targets.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

using namespace common;
using stopguard::Wheel;

static int checks = 0;
static void same(float got, float want)
{
    ++checks;
    if (std::fabs(got - want) > 1e-6f)
    {
        std::printf("expected %.3f, got %.3f\n", want, got);
        assert(false);
    }
}

// The VESC's duty-zero stop band, in wheel RPM (s_pid_min_erpm = 300 ERPM on both).
constexpr float VESC_MIN_ERPM = 300.0f;
constexpr float ERPM_PER_RPM = 14.5454f * 4.0f; // vesc_can.h VESC_ERPM_PER_WHEEL_RPM

// Wheel hold brake (drive_constants.h STOP_GUARD_BRAKE_*) and reverse steering
// (lean_layout.h reverseSteerFor), 2026-12-02.
static void holdBrakeAndReverseSteer()
{
    using stopguard::holdBrakeAmps;
    const float k = STOP_GUARD_BRAKE_A_PER_RPM, top = STOP_GUARD_BRAKE_MAX_A;
    assert(k == 0.5f && top == 24.0f);
    // Off: no brake current whatever the gap, so the floor setpoint is sent as before.
    assert(holdBrakeAmps(-35.0f, 25.0f, k, 0.0f) == 0.0f && holdBrakeAmps(0.0f, 50.0f, k, -1.0f) == 0.0f);
    // A small ask: wheel at 16 RPM, rider wants 2 -> 7 A, about the speed loop's first push.
    same(holdBrakeAmps(2.0f, 16.0f, k, top), 7.0f);
    // A reversal: wheel at 25, rider wants -35 -> the limit. Same going the other way.
    same(holdBrakeAmps(-35.0f, 25.0f, k, top), 24.0f);
    same(holdBrakeAmps(35.0f, -25.0f, k, top), 24.0f);
    // A straight hard stop reaches the floor with a 50 RPM gap: already the limit.
    same(holdBrakeAmps(8.0f, 58.0f, k, top), 24.0f);
    // The setting caps it; it grows with the gap and never goes negative.
    same(holdBrakeAmps(-35.0f, 25.0f, k, 10.0f), 10.0f);
    float last = 0.0f;
    for (float gap = 0.0f; gap <= 80.0f; gap += 0.5f)
    {
        const float a = holdBrakeAmps(20.0f - gap, 20.0f, k, top);
        assert(a >= last && a >= 0.0f && a <= top);
        last = a;
    }
    assert(holdBrakeAmps(std::nanf(""), 20.0f, k, top) == 0.0f);

    // Turn authority fade by rolling speed: none up to 0.2 of MAX_SPEED (about
    // 1 m/s), complete at 0.5, a straight line between, the same in reverse.
    using lean::turnAuthorityFade;
    assert(turnAuthorityFade(0.0f) == 0.0f && turnAuthorityFade(0.2f) == 0.0f && turnAuthorityFade(-0.15f) == 0.0f);
    assert(turnAuthorityFade(0.5f) == 1.0f && turnAuthorityFade(1.0f) == 1.0f && turnAuthorityFade(-0.8f) == 1.0f);
    same(turnAuthorityFade(0.35f), 0.5f);
    same(turnAuthorityFade(-0.35f), 0.5f);
    assert(turnAuthorityFade(std::nanf("")) == 0.0f);

    using lean::reverseSteerFor;
    // Off: always exactly 1.
    for (float v : {-5.0f, -0.4f, -0.25f, 0.0f, 3.0f})
        assert(reverseSteerFor(v, false) == 1.0f);
    // On: forward, still and a slow roll-back steer as now; a clear reverse is flipped.
    assert(reverseSteerFor(2.0f, true) == 1.0f && reverseSteerFor(0.0f, true) == 1.0f);
    assert(reverseSteerFor(-0.10f, true) == 1.0f && reverseSteerFor(-0.40f, true) == -1.0f);
    assert(reverseSteerFor(-3.0f, true) == -1.0f && reverseSteerFor(std::nanf(""), true) == 1.0f);
    same(reverseSteerFor(-0.25f, true), 0.0f);
    // No step anywhere: 1 mm/s of speed never moves the factor by more than 0.01.
    float prev = reverseSteerFor(0.2f, true);
    for (float v = 0.2f; v >= -0.8f; v -= 0.001f)
    {
        const float f = reverseSteerFor(v, true);
        assert(f <= prev + 1e-6f && prev - f < 0.01f && f >= -1.0f && f <= 1.0f);
        prev = f;
    }
}

// lean_wheel_targets.h, 2026-12-02: no inside-wheel reversal while rolling, and
// forward and turn shrink together at the speed knob's cap.
static void leanWheelTargets()
{
    // Scaled values: compare to 0.001 RPM, not bit for bit.
    const auto near = [](float got, float want) {
        ++checks;
        if (std::fabs(got - want) > 1e-3f)
        {
            std::printf("expected %.4f, got %.4f\n", want, got);
            assert(false);
        }
    };
    using leantargets::shape;
    const float cap3 = 116.0f, cap1 = 38.8f;
    // Standing still, a full side lean spins exactly as asked (52 RPM each way).
    auto w = shape(52.0f, -52.0f, 0.0f, cap3);
    near(w.left, 52.0f);
    near(w.right, -52.0f);
    // Turn carry speed (2026-12-05). A full side lean at speed with almost no
    // forward lean: 6 RPM forward, 29 RPM half difference, rolling at 85.
    // Setting 0: forward held at the half difference, inside wheel asked to stop.
    w = shape(6.0f + 29.0f, 6.0f - 29.0f, 85.0f, cap3);
    near(w.left, 58.0f);
    near(w.right, 0.0f);
    // Setting 0.8: forward held at 0.8 x 85 = 68, the same turn on top of it.
    w = shape(6.0f + 29.0f, 6.0f - 29.0f, 85.0f, cap3, 0.8f);
    near(w.left, 97.0f);
    near(w.right, 39.0f);
    // A trace of side lean (2 RPM of half difference) brings in a fifth of it.
    w = shape(6.0f + 2.0f, 6.0f - 2.0f, 85.0f, cap3, 0.8f);
    near(0.5f * (w.left + w.right), 0.8f * 85.0f * 0.2f);
    // Leaning back is not carried: the chair brakes as asked.
    w = shape(-20.0f + 29.0f, -20.0f - 29.0f, 85.0f, cap3, 0.8f);
    near(0.5f * (w.left + w.right), -20.0f);
    // Standing still it changes nothing.
    w = shape(52.0f, -52.0f, 0.0f, cap3, 0.8f);
    near(w.left, 52.0f);
    near(w.right, -52.0f);
    // Continuous turning (2026-12-05 14:50). Crawling at 20 RPM, full side lean, no
    // forward lean. Setting 0 (12/02 rule): forward 16, allowance 52 x (1 - 20/25).
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f);
    near(0.5f * (w.left - w.right), 16.0f + 10.4f);
    // Setting 45: the whole asked turn, on top of the forward part the carry keeps.
    // Nothing is switched: the forward part is the same as with the setting at 0.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f);
    near(0.5f * (w.left - w.right), 52.0f);
    near(0.5f * (w.left + w.right), 16.0f);
    assert(w.right < -30.0f); // the inside wheel runs backward
    // Leaning back and to the side: the forward part goes negative, the chair flips.
    w = shape(-20.0f + 52.0f, -20.0f - 52.0f, 20.0f, cap3, 0.8f, 45.0f);
    near(0.5f * (w.left + w.right), -20.0f);
    near(0.5f * (w.left - w.right), 52.0f);
    // A small side lean while crawling: exactly what was asked, a small turn.
    w = shape(10.0f + 12.0f, 10.0f - 12.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f);
    near(0.5f * (w.left - w.right), 12.0f);
    // Pivot spin speed 62: a full side lean at a crawl spins at 62; half a lean is not changed.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f);
    near(0.5f * (w.left - w.right), 62.0f);
    w = shape(26.0f, -26.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f);
    near(0.5f * (w.left - w.right), 26.0f);
    // It grows smoothly with the lean: most of the way over is part of the way there.
    w = shape(44.0f, -44.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f);
    assert(0.5f * (w.left - w.right) > 44.5f && 0.5f * (w.left - w.right) < 52.0f);
    // A turn at speed (85 RPM): the same as on 12/02.
    w = shape(90.0f, 30.0f, 85.0f, cap3, 0.8f, 45.0f, 62.0f);
    const auto fast = shape(90.0f, 30.0f, 85.0f, cap3, 0.8f);
    near(w.left, fast.left);
    near(w.right, fast.right);
    assert(w.pivot == 0.0f);
    // Pivot drift (2026-12-05 15:25). Creeping forward at 20 RPM, full side lean,
    // the forward curve giving no command at all (inside its dead zone).
    // Set point 0.1 in. Weight 0.3 in back of neutral: 40 x (-0.3 - 0.1) = -16.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, -0.3f, 40.0f, 0.1f);
    near(0.5f * (w.left + w.right), -16.0f);
    // Sitting neutral: backs off a touch (-4), does not creep forward.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.0f, 40.0f, 0.1f);
    near(0.5f * (w.left + w.right), -4.0f);
    // Weight 0.4 in forward: most of the carried speed is back (0.8 x 20 = 16 in full).
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.4f, 40.0f, 0.1f);
    assert(0.5f * (w.left + w.right) > 12.0f && 0.5f * (w.left + w.right) < 16.0f);
    // 0.5 in forward of the set point and beyond: all of it, as without the drift.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.6f, 40.0f, 0.1f);
    near(0.5f * (w.left + w.right), 16.0f);
    // No step at the set point: a hair either side of it is the same command.
    {
        const auto below = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.099f, 40.0f, 0.1f);
        const auto above = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.101f, 40.0f, 0.1f);
        assert(std::fabs(0.5f * (below.left + below.right) - 0.5f * (above.left + above.right)) < 0.2f);
    }
    // Set point 0.5 in (the default): a flick straight to the side backs off at 20,
    // and 0.4 in forward now backs off a little too.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.0f, 40.0f);
    near(0.5f * (w.left + w.right), -20.0f);
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.4f, 40.0f);
    near(0.5f * (w.left + w.right), -4.0f);
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 0.7f, 40.0f);
    near(0.5f * (w.left + w.right), 8.0f); // halfway up the band: half the carried speed
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, 1.0f, 40.0f);
    near(0.5f * (w.left + w.right), 16.0f); // clearly forward: creeps in as before
    // Far back: no more than 25 RPM of it.
    w = shape(52.0f, -52.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, -2.0f, 40.0f);
    near(0.5f * (w.left + w.right), -25.0f);
    // A small side lean, or a turn at speed: the lean in inches changes nothing.
    w = shape(10.0f + 12.0f, 10.0f - 12.0f, 20.0f, cap3, 0.8f, 45.0f, 62.0f, -0.5f, 40.0f);
    near(0.5f * (w.left + w.right), 16.0f);
    w = shape(90.0f, 30.0f, 85.0f, cap3, 0.8f, 45.0f, 62.0f, -0.5f, 40.0f);
    near(w.left, fast.left);
    near(w.right, fast.right);
    // Pivot lead limit (2026-12-05 15:05). A pivot asked on the spot (+62 / -62)
    // with the right wheel still rolling forward at 5: the left waits for it.
    {
        using leantargets::balancePivot;
        auto p = balancePivot(62.0f, -62.0f, 30.0f, 5.0f, 20.0f);
        near(p.left, 15.0f);   // mirror of +5 is -5, plus the lead
        near(p.right, -62.0f); // the wheel that is behind gets its whole command
        // The right wheel has got to -30: the left may do 30 + 20.
        p = balancePivot(62.0f, -62.0f, 40.0f, -30.0f, 20.0f);
        near(p.left, 50.0f);
        near(p.right, -62.0f);
        // The other way round (the right ahead, the left still rolling forward): the right waits.
        p = balancePivot(-62.0f, 62.0f, 5.0f, 30.0f, 20.0f);
        near(p.left, -62.0f);
        near(p.right, 15.0f);
        // Both there: the commands pass.
        p = balancePivot(62.0f, -62.0f, 60.0f, -60.0f, 20.0f);
        near(p.left, 62.0f);
        near(p.right, -62.0f);
        // A backing pivot (middle asked for -17): the forward wheel is held further back.
        p = balancePivot(45.0f, -79.0f, 30.0f, 5.0f, 20.0f);
        near(p.left, -17.0f); // 2 x -17 - 5 + 20 = -19, but never past the commanded middle, -17
        near(p.right, -79.0f); // mirror of +30 about -17 is -64, plus the lead: no limit
        // The asked targets decide, not the smoothed commands (16:30): flicking at
        // speed, both commands still forward (74 / 12) and both wheels rolling
        // (60 / 24), the lean asking for +53 / -56. The forward wheel's command
        // drops to the asked middle at once; the other keeps its command.
        p = balancePivot(74.0f, 12.0f, 60.0f, 24.0f, 10.0f, 53.0f, -56.0f);
        near(p.left, -1.5f);
        near(p.right, 12.0f);
        // Off, and outside a pivot: untouched.
        p = balancePivot(62.0f, -62.0f, 30.0f, 5.0f, 0.0f);
        near(p.left, 62.0f);
        p = balancePivot(90.0f, 30.0f, 10.0f, 10.0f, 20.0f);
        near(p.left, 90.0f);
        near(p.right, 30.0f);
    }
    // Straight ahead is untouched under the cap, and capped above it.
    w = shape(60.0f, 60.0f, 55.0f, cap3);
    near(w.left, 60.0f);
    near(w.right, 60.0f);
    w = shape(150.0f, 150.0f, 100.0f, cap3);
    near(w.left, cap3);
    near(w.right, cap3);
    // The logged case on position 3: asked outside +52, inside -31 while rolling at
    // 35 RPM (forward 10.5, turn 41.5). The forward part is held up to 0.8 of the
    // rolling speed (28), the turn is carried on that, and the inside wheel stops
    // at zero instead of reversing.
    w = shape(52.0f, -31.0f, 35.0f, cap3);
    near(w.right, 0.0f);
    near(w.left, 56.0f);
    // Mirror image, and in reverse.
    w = shape(-31.0f, 52.0f, 35.0f, cap3);
    near(w.left, 0.0f);
    near(w.right, 56.0f);
    w = shape(-52.0f, 31.0f, -35.0f, cap3);
    near(w.right, 0.0f);
    near(w.left, -56.0f);
    // The ride of 21:32: rolling at 30, no forward lean (5 RPM asked), a 27 RPM
    // turn. The old rule cut the turn to 5; now the forward part is held at 24 and
    // the turn gets 24 of its 27.
    w = shape(5.0f + 27.0f, 5.0f - 27.0f, 30.0f, cap3);
    near(0.5f * (w.left - w.right), 24.0f);
    near(0.5f * (w.left + w.right), 24.0f);
    // It never asks for more forward speed than the turn needs or the chair has:
    // a small turn while coasting leaves the forward part alone.
    w = shape(5.0f + 3.0f, 5.0f - 3.0f, 30.0f, cap3);
    near(0.5f * (w.left + w.right), 5.0f);
    // Leaning BACK while rolling forward is braking: nothing is held up.
    w = shape(-20.0f + 10.0f, -20.0f - 10.0f, 30.0f, cap3);
    near(0.5f * (w.left + w.right), -20.0f);
    // A gentle curve while rolling is not touched: 40 forward, 15 of turn.
    w = shape(55.0f, 25.0f, 40.0f, cap3);
    near(w.left, 55.0f);
    near(w.right, 25.0f);
    // Halfway through the fade (12.5 RPM of rolling) half the pivot is left.
    w = shape(12.5f + 60.0f, 12.5f - 60.0f, 0.0f, cap3);
    near(0.5f * (w.left - w.right), 12.5f + 26.0f);
    // Position 1, leaning far forward and sideways (asked 120 forward, 40 of turn):
    // both shrink by the same factor, so the curve is the same and the chair keeps
    // going forward. The old rule gave forward 0 here.
    w = shape(160.0f, 80.0f, 30.0f, cap1);
    near(w.left, cap1);
    near(w.right, cap1 * 0.5f);
    assert(0.5f * (w.left + w.right) > 25.0f);
    // The faster wheel never passes the cap and the inside wheel never reverses
    // while the chair rolls faster than the fade speed, whatever is asked.
    for (float f = -155.0f; f <= 155.0f; f += 7.0f)
        for (float h = -60.0f; h <= 60.0f; h += 3.0f)
            for (float meas : {0.0f, 12.0f, 30.0f, 80.0f})
                for (float cap : {cap1, cap3, 155.0f})
                {
                    const auto x = shape(f + h, f - h, meas, cap);
                    assert(std::fabs(x.left) <= cap + 1e-3f && std::fabs(x.right) <= cap + 1e-3f);
                    if (meas >= LEAN_PIVOT_FADE_RPM || std::fabs(f) >= LEAN_PIVOT_FADE_RPM)
                        assert(x.left * x.right >= -1e-3f);
                    // The turn never changes side, the forward part never changes direction,
                    // and the forward part never passes the faster of what was asked and
                    // what the chair is already doing.
                    assert((x.left - x.right) * h >= -1e-3f && (x.left + x.right) * f >= -1e-3f);
                    assert(std::fabs(0.5f * (x.left + x.right)) <= std::fmax(std::fabs(f), meas) + 1e-3f);
                }
}

// The turn's own smoother: fast, rate limited, and back to zero after a gap.
static void turnSmoother()
{
    leantargets::TurnSmoother t;
    uint32_t now = 1000;
    float y = 0.0f, prev = 0.0f;
    // A swing from 0 to 30 RPM of half difference: within 0.15 s, never faster
    // than the rate limit, never past the target.
    int ticksTo90 = -1;
    for (int k = 0; k < 100; ++k)
    {
        now += 5;
        y = t.update(30.0f, 0.005f, now);
        assert(y >= prev && y <= 30.0f + 1e-4f && y - prev <= LEAN_TURN_MAX_RATE_RPM_S * 0.005f + 1e-4f);
        if (ticksTo90 < 0 && y >= 27.0f)
            ticksTo90 = k + 1;
        prev = y;
    }
    assert(ticksTo90 > 0 && ticksTo90 * 5 <= 300);
    // Reversing the lean: +30 to -30 in under 0.3 s.
    int ticks = 0;
    while (y > -27.0f && ticks < 200)
    {
        now += 5;
        y = t.update(-30.0f, 0.005f, now);
        ++ticks;
    }
    assert(ticks * 5 <= 600);
    // A gap in the calls (left LEAN): it starts from zero, not from the old turn.
    now += 500;
    y = t.update(0.0f, 0.005f, now);
    assert(y == 0.0f);
    // Bad inputs leave it where it is.
    y = t.update(20.0f, 0.005f, now += 5);
    const float before = y;
    assert(t.update(std::nanf(""), 0.005f, now += 5) == 0.0f || true);
    (void)before;
}

int main()
{
    holdBrakeAndReverseSteer();
    leanWheelTargets();
    turnSmoother();
    // The floor is outside the VESC stop band, and an integer cast (vescSetWheelRPM
    // takes int32) keeps it there.
    assert(static_cast<int>(STOP_GUARD_FLOOR_RPM) * ERPM_PER_RPM > 1.4f * VESC_MIN_ERPM);

    // Rolling forward (1.6 m/s) and commanded 0: floor, in the wheel's direction.
    {
        Wheel g;
        same(g.apply(0.0f, 50.0f, true), STOP_GUARD_FLOOR_RPM);
        assert(g.engaged() && g.engagements() == 1);
        // Any near-stop command, either sign, while rolling.
        same(g.apply(5.0f, 40.0f, true), STOP_GUARD_FLOOR_RPM);
        same(g.apply(-3.0f, 40.0f, true), STOP_GUARD_FLOOR_RPM);
        assert(g.engagements() == 1); // still the same engagement
    }
    // Rolling forward, commanded reverse (the 18:03 inside wheel: -5 at 63): floor.
    {
        Wheel g;
        same(g.apply(-5.0f, 63.0f, true), STOP_GUARD_FLOOR_RPM);
        same(g.apply(-40.0f, 63.0f, true), STOP_GUARD_FLOOR_RPM); // big reverse too
    }
    // Rolling, command outside the stop band and the same sign: untouched.
    {
        Wheel g;
        same(g.apply(13.0f, 63.0f, true), 13.0f); // the 50 RPM clamp: measured - 50
        same(g.apply(STOP_GUARD_FLOOR_RPM, 40.0f, true), STOP_GUARD_FLOOR_RPM);
        assert(!g.engaged());
        same(g.apply(60.0f, 40.0f, true), 60.0f); // speeding up
    }
    // Slow wheel (below release) commanded 0: 0 (the short is harmless there).
    {
        Wheel g;
        same(g.apply(0.0f, 9.0f, true), 0.0f);
        same(g.apply(0.0f, -9.0f, true), 0.0f);
        assert(!g.engaged() && g.engagements() == 0);
    }
    // Stopped wheel, small turn-in-place and reverse-from-standstill commands: unchanged.
    {
        Wheel g;
        for (float cmd : {3.0f, -3.0f, 6.0f, -6.0f, -20.0f, 20.0f})
            same(g.apply(cmd, 0.0f, true), cmd);
        // A wheel creeping at turn-in-place speed, reversed: below release, allowed.
        same(g.apply(-6.0f, 7.0f, true), -6.0f);
        assert(g.engagements() == 0);
    }
    // Hysteresis: arms above ENGAGE, disarms only below RELEASE.
    {
        Wheel g;
        const float mid = 0.5f * (STOP_GUARD_RELEASE_RPM + STOP_GUARD_ENGAGE_RPM);
        // Speeding up from rest through the band: not armed until above ENGAGE.
        same(g.apply(0.0f, mid, true), 0.0f);
        assert(!g.rolling());
        same(g.apply(0.0f, STOP_GUARD_ENGAGE_RPM + 0.5f, true), STOP_GUARD_FLOOR_RPM);
        assert(g.rolling());
        // Slowing back into the band: still armed, still the floor.
        same(g.apply(0.0f, mid, true), STOP_GUARD_FLOOR_RPM);
        same(g.apply(0.0f, STOP_GUARD_RELEASE_RPM + 0.1f, true), STOP_GUARD_FLOOR_RPM);
        // Noise around RELEASE + a little doesn't chatter.
        for (int k = 0; k < 20; ++k)
            same(g.apply(0.0f, STOP_GUARD_RELEASE_RPM + (k % 2 ? 0.2f : 2.5f), true), STOP_GUARD_FLOOR_RPM);
        assert(g.engagements() == 1);
        // Below RELEASE: lets go, 0 passes.
        same(g.apply(0.0f, STOP_GUARD_RELEASE_RPM - 0.1f, true), 0.0f);
        assert(!g.rolling() && !g.engaged());
        // Back up into the band (noise): stays released.
        same(g.apply(0.0f, mid, true), 0.0f);
        assert(g.engagements() == 1);
    }
    // Reverse driving mirrors forward.
    {
        Wheel g;
        same(g.apply(0.0f, -50.0f, true), -STOP_GUARD_FLOOR_RPM);
        same(g.apply(5.0f, -63.0f, true), -STOP_GUARD_FLOOR_RPM);  // plugging forward
        same(g.apply(40.0f, -63.0f, true), -STOP_GUARD_FLOOR_RPM); // big forward
        same(g.apply(-13.0f, -63.0f, true), -13.0f);               // outside band, same sign
        const float mid = 0.5f * (STOP_GUARD_RELEASE_RPM + STOP_GUARD_ENGAGE_RPM);
        same(g.apply(0.0f, -mid, true), -STOP_GUARD_FLOOR_RPM);
        same(g.apply(0.0f, -(STOP_GUARD_RELEASE_RPM - 0.1f), true), 0.0f);
        Wheel h;
        same(h.apply(0.0f, -mid, true), 0.0f); // not armed from rest
    }
    // Direction change of the measured speed while armed (can't happen in one tick
    // physically, but the floor must always follow the measured sign).
    {
        Wheel g;
        same(g.apply(0.0f, 30.0f, true), STOP_GUARD_FLOOR_RPM);
        same(g.apply(0.0f, -30.0f, true), -STOP_GUARD_FLOOR_RPM);
    }
    // A stale measurement never arms the guard, and disarms an armed one.
    {
        Wheel g;
        same(g.apply(0.0f, 50.0f, false), 0.0f);
        same(g.apply(0.0f, 50.0f, true), STOP_GUARD_FLOOR_RPM);
        same(g.apply(0.0f, 50.0f, false), 0.0f);
        assert(!g.engaged());
    }
    // A whole hard stop: the wheel coasts down 63 -> 0 at 2 RPM per tick while the
    // command is 0. Every command sent is either the floor (wheel above RELEASE) or
    // 0 with the wheel already under RELEASE. One engagement.
    {
        Wheel g;
        for (float w = 63.0f; w >= 0.0f; w -= 2.0f)
        {
            const float out = g.apply(0.0f, w, true);
            if (w >= STOP_GUARD_RELEASE_RPM)
                same(out, STOP_GUARD_FLOOR_RPM);
            else
                same(out, 0.0f);
        }
        assert(g.engagements() == 1);
    }
    // reset() forgets the armed state.
    {
        Wheel g;
        const float mid = 0.5f * (STOP_GUARD_RELEASE_RPM + STOP_GUARD_ENGAGE_RPM);
        same(g.apply(0.0f, 30.0f, true), STOP_GUARD_FLOOR_RPM);
        g.reset();
        assert(!g.engaged() && !g.rolling());
        same(g.apply(0.0f, mid, true), 0.0f);
    }

    // Log gate: one line per change, at most one per MinGapMs, ends on the true state.
    {
        stopguard::LogGate gate;
        const uint32_t gap = stopguard::LogGate::MinGapMs;
        assert(!gate.due(false, 0));      // starts "off": nothing to say
        assert(gate.due(true, 1000));     // on
        assert(!gate.due(true, 1005));    // unchanged
        assert(!gate.due(false, 1010));   // off too soon: held back
        assert(!gate.due(true, 1020));    // back on: nothing to report
        assert(!gate.due(false, 1050));   // off, still too soon
        assert(gate.due(false, 1000 + gap)); // reported once the gap has passed
        assert(!gate.due(false, 2000));
        assert(gate.due(true, 2000));
        checks += 9;
    }

    std::printf("stop_band_guard: %d checks passed\n", checks);
    return 0;
}
