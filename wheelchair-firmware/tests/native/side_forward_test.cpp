// Side lean suppresses the forward reading at low speed (lean_layout.h
// sideForwardSuppression, drive_constants.h SIDE_FWD_COUPLING_IN_PER_IN,
// 2026-12-09 ride 4: right 180s from standstill swung wide because a right lean
// read ~2.7 in forward). The steps LeanDriveMode runs on the corner layout:
// suppression on y, cornerCommand, then the wheel targets from shape().
#include "drive_constants.h"
#include "driveModes/lean_layout.h"
#include "lean_wheel_targets.h"
#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr float K = common::SIDE_FWD_COUPLING_IN_PER_IN;
    constexpr float S = common::SIDE_FWD_SIDE_START_IN;
    constexpr float Crawl = 15.0f;       // setting 127 on this build
    constexpr float FullRpm = 300.0f;    // stands in for MAX_SPEED in wheel RPM
    constexpr float Authority = 0.45f;   // lean::TurnAuthorityStopped
    constexpr float SpinRpm = 70.0f;     // pivot spin speed on this build
    const lean::NeutralZone Zone = lean::neutralZone({0.0f, 0.0f}, nullptr, S, 0.15f);
    const lean::Reach Reach{2.0f, 1.9f, 2.25f, 2.25f};

    // Mean of the wheel targets (the "middle") and the speed command for a CoP
    // offset (x right, y forward) at a rolling speed, with `coupling`.
    struct Out
    {
        float speed, middle;
    };
    Out ask(float x, float y, float rollingRpm, float coupling)
    {
        const float cut = lean::sideForwardSuppression(y - Zone.yForward, x - Zone.x0, S, coupling, rollingRpm, Crawl);
        const lean::Command c = lean::cornerCommand({x, y - cut}, Zone, Reach);
        const float forward = c.speed * FullRpm, half = c.turn * Authority * FullRpm;
        const auto w = leantargets::shape(forward + half, forward - half, rollingRpm, FullRpm, 0.0f, Crawl, SpinRpm);
        return {c.speed, 0.5f * (w.left + w.right)};
    }
} // namespace

int main()
{
    assert(std::fabs(K * (2.25f - S) - 2.6f) < 0.2f); // ~2.6 in off at a full (2.25 in) side lean

    // Full right lean dragging the CoP 2.5 in forward, at standstill: no forward
    // ask, the middle stays put (pivot about the centre). Without it: forward.
    {
        const Out off = ask(2.25f, 2.5f, 0.0f, 0.0f);
        const Out on = ask(2.25f, 2.5f, 0.0f, K);
        assert(off.speed > 0.5f && off.middle > 5.0f);
        assert(on.speed == 0.0f && std::fabs(on.middle) < 1.0f);
        // The same at the crawl speed itself.
        assert(ask(2.25f, 2.5f, Crawl, K).speed == 0.0f);
    }
    // A deliberate big forward lean on top of the side lean (artifact + full
    // forward reach) still asks for forward: the arc still widens.
    {
        const Out on = ask(2.25f, 2.7f + Reach.forward, 0.0f, K);
        assert(on.speed > 0.7f && on.middle > 20.0f);
    }
    // A small side wander under S (a straight forward lean): unchanged.
    for (float y : {0.5f, 1.5f, 2.5f})
    {
        const Out off = ask(0.7f, y, 0.0f, 0.0f), on = ask(0.7f, y, 0.0f, K);
        assert(off.speed == on.speed && off.middle == on.middle);
    }
    // No side lean: bit for bit unchanged, at any speed.
    for (float rolling : {0.0f, 10.0f, 22.0f, 60.0f})
        for (float y : {0.3f, 1.0f, 2.5f, 4.0f})
        {
            const Out off = ask(0.0f, y, rolling, 0.0f), on = ask(0.0f, y, rolling, K);
            assert(off.speed == on.speed && off.middle == on.middle);
        }
    // Rolling at or above twice the crawl speed: unchanged, either direction.
    for (float rolling : {2.0f * Crawl, 45.0f, 100.0f, -2.0f * Crawl, -60.0f})
    {
        const Out off = ask(2.25f, 2.5f, rolling, 0.0f), on = ask(2.25f, 2.5f, rolling, K);
        assert(off.speed == on.speed && off.middle == on.middle);
    }
    // Between crawl and 2 x crawl it fades linearly.
    assert(std::fabs(lean::sideForwardSuppression(3.0f, 2.0f, S, K, 1.5f * Crawl, Crawl) - 0.5f * K * (2.0f - S)) < 1e-5f);
    // Leaning back (and back + side) is never touched; nor left vs right.
    assert(lean::sideForwardSuppression(-1.0f, 2.25f, S, K, 0.0f, Crawl) == 0.0f);
    assert(lean::sideForwardSuppression(0.0f, 2.25f, S, K, 0.0f, Crawl) == 0.0f);
    assert(lean::sideForwardSuppression(1.0f, -2.0f, S, K, 0.0f, Crawl) ==
           lean::sideForwardSuppression(1.0f, 2.0f, S, K, 0.0f, Crawl));
    // Never more than the forward offset; off with coupling or crawl at 0, or NaN speed.
    assert(lean::sideForwardSuppression(0.5f, 2.25f, S, K, 0.0f, Crawl) == 0.5f);
    assert(lean::sideForwardSuppression(2.0f, 2.25f, S, 0.0f, 0.0f, Crawl) == 0.0f);
    assert(lean::sideForwardSuppression(2.0f, 2.25f, S, K, 0.0f, 0.0f) == 0.0f);
    assert(lean::sideForwardSuppression(2.0f, 2.25f, S, K, NAN, Crawl) == 0.0f);

    // Latched per manoeuvre (sideForwardSuppressionLatched, 2026-12-09 ride 5).
    {
        constexpr float D = common::SIDE_FWD_HOLD_DECAY_IN_PER_S, C = common::SIDE_FWD_RELEASE_CAP_IN,
                        R = common::SIDE_FWD_RELEASE_S, Dt = 0.005f;
        static_assert(D > 0.0f && C > 0.0f && R > 0.0f, "latch constants");
        const int rampTicks = static_cast<int>(R / Dt + 0.5f);
        auto step = [&](lean::SideForwardLatch &l, float fwd, float x, float rpm) {
            return lean::sideForwardSuppressionLatched(l, fwd, x, S, K, rpm, Crawl, Dt, D, C, R);
        };
        auto spin = [&](lean::SideForwardLatch &l) {
            step(l, 2.5f, 2.25f, 0.0f);
            for (int i = 0; i < 100; ++i)
                step(l, 2.5f, 2.25f, 5.0f);
        };
        // The loop case: a spin latched at standstill stays fully suppressed as
        // the chair's middle speeds up past 2 x crawl.
        lean::SideForwardLatch l;
        assert(step(l, 2.5f, 2.25f, 0.0f) == std::fmin(2.5f, K * (2.25f - S)));
        for (float rpm : {Crawl, 1.5f * Crawl, 2.0f * Crawl, 69.0f, -40.0f})
            assert(step(l, 2.5f, 2.25f, rpm) == std::fmin(2.5f, K * (2.25f - S)));
        // The side lean eases but stays past the start: the cut follows down no
        // faster than D (0.1 s from x 2.25 to 1.25 in: down by D * 0.1 in, not 1 in).
        float cut = 0.0f;
        for (int i = 0; i < 20; ++i)
            cut = step(l, 3.0f, 1.25f, 30.0f);
        assert(std::fabs(cut - K * (2.25f - S - D * 20 * Dt)) < 1e-3f);

        // (A) 180 then hold still, body slightly forward (0.6 in): soaked up on
        // the release tick, then given back smoothly over R, no snap.
        {
            lean::SideForwardLatch a;
            spin(a);
            float prev = step(a, 0.6f, 0.2f, 3.0f);
            assert(prev == 0.6f && a.heldIn == 0.0f && a.residualIn == C);
            for (int i = 1; i <= rampTicks; ++i)
            {
                cut = step(a, 0.6f, 0.2f, 3.0f);
                assert(cut <= prev && prev - cut < 2.0f * C * Dt / R * 1.01f); // never a jump
                prev = cut;
            }
            assert(cut < 0.01f && a.residualIn < 0.01f);
            for (int i = 0; i < 5; ++i)
                cut = step(a, 0.6f, 0.2f, 3.0f);
            assert(cut == 0.0f && a.residualIn == 0.0f && a.releaseInPerS == 0.0f);
            // Unlatched now: the same lean rolling at 2 x crawl is a carve (no cut).
            assert(step(a, 2.5f, 2.25f, 2.0f * Crawl) == 0.0f && a.heldIn == 0.0f);
        }
        // (B) 180 into a sprint (2 in forward, past 2 x CAP): untouched on the
        // very tick the side lean returns, and on every tick after.
        {
            lean::SideForwardLatch b;
            spin(b);
            assert(step(b, 2.0f, 0.3f, 3.0f) == 0.0f);
            for (int i = 0; i < rampTicks; ++i)
                assert(step(b, 2.0f, 0.3f, 3.0f + i) == 0.0f);
        }
        // In between (1.2 in): part of it on the release tick, and more forward
        // never asks for less (the more forward, the wider/faster).
        {
            float prevOut = -1.0f;
            for (float y = 0.0f; y <= 2.5f; y += 0.05f)
            {
                lean::SideForwardLatch m;
                spin(m);
                const float out = y - step(m, y, 0.3f, 3.0f);
                assert(out >= prevOut - 1e-5f);
                prevOut = out;
            }
        }
        // A side lean back past the start while still at or below crawl
        // re-latches; once rolling faster it does not (a carve out of the exit).
        {
            lean::SideForwardLatch r;
            spin(r);
            step(r, 0.6f, 0.0f, 3.0f);
            assert(step(r, 2.5f, -2.25f, 10.0f) == std::fmin(2.5f, K * (2.25f - S)) && r.residualIn == 0.0f);
            spin(r);
            step(r, 0.6f, 0.0f, 3.0f);
            assert(step(r, 2.5f, -2.25f, 60.0f) == 0.0f && r.heldIn == 0.0f);
        }
        // A deliberate forward lean beyond the cut still passes during the spin.
        lean::SideForwardLatch d;
        const float big = 2.7f + Reach.forward;
        assert(big - step(d, big, 2.25f, 0.0f) > 2.0f);
        // Back lean while latched: untouched, but the latch holds.
        assert(step(d, -1.0f, 2.25f, 50.0f) == 0.0f && d.heldIn > 0.0f);
    }
    // A rolling carve never latches: the same as the unlatched function.
    for (float rolling : {1.01f * Crawl, 22.0f, 2.0f * Crawl, 60.0f, -45.0f})
    {
        lean::SideForwardLatch l;
        for (float x : {1.0f, 2.25f, 3.0f, 0.3f})
        {
            assert(lean::sideForwardSuppressionLatched(l, 2.5f, x, S, K, rolling, Crawl, 0.005f, 3.0f, 0.9f, 0.4f) ==
                   lean::sideForwardSuppression(2.5f, x, S, K, rolling, Crawl));
            assert(l.heldIn == 0.0f);
        }
    }
    // No side lean: never latches, never cuts, at any speed; off with coupling 0 or NaN.
    for (float rolling : {0.0f, 10.0f, 60.0f})
    {
        lean::SideForwardLatch l;
        assert(lean::sideForwardSuppressionLatched(l, 2.5f, 0.0f, S, K, rolling, Crawl, 0.005f, 3.0f, 0.9f, 0.4f) == 0.0f);
        assert(lean::sideForwardSuppressionLatched(l, 2.5f, 0.7f, S, K, rolling, Crawl, 0.005f, 3.0f, 0.9f, 0.4f) == 0.0f);
        assert(l.heldIn == 0.0f);
    }
    {
        lean::SideForwardLatch l;
        lean::sideForwardSuppressionLatched(l, 2.5f, 2.25f, S, K, 0.0f, Crawl, 0.005f, 3.0f, 0.9f, 0.4f);
        assert(lean::sideForwardSuppressionLatched(l, 2.5f, 2.25f, S, 0.0f, 0.0f, Crawl, 0.005f, 3.0f, 0.9f, 0.4f) == 0.0f);
        assert(l.heldIn == 0.0f);
        assert(lean::sideForwardSuppressionLatched(l, 2.5f, 2.25f, S, K, NAN, Crawl, 0.005f, 3.0f, 0.9f, 0.4f) == 0.0f);
    }

    std::puts("side_forward: all passed");
    return 0;
}
