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

    std::puts("side_forward: all passed");
    return 0;
}
