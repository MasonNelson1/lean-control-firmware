#pragma once

// LEAN wheel targets: from the lean command's two wheel speeds to what the chair
// should actually be asked for, under the speed knob's cap (Charles/Mason live,
// 2026-12-02). Used by setMotorPower in main.cpp.
//
// A lean command is a forward part (the mean of the two wheels) and a turn part
// (half their difference). Two things went wrong on the ride of 20:29-20:35:
//
// 1. A side lean is a "spin on the spot" request, up to about 52 RPM of half
//    difference, more than the forward speed at anything under 1.7 m/s. So a
//    forward-and-sideways lean asked the INSIDE wheel to run backward (logged: on
//    position 3, outside +52 and inside -31 RPM with the chair rolling at 35; on
//    position 1, +39 and -14). The rider: "it gives up on going forward and just
//    starts turning". The inside wheel cannot reverse at once, so only half the
//    asked wheel difference arrived (13 of 26 RPM at 0.6-1.4 m/s) and the chair
//    felt like it fought itself.
//    So the turn is limited to what the forward part can carry plus a pivot
//    allowance: |half difference| <= |forward| + pivot. The pivot allowance is the
//    whole spin (LEAN_PIVOT_RPM) at standstill and fades to nothing by
//    LEAN_PIVOT_FADE_RPM of rolling speed, where "rolling" is the larger of the
//    asked forward speed and the measured one. Standing still, a side lean spins
//    the chair exactly as before. Rolling, the inside wheel slows down, to a stop
//    at most, and the chair carves around it instead of pivoting.
//
// 2. When forward plus turn would put a wheel over the knob's cap, the turn kept
//    its place and the forward part was cut (my rule from earlier that evening).
//    On position 1 that happened on nearly every turn, so the chair stopped to
//    turn; on position 3 there was room, and the positions felt different. Now
//    both parts shrink by the same factor: the chair follows the same curve on
//    every position, only slower.
//
// Pure logic, no Arduino. Tests: tests/native/stop_band_guard_test.cpp.

#include <cmath>
#include <cstdint>

#include "drive_constants.h"

namespace leantargets
{
struct Wheels
{
    float left, right; // wheel RPM, forward positive
    float pivot = 0.0f; // 0..1: how far the command has gone over to a pivot turn (shape())
};

// left/right: the lean command's wheel speeds, RPM (fractions of MAX_SPEED
// already multiplied out). measuredMean: mean of the two measured wheel speeds,
// RPM. capRpm: the speed knob's cap, RPM (> 0). carryFraction: the "Turn carry
// speed" setting, 0 = the rule as it was on 2026-12-02. pivotHoldRpm: the "Crawl
// pivot speed" setting, 0 = the pivot allowance fades from standstill as before.
// pivotSpinRpm: the "Pivot spin speed" setting, each wheel's speed in a full pivot.
inline Wheels shape(float left, float right, float measuredMean, float capRpm, float carryFraction = 0.0f,
                    float pivotHoldRpm = 0.0f, float pivotSpinRpm = common::LEAN_PIVOT_RPM)
{
    float forward = 0.5f * (left + right);
    float half = 0.5f * (left - right);
    const float askedForward = forward, askedHalf = half; // the lean command, before the rules below
    float pivotWeight = 0.0f;
    // Carry the turn on the chair's own momentum (ride of 21:32): leaning
    // sideways, the rider's forward lean drops to almost nothing (median 0.05 of
    // full in turns, against 0.37 rolling straight), so the forward part asked
    // for was 2-8 RPM with the chair rolling at 20-45, and the rule below then
    // cut the turn down to that: 13 RPM of half difference where 27 was asked.
    // "He can't get it to go side to side." A rider who leans sideways while
    // rolling wants to turn, not to stop. So while the chair rolls the same way
    // the rider is asking for (or the rider asks for no forward speed at all),
    // the forward part is held up to what the turn needs, but never above
    // LEAN_COAST_KEEP of the measured speed: the chair never speeds up for a
    // turn, and it loses speed steadily through one, so a held side lean
    // tightens into a spin instead of circling for ever.
    if (forward * measuredMean >= 0.0f)
    {
        float carry = std::fmin(std::fabs(half), common::LEAN_COAST_KEEP * std::fabs(measuredMean));
        // Fast turns (Caleb, court 2026-12-05). At speed the turn is tame: the
        // most half difference a full side lean asks for is about 29 RPM. So
        // "what the turn needs" held the forward part at 29 RPM with the chair
        // rolling at 85-100, and the rule below then put the inside wheel at
        // forward - half = 0: a hard brake on a wheel doing 70 RPM, every time
        // the rider's forward lean dipped while he tightened a wide turn (logged
        // 12:39: mean target 33 RPM against 85 rolling, inside wheel asked for 5
        // against 69). The chair lurched, his body pitched forward, the forward
        // lean came back, and it repeated every 0.6 s. With the setting above 0
        // the forward part is instead held at that fraction of the MEASURED
        // speed, coming in over the first LEAN_CARRY_FULL_HALF_RPM of turn so a
        // trace of side lean does not switch it on. Below 1 it still never
        // speeds the chair up and still loses speed through the turn, steadily
        // instead of at once. Leaning back ends it as before (the test above).
        if (carryFraction > 0.0f)
        {
            const float held = std::fmin(carryFraction, common::LEAN_CARRY_MAX_FRACTION) * std::fabs(measuredMean) *
                               std::fmin(std::fabs(half) / common::LEAN_CARRY_FULL_HALF_RPM, 1.0f);
            carry = std::fmax(carry, held);
        }
        if (std::fabs(forward) < carry)
            forward = measuredMean >= 0.0f ? carry : -carry;
    }
    const float rolling = std::fmax(std::fabs(forward), std::fabs(measuredMean));
    // Crawl pivot speed (Mason, court 2026-12-05 13:40): standing still a full
    // side lean spun the chair at 165-180 deg/s and felt right; crawling forward
    // at 15-23 RPM the same lean got 90-110, because the allowance had already
    // faded (10 RPM left at 20 RPM of rolling) and the turn was cut to forward +
    // 10. "Too slow when crawling forward." With the setting above 0 the whole
    // allowance is kept up to that rolling speed and then fades to nothing over
    // LEAN_PIVOT_HOLD_FADE_RPM, never ending below LEAN_PIVOT_FADE_RPM. At and
    // above that end speed nothing changes: the turning tuned at speed on
    // 12/02 and 12/05 keeps the rule it was tuned with.
    const float hold = std::fmax(0.0f, pivotHoldRpm);
    const float fadeEnd = std::fmax(common::LEAN_PIVOT_FADE_RPM, hold + common::LEAN_PIVOT_HOLD_FADE_RPM);
    const float pivot = common::LEAN_PIVOT_RPM *
                        std::fmax(0.0f, std::fmin(1.0f, (fadeEnd - rolling) / (fadeEnd - hold)));
    const float maxHalf = std::fabs(forward) + pivot;
    if (half > maxHalf)
        half = maxHalf;
    else if (half < -maxHalf)
        half = -maxHalf;
    // Pivot turn (Caleb, court 2026-12-05 13:55). Keeping the allowance alone
    // changed nothing on the chair: crawling at 17-32 RPM with a full side lean
    // the inside wheel was still asked for -3 RPM and did +5 (before: -5 and +3),
    // because the rules above keep a forward part under the turn, and outside
    // plus-and-minus that is one wheel driving and the other standing. A flick
    // needs the two wheels going opposite ways at about the same speed. So with
    // the setting above 0, and all three of these true, the command goes over
    // (smoothly, by the product of the three) to the pure spin the side lean
    // asks for: forward part to zero, the whole asked half difference.
    //  - the chair is slow: MEASURED speed under the setting, fading out by
    //    fadeEnd (the asked forward speed is not used: he leans forward a little
    //    while crawling, 0.23 of full in that ride);
    //  - the rider is not asking for much forward: under LEAN_PIVOT_FWD_FULL of
    //    the top speed, gone by LEAN_PIVOT_FWD_NONE;
    //  - the side lean is far over: above LEAN_PIVOT_SIDE_START of a full spin
    //    ask, complete at LEAN_PIVOT_SIDE_FULL.
    // Standing still the command is already that spin, so nothing changes there;
    // above fadeEnd, with a forward lean, or with a moderate side lean, nothing
    // changes either.
    if (hold > 0.0f)
    {
        const auto ramp = [](float x, float zeroAt, float oneAt) {
            return std::fmax(0.0f, std::fmin(1.0f, (x - zeroAt) / (oneAt - zeroAt)));
        };
        const float slow = ramp(std::fabs(measuredMean), fadeEnd, hold);
        const float noForward = ramp(std::fabs(askedForward), common::LEAN_PIVOT_FWD_NONE_RPM, common::LEAN_PIVOT_FWD_FULL_RPM);
        const float farOver = ramp(std::fabs(askedHalf) / common::LEAN_PIVOT_RPM, common::LEAN_PIVOT_SIDE_START,
                                   common::LEAN_PIVOT_SIDE_FULL);
        pivotWeight = slow * noForward * farOver;
        // The spin a pivot goes to: the asked half difference, scaled so that a
        // full side lean gives pivotSpinRpm per wheel. At LEAN_PIVOT_RPM that is
        // the asked spin itself; above it a flick is faster than a spin from a
        // moderate lean at standstill, which was liked as it is.
        const float pivotHalf = askedHalf * (std::fmax(pivotSpinRpm, 0.0f) / common::LEAN_PIVOT_RPM);
        forward *= 1.0f - pivotWeight;
        half += pivotWeight * (pivotHalf - half);
    }
    const float fastest = std::fabs(forward) + std::fabs(half); // the faster wheel's speed
    if (fastest > capRpm && fastest > 0.0f)
    {
        const float k = capRpm / fastest;
        forward *= k;
        half *= k;
    }
    return {forward + half, forward - half, pivotWeight};
}

// The turn's own smoother (drive_constants.h LEAN_TURN_*): a first-order follow
// of the asked half difference with a rate limit. Starts from zero again after a
// gap in the calls (the chair left LEAN, or a calibration paused driving).
class TurnSmoother
{
public:
    static constexpr uint32_t GapMs = 100;

    // tauS, maxRate: the "Turn response time" and "Turn max rate" settings.
    float update(float target, float dt, uint32_t nowMs, float tauS = common::LEAN_TURN_TAU_S,
                 float maxRate = common::LEAN_TURN_MAX_RATE_RPM_S)
    {
        if (!started_ || nowMs - lastMs_ > GapMs || !(dt > 0.0f) || !std::isfinite(target))
            value_ = 0.0f;
        started_ = true;
        lastMs_ = nowMs;
        if (!(dt > 0.0f) || !std::isfinite(target))
            return value_;
        float rate = (target - value_) / ((tauS > 0.0f ? tauS : 0.0f) + dt);
        const float top = maxRate > 0.0f ? maxRate : common::LEAN_TURN_MAX_RATE_RPM_S;
        rate = rate > top ? top : (rate < -top ? -top : rate);
        value_ += rate * dt;
        return value_;
    }

private:
    float value_ = 0.0f;
    uint32_t lastMs_ = 0;
    bool started_ = false;
};
} // namespace leantargets
