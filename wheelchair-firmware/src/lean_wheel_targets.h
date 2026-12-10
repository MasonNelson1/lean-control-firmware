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
// leanForwardIn: how far forward of the calibrated neutral the rider's weight is,
// inches (negative = back). driftGain: the "Pivot drift gain" setting, 0 = off.
inline Wheels shape(float left, float right, float measuredMean, float capRpm, float carryFraction = 0.0f,
                    float pivotHoldRpm = 0.0f, float pivotSpinRpm = common::LEAN_PIVOT_RPM, float leanForwardIn = 0.0f,
                    float driftGain = 0.0f, float driftSetPointIn = common::LEAN_PIVOT_DRIFT_OFFSET_IN)
{
    float forward = 0.5f * (left + right);
    float half = 0.5f * (left - right);
    const float askedHalf = half; // the lean command, before the rules below
    const float hold = std::fmax(0.0f, pivotHoldRpm);
    const float fadeEnd = std::fmax(common::LEAN_PIVOT_FADE_RPM, hold + common::LEAN_PIVOT_HOLD_FADE_RPM);
    const auto smooth = [](float x, float zeroAt, float oneAt) {
        const float t = std::fmax(0.0f, std::fmin(1.0f, (x - zeroAt) / (oneAt - zeroAt)));
        return t * t * (3.0f - 2.0f * t);
    };
    // How much of a slow, far-over turn this is, 0..1 (smooth in both; see the
    // long note further down). Used for the drift here and the spin speed below.
    const float pivotWeight =
        hold > 0.0f ? smooth(std::fabs(measuredMean), fadeEnd, hold) *
                          smooth(std::fabs(askedHalf) / common::LEAN_PIVOT_RPM, common::LEAN_PIVOT_SIDE_START,
                                 common::LEAN_PIVOT_SIDE_FULL)
                    : 0.0f;
    // Pivot drift (Charles, court 2026-12-05 15:25). Facing a defender side on,
    // a player turning through 180 backs off a little as he comes round, and
    // leans slightly back to do it. The chair could not: leaning back hard in a
    // pivot asked its middle for -39 RPM and it did +8; leaning back a little
    // asked -14 and did +4. Two reasons. A back lean in a far side lean barely
    // registers (the weight came 0.3 in back of neutral at most), and the
    // forward curve is a square law with a dead zone, so 0.3 in is no command at
    // all. And with no backward command the carry rule below kept the chair
    // rolling forward.
    // So in a slow far-over turn the forward part also gets a straight-line term
    // in the lean itself, with no dead zone: driftGain RPM per inch, measured
    // from LEAN_PIVOT_DRIFT_OFFSET_IN forward of neutral so that sitting neutral
    // counts as "back off a touch", up to LEAN_PIVOT_DRIFT_MAX_RPM either way.
    // A slight back lean then makes the forward part negative, which also stops
    // the carry rule (it only carries a forward part of the same sign as the
    // rolling); a slight forward lean leaves it carrying, so he can still creep
    // forward through the turn when he means to.
    const float askedForward = forward; // before the carry rule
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
    // The pivot drift itself (see the note above the carry rule). Three things
    // about how it is put together, all so that nothing steps:
    //  - Backward only. Charles, 15:35: he had mostly been leaning forward and
    //    flicking to the side, and that already creeps forward (+11 to +14 RPM
    //    logged). Adding to it would push him into the defender.
    //  - The set point is a setting since 15:50: against a defender a deliberate
    //    back lean "feels unnatural" (Mason). A flick straight to the side should
    //    back the chair off, and a forward lean keeps it creeping in. So the line
    //    sits forward of neutral: less forward than that backs off, in proportion.
    //  - The carried forward speed fades out over LEAN_PIVOT_CARRY_BAND_IN above
    //    the set point. Ride of 15:48: with the drift simply added before the
    //    carry rule, the forward part jumped from about zero to 0.8 of the
    //    measured speed (+23 RPM in one tick at 15:49:07.45) each time his weight
    //    crossed the set point, and his weight sits right around it. "Sometimes
    //    it feels great, sometimes it just feels weird."
    if (pivotWeight > 0.0f && driftGain > 0.0f)
    {
        const float drift = std::fmax(-common::LEAN_PIVOT_DRIFT_MAX_RPM,
                                      std::fmin(driftGain * (leanForwardIn - driftSetPointIn), 0.0f));
        const float carried = smooth(leanForwardIn, driftSetPointIn, driftSetPointIn + common::LEAN_PIVOT_CARRY_BAND_IN);
        forward += pivotWeight * (1.0f - carried) * (askedForward + drift - forward);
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
    const float pivot = common::LEAN_PIVOT_RPM *
                        std::fmax(0.0f, std::fmin(1.0f, (fadeEnd - rolling) / (fadeEnd - hold)));
    const float maxHalf = std::fabs(forward) + pivot;
    if (half > maxHalf)
        half = maxHalf;
    else if (half < -maxHalf)
        half = -maxHalf;
    // One continuous rule, no pivot mode (Charles, court 2026-12-05 14:50). The
    // version of 13:55-14:40 went over to a pure spin when three conditions met
    // (slow, little forward lean, far side lean), dropping the forward part to
    // zero as it did. Slowing made it engage harder, so it snapped in: "he is
    // turning and then boom, you can see the change activate". And the rider had
    // to hit a combination to get a 180.
    //
    // What a pivot is: forward speed v and turn rate w give a turn of radius v / w.
    // Small v with a big w IS a pivot about the middle of the chair, with the
    // inside wheel running backward, and it gets there by degrees as the chair
    // slows or the lean grows. So nothing is switched. Up to the "Crawl pivot
    // speed" setting the whole turn asked is allowed (the allowance above no
    // longer fades from standstill), the forward part stays whatever the lean and
    // the carry rule make it, and leaning back takes it negative as always: back
    // and to the side flips the chair, forward or neutral and a little to the
    // side trims the heading.
    //
    // The one thing still shaped by speed and lean is how fast a FAR side lean
    // spins at low speed ("Pivot spin speed"): the half difference grows, by a
    // smooth curve in both, from the asked value toward that speed at full lean.
    // A small or moderate lean is not touched, so fine turns stay as fine.
    if (hold > 0.0f)
    {
        const float boost = std::fmax(pivotSpinRpm, common::LEAN_PIVOT_RPM) / common::LEAN_PIVOT_RPM - 1.0f;
        half *= 1.0f + pivotWeight * boost;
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

// Pivot lead limit (Charles, court 2026-12-05 15:05). In a pivot one wheel is
// driven forward and the other backward. The forward one answers at once; the
// other has to be braked, pass through zero and get going the other way, and
// the right one takes about twice as long over that as the left. Until it has,
// the chair's middle moves FORWARD whatever the rider asked: logged 14:56-15:02,
// leaning back in a pivot asked the middle of the chair for -17 RPM and got -2,
// neutral asked +3 and got +5. Against a defender that pushes the chair into
// him, where a player wants it to stay put or back off a little.
//
// So in a pivot (the two commands of opposite sign) neither wheel may run more
// than `lead` RPM ahead of where the other one's MEASURED speed puts it: for
// the middle of the chair to move at the commanded mean m, a wheel whose
// partner is doing p should be doing 2m - p. The wheel that is ahead waits for
// the one that is behind, and the middle goes where the lean says, backward
// included. A larger lead spins up sooner and creeps more; 0 switches it off.
// Outside a pivot (both commands the same way) nothing is touched.
// targetLeft / targetRight: what shape() asked for this tick, before the
// smoothers. Since 16:30 they decide whether this is a pivot and where its
// middle is. Until then the smoothed commands did, and the smoothed middle only
// came down as fast as the forward smoother lets it: flicking at 1.3 m/s
// (16:15:08) the chair took 0.8 s to shed its speed at about 1.2 m/s^2, the
// inside wheel sitting at 12-17 RPM under the stop guard the whole time, before
// anything turned. "It's not cutting in anymore but there is a delay." With the
// asked middle used at once, the forward wheel's command drops to it at once,
// the stop guard brakes that wheel by current as it does the other, and the
// chair sheds the speed about twice as fast. Left out, the commands are used.
inline Wheels balancePivot(float left, float right, float leftMeasured, float rightMeasured, float lead,
                           float targetLeft = NAN, float targetRight = NAN)
{
    if (std::isnan(targetLeft) || std::isnan(targetRight))
    {
        targetLeft = left;
        targetRight = right;
    }
    if (!(lead > 0.0f) || !(targetLeft * targetRight < 0.0f))
        return {left, right};
    const float mean = 0.5f * (targetLeft + targetRight);
    const auto bound = [lead, mean](float command, bool forwardWheel, float mirror) {
        // The command may not be more than the lead past the mirror of the other
        // wheel. The mirror may be on the other side of zero: while it was
        // floored at zero the forward wheel could always be driven at the lead,
        // and a backing pivot never backed (15:41: the middle asked for -27 and
        // -48 RPM did +5 and +9). But never past the asked middle itself: that
        // put the forward wheel at -50 for a middle of -20.
        if (forwardWheel)
            return std::fmin(command, std::fmax(mirror + lead, mean));
        return std::fmax(command, std::fmin(mirror - lead, mean));
    };
    // Only the wheel that is AHEAD is held back (16:15). While both were bound to
    // each other's mirror, the wheel that had to reverse was only ever asked for
    // `lead` RPM more than it was doing: a small error, a small current (11-14 A
    // where 24 were available), a slow reversal, and the forward wheel waiting
    // on it. The wheel that is behind gets its whole command.
    // "Ahead" = further from the asked middle, in the direction it is asked to go.
    const bool leftForward = targetLeft > 0.0f;
    const float aheadLeft = (leftForward ? 1.0f : -1.0f) * (leftMeasured - mean);
    const float aheadRight = (leftForward ? -1.0f : 1.0f) * (rightMeasured - mean);
    // No edges (game of 2026-12-08). "Is this a pivot" is read from the raw lean
    // targets, and in a slow turn the inside wheel's target sits near zero and
    // changes sign with every wobble of the lean: the rule switched on or off 150
    // times a minute, half the pivots lasted under 0.3 s, and each switch-on cut a
    // rolling wheel to the asked middle, where the stop guard braked it at up to
    // 24 A, and the next tick let it go. Which wheel is "ahead" was also chosen
    // afresh every tick, so inside a pivot the two wheels took turns being held,
    // 7-12 times a second. Mason: "my chair's going like this". Slow-turn wheel
    // jolts were 101 a minute against 27 on 12/05.
    //  - The rule now comes in with how far the command is into a pivot: nothing
    //    while the smaller of the two opposite targets is at zero, all of it from
    //    LEAN_PIVOT_BALANCE_FADE_RPM. A target flickering through zero changes
    //    nothing.
    //  - The hold is shared by how far ahead each wheel is: all on one wheel only
    //    when it leads the other by LEAN_PIVOT_AHEAD_BAND_RPM or more, half each
    //    when they are level.
    const float smaller = std::fmin(std::fabs(targetLeft), std::fabs(targetRight));
    const float depth = std::fmin(smaller / common::LEAN_PIVOT_BALANCE_FADE_RPM, 1.0f);
    float shareLeft = 0.5f + 0.5f * (aheadLeft - aheadRight) / common::LEAN_PIVOT_AHEAD_BAND_RPM;
    shareLeft = shareLeft < 0.0f ? 0.0f : (shareLeft > 1.0f ? 1.0f : shareLeft);
    const float boundLeft = bound(left, leftForward, 2.0f * mean - rightMeasured);
    const float boundRight = bound(right, !leftForward, 2.0f * mean - leftMeasured);
    return {left + depth * shareLeft * (boundLeft - left), right + depth * (1.0f - shareLeft) * (boundRight - right)};
}

// The turn's own smoother (drive_constants.h LEAN_TURN_*): a first-order follow
// of the asked half difference with a rate limit. Starts from zero again after a
// gap in the calls (RPM driving paused).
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

    // The value update() would start from at nowMs (0 after a gap), and setting
    // it (spin_exit.h re-seats the turn at zero).
    float current(uint32_t nowMs) const { return started_ && nowMs - lastMs_ <= GapMs ? value_ : 0.0f; }
    void set(float value) { value_ = value; }

private:
    float value_ = 0.0f;
    uint32_t lastMs_ = 0;
    bool started_ = false;
};
} // namespace leantargets
