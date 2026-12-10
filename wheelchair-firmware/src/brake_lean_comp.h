#pragma once

// Braking lean compensation (Charles/Mason live, 2026-12-01).
//
// The rider brakes by leaning back. As the chair slows, inertia throws the upper
// body forward, the centre of pressure (CoP) moves forward with it, and the lean
// math reads that as "go forward" and eases off the brake. Logged that evening:
// 0.1 s after a lean-back the speed target fell from 155 to 46 RPM, then climbed
// back to 118 RPM over the next 0.6 s with the rider still trying to stop, and
// sat at 50-80 RPM for the rest of the stop. Deceleration limited itself to about
// 1.5-2 m/s^2 whatever the motor limits were. The rider is paralyzed from the
// waist down and can't brace against it.
//
// So: estimate the chair's deceleration from the measured wheel speeds and take
// the CoP shift it is expected to cause (gain x deceleration, inches) off the
// CoP's forward (y) coordinate before the corner lean math sees it
// (LeanDriveMode::getTargetsFromSample). Only while rolling forward and slowing.
// Gain = the "Braking lean compensation" setting, inches per m/s^2; 0 = off, and
// the shift is then exactly 0.
//
// Too high a gain feeds back on itself: slowing reads as a back lean, which
// brakes harder, which reads as more back lean. The shift cap and the speed fade
// bound that (it can never push the chair into reverse: no shift below
// FadeStartMS or rolling backwards), but tune the gain up from small values
// against the DBG BLC line.
//
// Since 2026-12-09 there is a mirror for rolling backward and slowing
// (reverseShiftFor): a negative shift, so the CoP moves forward.
//
// Signs: wheel RPM is forward-positive on both sides (stop_band_guard.h).
//
// The same deceleration estimate also drives the braking turn fade (further
// down): left/right lean counts for less while braking hard.
//
// Pure logic, no Arduino. Tests: tests/native/brake_lean_comp_test.cpp.

#include <cmath>
#include <cstdint>

namespace brakecomp
{
// Low-pass on the acceleration estimate. One STATUS_1 step is 20 ms, and its
// arrival time is known to 1 ms, so a single difference carries about 5% jitter
// plus the ERPM noise; 90 ms averages 4-5 status frames. Longer would lag the
// lurch it is meant to cancel (the logged rebound built up over 0.6 s).
constexpr float FilterTauS = 0.09f;
// STATUS_1 arrives every 20 ms. Older than this (5 missed frames) the speed is
// not trusted: no shift, and the estimate starts over. Same age as the stop-band
// guard uses (main.cpp STOP_GUARD_FRESH_MS).
constexpr uint32_t StaleMs = 100;
// No shift at or below FadeStartMS (0.2 m/s, about 6 wheel RPM, just above the
// VESC's 5.2 RPM dead band where the measured speed stops meaning much), full
// shift from FadeFullMS, a straight ramp between, so nothing steps at the end of
// a stop. At 2 m/s^2 the ramp takes 0.15 s.
constexpr float FadeStartMS = 0.2f;
constexpr float FadeFullMS = 0.5f;
// The most the CoP is ever moved, inches. The full-lean reach is about 2", so
// this already covers the whole forward range.
constexpr float MaxShiftIn = 3.0f;
// Upper limit of the gain setting, inches per m/s^2.
constexpr float MaxGain = 3.0f;
// One status frame can't change the speed faster than this (about 1 g; the
// tyres give up first). Limits what a single garbled ERPM can put into the filter.
constexpr float MaxSampleAccel = 10.0f;
// The most deceleration the shift is computed from. A locked or slipping wheel
// reads as far more deceleration than the chair has, and believing it would lean
// the command further back and hold the skid. Court 2026-12-01: braced stops at
// the -20 A motor limit slowed at a steady 2.3-2.5 m/s^2 with no skid felt, so
// 4 m/s^2 leaves room for a higher motor limit and still cuts off a lock-up.
constexpr float MaxBelievedDecel = 4.0f;

// ---- Braking turn fade (Charles/Mason on the court, 2026-12-01) -------------
//
// In a hard stop the rider throws their upper body back. Any small left/right
// imbalance while doing that is a turn command; the chair turns, that flings the
// body the other way, which commands the opposite turn, and it oscillates and is
// hard to hold. So left/right lean counts for less while braking hard: the turn
// is multiplied by (1 - fade x level), where fade is the "Braking turn fade"
// setting (0 = off, the turn is then untouched) and level is 0..1, "how hard are
// we braking", from the same filtered deceleration as the shift above.
//
// No turn fade at or below this much deceleration, m/s^2. Easing off the lean or
// coasting down slows the chair at a few tenths of a m/s^2, and steering through
// that must feel as it always has.
constexpr float TurnFadeStartDecel = 0.5f;
// Full turn fade from this much deceleration, m/s^2. The stops that oscillated
// were the hard ones; braced stops that evening held 2.3-2.5 m/s^2 and unbraced
// ones 1.5-2 (see the top of this file), so 2.0 has every hard stop at full fade.
// Between the two the level follows a smoothstep: no kink at either end.
constexpr float TurnFadeFullDecel = 2.0f;
// The level rises as fast as the deceleration estimate does (FilterTauS, 90 ms:
// the fade has to be there before the rider's body arrives) but falls with this
// time constant, seconds. At the end of a stop the deceleration is gone within
// 0.1-0.2 s while the rider is still settling back upright; steering comes back
// over about a second (63% after 0.4 s, 95% after 1.2 s) instead of snapping
// back under a body that is still moving.
constexpr float TurnFadeReleaseTauS = 0.4f;
// A falling level this close to where it is heading lands on it, so it reaches
// exactly 0 after a stop instead of decaying for ever (0.1% of the turn).
constexpr float TurnFadeSnap = 0.001f;
// Upper limit of the setting: at most 90% of the turn is taken away, so the
// rider can always still steer a little in the hardest stop.
constexpr float MaxTurnFade = 0.9f;

// Distance between the two drive wheels' contact patches, metres. AN ESTIMATE,
// NOT MEASURED: 0.60 m is the guess recorded in notes/2026-11-21-summary.md
// ("Measure track width"). Used only for the lateral acceleration logged in
// DBG BLC, never for control; that number scales as 1/this, so correct it here
// once someone puts a tape measure on the chair.
// MEASURED 2026-12-05 (Charles, rider seated, tape on the floor between the
// centres of the two contact patches): 37 in = 0.94 m. The 0.60 m guess used
// until then overstated every lateral acceleration and wheel-speed yaw rate
// logged before this by 1.57x. The name is kept: tools and tests refer to it.
constexpr float TrackWidthEstimateM = 0.94f;

// One wheel as the VESC last reported it: wheel RPM (forward positive), the
// count of STATUS_1 frames so far (it changes when a new one arrives) and when
// the latest arrived (VescStatus erpm / rpmFrames / lastRpmMs).
struct WheelStatus
{
    float rpm;
    uint32_t frames;
    uint32_t atMs;
};

// CoP shift (inches, >= 0) for a gain, acceleration (m/s^2, negative = slowing)
// and speed (m/s, forward positive).
inline float shiftFor(float gain, float accel, float speed)
{
    if (!(gain > 0.0f) || !(accel < 0.0f) || !(speed > FadeStartMS))
        return 0.0f;
    const float fade = std::fmin((speed - FadeStartMS) / (FadeFullMS - FadeStartMS), 1.0f);
    return std::fmin(gain * std::fmin(-accel, MaxBelievedDecel) * fade, MaxShiftIn);
}

// ---- Reverse braking lean compensation (Charles/Mason live, 2026-12-09) -----
//
// Backing up got fast on 12/09, and then stopping from it lurched the rider and
// the motors jumped and jittered. The braking shift above runs only rolling
// forward. Rolling BACKWARD and slowing, inertia throws the upper body BACKWARD:
// the CoP moves back, the lean math reads more back lean ("keep reversing") and
// fights the stop; when the body settles the read lets go and the chair lurches.
//
// Sign, reasoned from the forward case: there the chair decelerates (accel < 0),
// the body is thrown forward (y up) and the shift is SUBTRACTED from y. In both
// cases the body moves opposite to the chair's acceleration, so the throw is
// about -gain x accel on y and the cancelling correction is +gain x accel. Rolling
// backward and slowing, accel > 0 (speed forward-positive is rising toward 0), so
// the correction is +y: the CoP is moved FORWARD. Through the same "subtract from
// y" path that is a NEGATIVE shift, which is what this returns.
//
// Exactly the forward shift mirrored (speed and acceleration negated): same
// gain, same speed fade on |speed| (nothing below 0.2 m/s backward, so it can
// never push the chair forward out of a stop), same caps. Like the forward one
// it feeds on itself a little (slowing reads as a forward lean, which slows it
// more), bounded the same way.
// Inches (<= 0) to SUBTRACT from the CoP's y for a gain, acceleration (m/s^2,
// positive = slowing while rolling backward) and speed (m/s, forward positive).
inline float reverseShiftFor(float gain, float accel, float speed)
{
    return -shiftFor(gain, -accel, -speed);
}

// Where the brake level is heading (0..1) for an acceleration (m/s^2, negative =
// slowing) and speed (m/s, forward positive): a smoothstep from TurnFadeStartDecel
// to TurnFadeFullDecel, times the same speed fade as the shift so nothing steps
// at the end of a stop. 0 when speeding up, rolling backwards or near standstill.
inline float brakeLevelFor(float accel, float speed)
{
    if (!(accel < -TurnFadeStartDecel) || !(speed > FadeStartMS))
        return 0.0f;
    const float speedFade = std::fmin((speed - FadeStartMS) / (FadeFullMS - FadeStartMS), 1.0f);
    const float t = std::fmin((-accel - TurnFadeStartDecel) / (TurnFadeFullDecel - TurnFadeStartDecel), 1.0f);
    return t * t * (3.0f - 2.0f * t) * speedFade;
}

// What the turn is multiplied by for a "Braking turn fade" setting and a brake
// level. Exactly 1 with the setting at 0 (or negative, or nan) or the level at 0.
inline float turnScaleFor(float fade, float level)
{
    if (!(fade > 0.0f) || !(level > 0.0f))
        return 1.0f;
    return 1.0f - std::fmin(fade, MaxTurnFade) * std::fmin(level, 1.0f);
}

// The chair's lateral (centripetal) acceleration, m/s^2, from the two wheel
// speeds (m/s, forward positive): forward speed x yaw rate, yaw rate = (right -
// left) / track width.
// Sign: POSITIVE = the chair is accelerating toward the rider's LEFT (rolling
// forward and turning left, right wheel faster). The rider's upper body is then
// thrown to the RIGHT, which moves the CoP toward +x (x is positive to the
// right, like DBG COP). Negative = accelerating right, body thrown left, CoP x
// down. In reverse the same wheel difference gives the opposite sign, as it
// should: the chair still yaws the same way but curves toward the other side.
inline float lateralAccelFor(float leftMS, float rightMS, float trackM)
{
    return 0.5f * (leftMS + rightMS) * (rightMS - leftMS) / trackM;
}

// ---- Turn lean compensation (Charles on the court, 2026-12-05, E17) ---------
//
// The sideways twin of the launch and braking compensation. In a circle at
// about 3 m/s the chair's own turning throws the rider's upper body outward,
// the CoP's x moves out with it, the lean math reads "stop turning", the turn
// eases, the body falls back in and it starts again: logged 11:34:22-31, the
// turn command went from 1.0 to near 0 and back every 0.6 s, the inside wheel
// from 85 to 40 RPM and back, the outside wheel steady. So the expected outward
// shift (gain x lateral acceleration, inches) is put back on x before the
// corner lean math sees it. Gain = the "Turn lean compensation" setting, inches
// per m/s^2; 0 = off, and the shift is then exactly 0.
//
// Unlike the braking shift this one feeds itself: more turn gives more lateral
// acceleration gives more shift toward the turn. What bounds it:
//  - MaxLateralShiftIn, well under the side reach (1.9 in on the baseline);
//  - MaxBelievedLateral: a braked inside wheel reads as 10 m/s^2 on the 0.60 m
//    track estimate, more than the tyres hold;
//  - LeanDriveMode applies it only while the rider's measured lean is on the
//    inside of the turn, fading to nothing as the lean nears neutral
//    (LateralFullLeanIn). Sitting up or leaning out ends the turn as before: it
//    can keep a turn the rider is holding, never start or hold one for them;
//  - only rolling forward, with the same speed fade as the braking shift.
// 1.0 since the wide-turn ride of 2026-12-05 12:39 (was 0.75): the gyro showed
// the body moving about 1.4 in at 4.3 m/s^2 (0.33 in per m/s^2), so 0.75 could
// cancel only half of it and a turn held for 10 s still pulsed every 0.6 s.
constexpr float MaxLateralShiftIn = 1.0f;
// 3.8 on the measured 0.94 m track is the 6.0 this was ridden with on the old
// 0.60 m guess (court 2026-12-05), so the cap acts where it did.
// 5.0 since the same ride (was 3.8): the lateral acceleration now comes from
// the gyro when there is one (main.cpp), which a skidding inside wheel cannot
// inflate; the wide turn peaked at 4.3.
constexpr float MaxBelievedLateral = 5.0f;
// The shift is applied in full while the measured lean is on the inside of the
// turn or at neutral, and fades to nothing by this far on the OUTSIDE. Before
// 12:39 on 2026-12-05 it faded out over the last half inch on the inside, which
// switched it off exactly when the body had been thrown out to neutral. A rider
// who sits up in a turn is carried well past this (0.33 in per m/s^2), so
// sitting up still ends the turn.
constexpr float LateralFullLeanIn = 0.5f;
// Upper limit of the setting, inches per m/s^2. First estimate from the logged
// circle: x swung about 1.7 in while the lateral acceleration swung about 8.
// 0.3, under the 0.33 in per m/s^2 the body was measured to move: below that
// the shift is always smaller than the throw it answers, so with the rider
// sitting up the command still points out of the turn and it cannot hold itself.
constexpr float MaxLateralGain = 0.3f;

// Inches to ADD to the CoP's x (positive = toward the rider's right) for a gain,
// a lateral acceleration (m/s^2, positive = toward the rider's left, body thrown
// right; lateralAccelFor) and a forward speed (m/s).
inline float lateralShiftFor(float gain, float lateral, float speed)
{
    if (!(gain > 0.0f) || !(speed > FadeStartMS))
        return 0.0f;
    const float fade = std::fmin((speed - FadeStartMS) / (FadeFullMS - FadeStartMS), 1.0f);
    const float believed = std::fmax(-MaxBelievedLateral, std::fmin(lateral, MaxBelievedLateral));
    const float shift = -std::fmin(gain, MaxLateralGain) * believed * fade;
    return std::fmax(-MaxLateralShiftIn, std::fmin(shift, MaxLateralShiftIn));
}

// What LeanDriveMode adds to x: the shift, only while the measured lean (inches
// right of neutral) is on the same side, scaled up over LateralFullLeanIn.
inline float lateralShiftApplied(float shift, float leanFromNeutral)
{
    if (shift == 0.0f)
        return 0.0f;
    const float inside = shift > 0.0f ? leanFromNeutral : -leanFromNeutral; // inches into the turn
    if (inside >= 0.0f)
        return shift;
    if (inside <= -LateralFullLeanIn)
        return 0.0f;
    return shift * (1.0f + inside / LateralFullLeanIn);
}

class Compensator
{
public:
    // Call every control tick. Returns the inches to subtract from the CoP's y:
    // positive braking forward (shiftFor with gain), negative braking backward
    // (reverseShiftFor with reverseGain, 2026-12-09; 0 = off, the default).
    // lean: the chair is in LEAN. Outside LEAN, or with either wheel's status
    // older than StaleMs (or never received), returns 0 and forgets the estimate.
    // With gain 0 the shift is exactly 0 but the estimate keeps running, so
    // DBG BLC can show the acceleration before the feature is switched on.
    float update(const WheelStatus &left, const WheelStatus &right, float circumferenceM, uint32_t nowMs, bool lean,
                 float gain, float reverseGain = 0.0f)
    {
        const auto fresh = [nowMs](const WheelStatus &w) { return w.frames != 0 && nowMs - w.atMs <= StaleMs; };
        if (!lean || !fresh(left) || !fresh(right))
        {
            reset();
            return 0.0f;
        }
        const float metresPerSecondPerRpm = circumferenceM / 60.0f;
        wheel_[0].take(left, left.rpm * metresPerSecondPerRpm);
        wheel_[1].take(right, right.rpm * metresPerSecondPerRpm);
        valid_ = true;
        speed_ = 0.5f * (left.rpm + right.rpm) * metresPerSecondPerRpm;
        accel_ = 0.5f * (wheel_[0].accel + wheel_[1].accel);
        // At most one of the two is non-zero: they need opposite speed signs.
        shift_ = shiftFor(gain, accel_, speed_) + reverseShiftFor(reverseGain, accel_, speed_);
        lateral_ = lateralAccelFor(left.rpm * metresPerSecondPerRpm, right.rpm * metresPerSecondPerRpm,
                                   TrackWidthEstimateM);
        // The same 90 ms low-pass as the acceleration, for the turn lean
        // compensation: the raw value jumps with every status frame.
        {
            const float dt = (nowMs - lateralAtMs_) / 1000.0f;
            lateralFiltered_ = lateralSeeded_ ? lateralFiltered_ + dt / (FilterTauS + dt) * (lateral_ - lateralFiltered_)
                                              : lateral_;
            lateralSeeded_ = true;
            lateralAtMs_ = nowMs;
        }
        // Brake level: up at once (the target is already the filtered estimate),
        // down with TurnFadeReleaseTauS. It runs whatever the settings are, so
        // DBG BLC shows it before the turn fade is switched on.
        const float target = brakeLevelFor(accel_, speed_);
        if (target >= level_)
            level_ = target;
        else
        {
            const float dt = (nowMs - levelAtMs_) / 1000.0f;
            level_ += dt / (TurnFadeReleaseTauS + dt) * (target - level_);
            if (level_ - target < TurnFadeSnap)
                level_ = target;
        }
        levelAtMs_ = nowMs;
        return shift_;
    }

    void reset()
    {
        wheel_[0] = wheel_[1] = {};
        valid_ = false;
        speed_ = accel_ = shift_ = level_ = lateral_ = lateralFiltered_ = 0.0f;
        lateralSeeded_ = false;
    }

    // Inches to add to the CoP's x for the "Turn lean compensation" setting
    // (lateralShiftFor on the filtered lateral acceleration). 0 after a reset.
    float lateralShift(float gain) const { return valid_ ? lateralShiftFor(gain, lateralFiltered_, speed_) : 0.0f; }
    // The same from a turn rate measured by a gyro (rad/s, positive = turning
    // left): lateral acceleration = forward speed x turn rate. Unlike the wheel
    // speeds it does not jump when the braked inside wheel skids.
    float lateralShiftFromYaw(float gain, float yawRate) const
    {
        return valid_ ? lateralShiftFor(gain, speed_ * yawRate, speed_) : 0.0f;
    }
    float lateralAccelFiltered() const { return lateralFiltered_; }

    bool valid() const { return valid_; }  // the last update() had fresh speeds in LEAN
    float accel() const { return accel_; } // filtered, m/s^2, negative = slowing
    float speed() const { return speed_; } // mean of the two wheels, m/s, forward positive
    float shift() const { return shift_; } // what the last update() returned (negative = reverse braking)
    // How hard the chair is braking, 0..1, for the braking turn fade: fast up,
    // slow down. 0 after a reset (outside LEAN, stale wheel status).
    float level() const { return level_; }
    // Lateral acceleration, m/s^2, positive = toward the rider's left
    // (lateralAccelFor). From the latest wheel speeds, unfiltered. Logging only.
    float lateralAccel() const { return lateral_; }
    // One wheel's own acceleration, m/s^2 (0 = left, 1 = right), from its
    // STATUS_1 frames with the same 90 ms low-pass; accel() is the mean of the
    // two. Logging only (DBG SLIP): a wheel that breaks loose speeds up or slows
    // down on its own.
    float wheelAccel(int side) const { return wheel_[side].accel; }
    // The DBG BLC line goes out only while rolling, either way.
    bool moving() const { return valid_ && std::fabs(speed_) > FadeStartMS; }

private:
    // Each wheel is differentiated on its own status frames and only when a NEW
    // one arrived: the control tick is 5 ms and the frames come every 20 ms, so
    // differencing every tick gives three zeros and a spike, and the two VESCs'
    // frames don't arrive together.
    struct Wheel
    {
        bool seeded = false;
        uint32_t frames = 0, atMs = 0;
        float speed = 0.0f, accel = 0.0f;

        void take(const WheelStatus &s, float metresPerSecond)
        {
            if (!seeded)
            {
                seeded = true;
                frames = s.frames;
                atMs = s.atMs;
                speed = metresPerSecond;
                return;
            }
            if (s.frames == frames)
                return;
            frames = s.frames;
            const uint32_t dtMs = s.atMs - atMs;
            // Two frames read in the same millisecond (the loop was busy and both
            // were queued): no time base. Keep the older sample and difference
            // against it when the next frame comes.
            if (dtMs == 0)
                return;
            const float dt = dtMs / 1000.0f;
            float sample = (metresPerSecond - speed) / dt;
            sample = std::fmax(-MaxSampleAccel, std::fmin(sample, MaxSampleAccel));
            // Weighted by the real gap, so a late or missed frame still filters right.
            accel += dt / (FilterTauS + dt) * (sample - accel);
            atMs = s.atMs;
            speed = metresPerSecond;
        }
    };

    Wheel wheel_[2];
    bool valid_ = false;
    float speed_ = 0.0f, accel_ = 0.0f, shift_ = 0.0f;
    float level_ = 0.0f, lateral_ = 0.0f;
    uint32_t levelAtMs_ = 0; // when level_ was last updated (only read while it is falling)
    float lateralFiltered_ = 0.0f;
    bool lateralSeeded_ = false;
    uint32_t lateralAtMs_ = 0;
};
} // namespace brakecomp
