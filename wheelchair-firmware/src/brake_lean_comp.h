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
// Hard-braking threshold (2026-12-02, further down): with the "Hard braking
// threshold" setting above 0 only the deceleration ABOVE it is compensated, so
// easing off, coasting and gentle speed changes cannot feed themselves.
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

// ---- Hard-braking threshold (court 2026-12-01, added 2026-12-02) ------------
//
// What went wrong without it: gain 0.5 was right for full-speed stops, but in
// ordinary riding ANY slowing moved the lean back, which slowed the chair more.
// Logged 22:53:16-19 and 22:53:29-31 (logs/sessions/2026-12-01-221017.csv.gz):
// the rider held a full forward lean at 4.9-5.2 m/s, and the chair braked by
// itself in seven bursts of 0.2-0.4 s, each peaking at 1.0-1.6 m/s^2 (mean
// 0.7-1.1), about 0.7 s apart, losing 1 m/s in 3 s. Each burst grew out of a
// ripple of only 0.4-0.5 m/s^2.
//
// So: shift = gain x (deceleration - threshold), and nothing at or below the
// threshold. Threshold = the "Hard braking threshold" setting; 0 = no threshold,
// and the shift is then exactly what it was before this existed.
//
// Why this shape (a "dead band") and not a ramp up to the full gain x
// deceleration: what makes the chair brake by itself is how much MORE shift a
// little more deceleration gives (the slope, inches per m/s^2), not the shift.
//  - The lean command is worth about 3.4 m/s of speed target per inch (logged:
//    0.69 of full speed per inch around mid-lean, full speed 4.95 m/s on knob 4),
//    and the chair closes a speed gap with a time constant of 0.6-1 s.
//  - So one m/s^2 of extra deceleration, through a slope S, asks for
//    3.4 x S / (0.6..1) m/s^2 more. Against it works the rider's own lurch
//    (0.2-0.6 in per m/s^2 forward, E15), but that arrives 0.3-0.5 s late.
//  - Braking feeds itself once S is above lurch + 0.18..0.3, that is 0.4-0.9 in
//    per m/s^2, and for the first few tenths of a second (before the body has
//    moved) already above 0.2-0.3. That matches the court: 0.3 held, 0.5 dragged.
//  - Dead band: the slope is 0 below the threshold, so in ordinary riding the
//    loop is open whatever the gain; above it the slope is the gain, the same as
//    the chair has been ridden with.
//  - A smooth ramp from 1 to 2 m/s^2 that reaches the full gain x deceleration
//    (like the turn fade's level) is 2.75 x the gain in the middle: 1.4 in per
//    m/s^2 at gain 0.5. Any slow-down that got past the threshold would snap
//    into a hard brake.
// The price: a hard stop gets less shift than before for the same gain (at
// 3 m/s^2 with threshold 1.0: gain 0.5 gives 1.0", like the old 0.33; gain 0.75
// gives the old 0.5's 1.5"), so the gain is retuned upward WITH the threshold on.
// Above the threshold the old warning still holds: too high a gain feeds itself.
//
// It lets go as fast as the deceleration estimate falls (FilterTauS), with no
// slow release like the turn fade's: a shift that outlived the braking would
// hold the lean back, and the brake on, after the rider asked to go again,
// which is the drag this is here to remove.
//
// Where to set it, from the same log: riding with a forward lean and no
// compensation, the chair slowed harder than 1.0 m/s^2 for 0.15 s in 100 s and
// never harder than 1.5; full-speed stops passed 1.0 within 0.1-0.5 s and then
// held 2.3-2.8. So 1.0 keeps ordinary riding out and costs a hard stop almost
// nothing; 1.5 is the next step if it still drags.
//
// The setting is stored in tenths of a m/s^2 in one byte (10 = 1.0 m/s^2): a
// saved profile had 7 bytes left and a float takes 8 (DriveSettings.cpp).
//
// Upper limit of the setting, in tenths: 2.5 m/s^2. Braced hard stops held
// 2.3-2.5 and unbraced ones 2.3-2.8, so anything higher would switch the
// compensation off in the very stops it is for.
constexpr uint8_t MaxThresholdSetting = 25;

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
constexpr float TrackWidthEstimateM = 0.60f;

// One wheel as the VESC last reported it: wheel RPM (forward positive), the
// count of STATUS_1 frames so far (it changes when a new one arrives) and when
// the latest arrived (VescStatus erpm / rpmFrames / lastRpmMs).
struct WheelStatus
{
    float rpm;
    uint32_t frames;
    uint32_t atMs;
};

// The threshold in m/s^2 for a "Hard braking threshold" setting (tenths). Divided
// by 10, not multiplied by 0.1, so 10 is exactly 1.0 and 0 exactly 0.
inline float thresholdFor(uint8_t setting)
{
    return setting / 10.0f;
}

// The deceleration the shift is computed from, m/s^2 (>= 0): what is believed
// (at most MaxBelievedDecel) minus the threshold, and 0 at or below it. 0 too
// when speeding up, rolling backwards or near standstill. It does not depend on
// the gain, so DBG BLC shows whether the gate is open (> 0) before the feature
// is switched on. A threshold of 0 (or negative, or nan) is no threshold: the
// believed deceleration comes back untouched.
inline float decelOverFor(float accel, float speed, float threshold)
{
    if (!(accel < 0.0f) || !(speed > FadeStartMS))
        return 0.0f;
    const float believed = std::fmin(-accel, MaxBelievedDecel);
    if (!(threshold > 0.0f))
        return believed;
    return believed > threshold ? believed - threshold : 0.0f;
}

// CoP shift (inches, >= 0) for a gain, acceleration (m/s^2, negative = slowing),
// speed (m/s, forward positive) and threshold (m/s^2, 0 = none).
inline float shiftFor(float gain, float accel, float speed, float threshold = 0.0f)
{
    if (!(gain > 0.0f) || !(accel < 0.0f) || !(speed > FadeStartMS))
        return 0.0f;
    const float fade = std::fmin((speed - FadeStartMS) / (FadeFullMS - FadeStartMS), 1.0f);
    return std::fmin(gain * decelOverFor(accel, speed, threshold) * fade, MaxShiftIn);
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

class Compensator
{
public:
    // Call every control tick. Returns the inches to subtract from the CoP's y.
    // lean: the chair is in LEAN. Outside LEAN, or with either wheel's status
    // older than StaleMs (or never received), returns 0 and forgets the estimate.
    // With gain 0 the shift is exactly 0 but the estimate keeps running, so
    // DBG BLC can show the acceleration before the feature is switched on.
    // threshold: m/s^2 of deceleration that is not compensated (thresholdFor);
    // 0 = none, the shift as it was before the threshold existed.
    float update(const WheelStatus &left, const WheelStatus &right, float circumferenceM, uint32_t nowMs, bool lean,
                 float gain, float threshold = 0.0f)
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
        threshold_ = threshold > 0.0f ? threshold : 0.0f;
        over_ = decelOverFor(accel_, speed_, threshold_);
        shift_ = shiftFor(gain, accel_, speed_, threshold_);
        lateral_ = lateralAccelFor(left.rpm * metresPerSecondPerRpm, right.rpm * metresPerSecondPerRpm,
                                   TrackWidthEstimateM);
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
        speed_ = accel_ = shift_ = level_ = lateral_ = 0.0f;
        threshold_ = over_ = 0.0f;
    }

    bool valid() const { return valid_; }  // the last update() had fresh speeds in LEAN
    float accel() const { return accel_; } // filtered, m/s^2, negative = slowing
    float speed() const { return speed_; } // mean of the two wheels, m/s, forward positive
    float shift() const { return shift_; } // what the last update() returned
    // The threshold the last update() used, m/s^2 (0 = none), and the
    // deceleration above it that the shift was computed from (decelOverFor).
    // decelOver() > 0 = the gate is open. Both 0 after a reset.
    float threshold() const { return threshold_; }
    float decelOver() const { return over_; }
    // How hard the chair is braking, 0..1, for the braking turn fade: fast up,
    // slow down. 0 after a reset (outside LEAN, stale wheel status).
    float level() const { return level_; }
    // Lateral acceleration, m/s^2, positive = toward the rider's left
    // (lateralAccelFor). From the latest wheel speeds, unfiltered. Logging only.
    float lateralAccel() const { return lateral_; }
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
    float threshold_ = 0.0f, over_ = 0.0f;
    uint32_t levelAtMs_ = 0; // when level_ was last updated (only read while it is falling)
};
} // namespace brakecomp
