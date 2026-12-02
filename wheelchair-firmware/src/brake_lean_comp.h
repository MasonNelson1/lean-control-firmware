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
// Signs: wheel RPM is forward-positive on both sides (stop_band_guard.h).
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

class Compensator
{
public:
    // Call every control tick. Returns the inches to subtract from the CoP's y.
    // lean: the chair is in LEAN. Outside LEAN, or with either wheel's status
    // older than StaleMs (or never received), returns 0 and forgets the estimate.
    // With gain 0 the shift is exactly 0 but the estimate keeps running, so
    // DBG BLC can show the acceleration before the feature is switched on.
    float update(const WheelStatus &left, const WheelStatus &right, float circumferenceM, uint32_t nowMs, bool lean,
                 float gain)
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
        shift_ = shiftFor(gain, accel_, speed_);
        return shift_;
    }

    void reset()
    {
        wheel_[0] = wheel_[1] = {};
        valid_ = false;
        speed_ = accel_ = shift_ = 0.0f;
    }

    bool valid() const { return valid_; }  // the last update() had fresh speeds in LEAN
    float accel() const { return accel_; } // filtered, m/s^2, negative = slowing
    float speed() const { return speed_; } // mean of the two wheels, m/s, forward positive
    float shift() const { return shift_; } // what the last update() returned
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
};
} // namespace brakecomp
