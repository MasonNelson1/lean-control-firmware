#pragma once

// Yaw turn layer (Option C, 2026-12-08 night; design and numbers in
// docs/tuning-options/OPTION-C-yaw.md). Behind main.cpp YAW_TURN_LAYER, which is
// OFF: with it off nothing here runs and the chair is exactly as before.
//
// Today a side lean becomes a wheel-speed difference and a pile of wheel rules
// (lean_wheel_targets.h, main.cpp setMotorPower) decides what each wheel gets.
// This layer commands the chair's MOTION instead: a yaw rate and the speed of the
// chair's middle. The ask still comes from leantargets::shape() (so the mapping
// from lean to turn, the carry rule, the crawl pivot allowance, the pivot spin
// speed and the knob cap all stay as ridden), but what happens after it is new:
//
//  1. Rate reference. The asked half difference (which IS a yaw rate: half x 2 /
//     track) is followed with a limit on YAW ACCELERATION taken from the hand
//     demos (SD log LEAN0025), not the 120/300 RPM/s turn/pivot rate limits.
//     At speed the limit is today's 120 RPM/s and the reference is exactly
//     today's TurnSmoother.
//  2. Feedforward lead. The VESC speed loop follows a setpoint with a ~0.10 s lag
//     in the wheel difference (fitted from LEAN0018/19/24); the setpoint is put
//     ahead of the reference by that lag times its rate, so the motors get their
//     current when the turn starts, not 0.1 s later.
//  3. Yaw feedback. The measured yaw rate (the VESC gyros when they are fresh and
//     agree, else the wheel speeds) is compared with the reference and the
//     difference is added to the wheel difference, bounded. A wheel slow to
//     reverse is then pushed harder instead of the turn waiting on it, and the
//     spin stops when the reference stops. Low speed only.
//  4. Middle feedback (replaces balancePivot's lead limit). In a pivot the
//     middle of the chair is kept at the forward speed asked by taking the error
//     off both wheels: the wheel that is ahead waits, the one that is behind gets
//     more, with no "which wheel is ahead" decision to flip.
//  5. Rolling flick (replaces the pivot drift for a ROLLING chair only). Far
//     over and rolling slowly, the middle is slowed to what the hands did in a
//     180 from a roll: sideways acceleration (middle speed x yaw rate) of at most
//     FlickLateralAccel. Standing still, shape()'s pivot drift (the back-off
//     against a defender) is kept.
//
// Units: half differences and wheel speeds in wheel RPM, forward positive;
// half = (left - right) / 2, so positive = turning RIGHT. Gyro yaw (gyro_yaw.h)
// is positive turning LEFT, so it enters with a minus sign.
//
// Pure logic, no Arduino. Tests: tests/native/yaw_turn_test.cpp.
// Offline replay against a fitted chair model: tools/yaw_sim/.

#include <cmath>
#include <cstdint>

#include "drive_constants.h"

namespace yawturn
{
// Track width, m: the measured 0.94 m (README of 2026-12-08), the same as
// brakecomp::TrackWidthEstimateM; main.cpp static_asserts they agree.
constexpr float TrackM = 0.94f;
constexpr float DegToRad = 0.017453292519943295f;

// Gyro yaw -> wheel yaw. Spun by hand in DISARM (LEAN0025, no motor driving, so
// no wheel slip) both VESC gyros read 0.942-0.946 of the yaw the wheel speeds
// give with the 0.94 m track; riding (LEAN0024) 0.947. So the wheels' effective
// track is ~0.995 m or the gyro scale is 5% low; either way, 1/0.945 puts the
// gyro on the same scale as the wheel speeds and the asked half difference.
// (Riding LEAN0018, 0.89: the extra 5% there is real wheel slip.)
constexpr float GyroToWheelYaw = 1.0f / 0.945f;
// The two gyros agree to 0.01-0.056 rad/s rms in tonight's logs; more apart than
// this, one of them is wrong and the wheel speeds are used instead.
constexpr float GyroAgreeRadS = 0.35f;
// Sign check: the wheels say the chair turns faster than this one way while the
// gyros say the other way for this long -> the gyro is not trusted again until
// power-off (a VESC remounted, a firmware that flips an axis). Logged only.
constexpr float GyroSignCheckRadS = 1.5f;
constexpr uint32_t GyroSignCheckMs = 250;

struct Params
{
    // Yaw acceleration limits of the reference at low speed, deg/s^2 (wheel
    // yaw). Hand 180s (LEAN0025): the yaw rate rose at up to 770-1000 deg/s^2
    // (0.1 s average) on the spot and 730-900 from a roll; they stopped at up to
    // 730-1400 and went from one turn into the other through zero at 870-1370.
    // The motors can give about 600-950 deg/s^2 at their 32.7 A limit (fitted
    // 5-8 wheel RPM/s per amp of current difference), so up = 900 asks for what
    // the hands did and what the motors can just about do. These are the
    // "throws me about" knob: lower both.
    float accelUpDps2 = 900.0f;
    float accelDownDps2 = 1200.0f;
    // First-order time constant on the ask before the limits, s: today's
    // LEAN_TURN_TAU_S, which takes single-sample steps out of the lean.
    // At speed: today's turn rate limit, half-difference RPM/s
    // (LEAN_TURN_MAX_RATE_RPM_S, 120 "felt great" in S-turns on 12/02).
    // main.cpp sets both from the live "Turn response time" and "Turn max rate"
    // settings every tick, so at speed the turn is today's whatever they are.
    float tauS = common::LEAN_TURN_TAU_S;
    float fastRateRpmS = common::LEAN_TURN_MAX_RATE_RPM_S;
    // Speed band over which everything low-speed here fades out, measured mean
    // wheel RPM: 45 = the crawl pivot speed default (1.4 m/s, the top of the
    // hand-rolled 180s), 60 = where today's crawl pivot allowance and pivot spin
    // boost end (45 + LEAN_PIVOT_HOLD_FADE_RPM). Above 60 RPM (1.9 m/s) the
    // turn is today's: no lead, no feedback, today's rate limit.
    float lowSpeedFullRpm = 45.0f;
    float lowSpeedNoneRpm = 60.0f;
    // Feedforward lead, s: the VESC speed loop's lag in the wheel difference.
    // Fitted (tools/yaw_sim, LEAN0018/19/24 replayed by simulation): 8 RPM/s
    // per A x 1.1 A per RPM of error + 1/s drag -> 1/(8.8 + 1) = 0.10 s.
    float leadS = 0.10f;
    // Yaw feedback: RPM of half difference per RPM of half-difference error, and
    // its integral per second. In tools/yaw_sim (fitted model, right wheel 40%
    // weak) the 180 times are flat from kp 0.5 to 5 and ki 2 to 40: the 15 RPM
    // bound and the motor current limits decide, not the gains. Without the
    // feedback (kp = ki = 0) the same 180 settles 0.1-0.5 s later and peaks at
    // 221 instead of 245 deg/s. The model has no drivetrain slack and no rider
    // in the loop, both of which make a real loop ring sooner, so the gains are
    // the low end of the flat range. "Overshoots the basket" knob: lower kp,
    // then ki.
    float kp = 0.8f;
    float ki = 4.0f;
    // The feedback never adds more than this to the half difference, RPM, nor
    // its integral more than intMaxRpm: 15 RPM is a quarter of a full spin's
    // 62, enough to cover a reversing wheel that lags (LEAN0024 277.0 s: the
    // reversing wheel 15-30 RPM behind for 0.3 s), too little to spin the chair
    // on a bad gyro.
    float fbMaxRpm = 15.0f;
    float intMaxRpm = 8.0f;
    // Feedback error dead zone, half-difference RPM: 1.5 RPM = 6 deg/s, three
    // times the gyro's noise at rest (0.04 rad/s rms, LEAN0018/24/25), so a gyro
    // offset never turns a still chair.
    float fbDeadRpm = 1.5f;
    // Middle feedback: RPM taken off both wheels per RPM the middle runs ahead of
    // the asked forward speed, and its most. balancePivot's lead limit acts like
    // a gain of 1 on the other wheel's speed, but per wheel and with a choice of
    // which wheel waits that flipped 7-12 times a second (2026-12-08 game). 0.6
    // on the MEAN keeps 40% margin to that and has no choice to flip. In
    // tools/yaw_sim a spot 180 drifts 0.07-0.15 m with a 40% weak right wheel
    // (hands: 0.10-0.21 m); the model is symmetric otherwise, so it cannot
    // tune this: the court does. 20 RPM = 0.6 m/s, the most it ever moves the
    // middle. "Cuts into the defender" knob: raise the gain toward 1.
    float middleGain = 0.6f;
    float middleMaxRpm = 20.0f;
    // Rolling flick: the most sideways acceleration (middle speed x yaw rate),
    // m/s^2. Hands in a 180 from a 0.8-1.4 m/s roll (LEAN0025 150-211 s): 1.2-2.9
    // at the peak yaw, median about 2.0, the middle at 0.3-0.65 m/s. "Carves too
    // wide from a roll" knob: lower it.
    float flickLateralAccel = 2.0f;
    // Middle speed (measured mean, RPM) over which a far side lean goes over
    // from "standing flick" (shape()'s pivot drift: back off from the defender)
    // to "rolling flick" (keep rolling at the sideways-acceleration limit):
    // 10-20 RPM = 0.3-0.6 m/s. Hands: 180s on the spot drifted 0.10-0.21 m;
    // from 0.8 m/s and up they kept rolling.
    float rollFlickStartRpm = 10.0f;
    float rollFlickFullRpm = 20.0f;
};

// smoothstep from 0 at a to 1 at b (a < b), clamped.
inline float smooth(float x, float a, float b)
{
    float t = (x - a) / (b - a);
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    return t * t * (3.0f - 2.0f * t);
}

// 1 at low speed, 0 at and above lowSpeedNoneRpm.
inline float lowSpeedWeight(float measuredMeanRpm, const Params &p)
{
    return 1.0f - smooth(std::fabs(measuredMeanRpm), p.lowSpeedFullRpm, p.lowSpeedNoneRpm);
}

// Wheel yaw (rad/s, positive LEFT) for a half difference (RPM, positive RIGHT).
inline float yawFromHalf(float halfRpm, float metresPerRpm) { return -2.0f * halfRpm * metresPerRpm / TrackM; }
inline float halfFromYaw(float yawRadS, float metresPerRpm) { return -0.5f * yawRadS * TrackM / metresPerRpm; }

// Forward target in a rolling flick (step 5 in the header). shapeForward: the
// forward part shape() gave (carry and pivot drift in it), RPM. leanForward:
// the rider's own forward ask before shape(), RPM. halfRef: this tick's yaw
// reference as a half difference, RPM. pivot: shape()'s pivot weight (far over
// and slow, 0..1). Returns the forward target, RPM.
inline float flickForward(float shapeForward, float leanForward, float measuredMean, float halfRef, float pivot,
                          float metresPerRpm, const Params &p)
{
    const float roll = smooth(std::fabs(measuredMean), p.rollFlickStartRpm, p.rollFlickFullRpm);
    const float w = pivot * roll;
    if (!(w > 0.0f))
        return shapeForward;
    const float dir = measuredMean >= 0.0f ? 1.0f : -1.0f;
    // A real lean the other way (past the dead zone) is obeyed as today.
    if (leanForward * dir < 0.0f)
        return shapeForward;
    // Keep rolling: what the carry rule keeps (LEAN_COAST_KEEP of the measured
    // speed) or the rider's own forward ask, whichever is more...
    const float keep = std::fmax(common::LEAN_COAST_KEEP * std::fabs(measuredMean), leanForward * dir);
    // ...but no faster than the sideways-acceleration limit allows at this yaw.
    const float yaw = std::fabs(yawFromHalf(halfRef, metresPerRpm));
    const float cap = yaw > 1e-3f ? p.flickLateralAccel / yaw / metresPerRpm : 1e9f;
    const float rolling = dir * std::fmin(keep, cap);
    return shapeForward + w * (rolling - shapeForward);
}

// Where the measured yaw came from on the last tick.
enum class YawSource : uint8_t
{
    Wheels = 0,
    Gyro = 1,
    GyroDistrusted = 2, // the sign check tripped; wheels until power-off
};

struct Output
{
    float left, right; // wheel setpoints, RPM, before the knob clamp, holds and stop guard
    float half;        // (left - right) / 2
    float halfRef;     // the shaped yaw reference as a half difference, RPM
    float halfMeasured; // measured yaw as a half difference, RPM
    float feedback;    // what the yaw feedback added to the half difference, RPM
    float middle;      // what the middle feedback added to both wheels, RPM
    YawSource source;
};

class Layer
{
public:
    static constexpr uint32_t GapMs = 100; // like leantargets::TurnSmoother

    // Step 1: the yaw reference. halfAsk: shape()'s half difference, RPM.
    // Returns the reference (half difference, RPM). Call once per tick before
    // wheels(); the rolling flick uses the value it returns.
    float reference(float halfAsk, float measuredMean, float dt, uint32_t nowMs, const Params &p,
                    float metresPerRpm)
    {
        if (!started_ || nowMs - lastMs_ > GapMs || !(dt > 0.0f) || !std::isfinite(halfAsk))
            reset();
        started_ = true;
        lastMs_ = nowMs;
        refRate_ = 0.0f;
        if (!(dt > 0.0f) || !std::isfinite(halfAsk))
            return ref_;
        low_ = lowSpeedWeight(measuredMean, p);
        // deg/s^2 of wheel yaw -> half-difference RPM/s.
        const float perDps2 = DegToRad * TrackM * 0.5f / metresPerRpm;
        const float up = p.fastRateRpmS + low_ * std::fmax(p.accelUpDps2 * perDps2 - p.fastRateRpmS, 0.0f);
        const float down = p.fastRateRpmS + low_ * std::fmax(p.accelDownDps2 * perDps2 - p.fastRateRpmS, 0.0f);
        float rate = (halfAsk - ref_) / ((p.tauS > 0.0f ? p.tauS : 0.0f) + dt);
        // Growing in its own direction (or from zero) = up; toward zero = down.
        // A reversal runs at "down" until the tick that crosses zero (at most
        // down x dt past it, 1.6 RPM at 5 ms) and at "up" from there. With up
        // = down (at speed) this is leantargets::TurnSmoother exactly.
        const bool growing = rate * ref_ >= 0.0f;
        const float top = growing ? up : down;
        rate = rate > top ? top : (rate < -top ? -top : rate);
        refRate_ = rate;
        ref_ += rate * dt;
        return ref_;
    }

    // Step 2: the wheels. forward: the smoothed forward command, RPM (main.cpp's
    // forward smoother). left/rightMeasured: wheel RPM. gyroLeft/Right: gyro yaw,
    // rad/s, positive LEFT, nan when that VESC has none (gyro_yaw.h yaw()).
    Output wheels(float forward, float leftMeasured, float rightMeasured, float gyroLeft, float gyroRight, float dt,
                  uint32_t nowMs, const Params &p, float metresPerRpm)
    {
        const float measuredMean = 0.5f * (leftMeasured + rightMeasured);
        const float wheelHalf = 0.5f * (leftMeasured - rightMeasured);
        // Measured yaw, as a half difference.
        source_ = distrusted_ ? YawSource::GyroDistrusted : YawSource::Wheels;
        float measuredHalf = wheelHalf;
        if (!distrusted_)
        {
            const bool l = std::isfinite(gyroLeft), r = std::isfinite(gyroRight);
            float yaw = NAN;
            if (l && r && std::fabs(gyroLeft - gyroRight) <= GyroAgreeRadS)
                yaw = 0.5f * (gyroLeft + gyroRight);
            else if (l != r)
                yaw = l ? gyroLeft : gyroRight;
            if (std::isfinite(yaw))
            {
                const float wheelYaw = yawFromHalf(wheelHalf, metresPerRpm);
                // Sign check (GyroSign*): log-only consequence, back to wheels.
                if (std::fabs(wheelYaw) > GyroSignCheckRadS && wheelYaw * yaw < 0.0f)
                {
                    if (!signBad_)
                    {
                        signBad_ = true;
                        signBadSince_ = nowMs;
                    }
                    else if (nowMs - signBadSince_ >= GyroSignCheckMs)
                        distrusted_ = true;
                }
                else
                    signBad_ = false;
                if (!distrusted_)
                {
                    measuredHalf = halfFromYaw(yaw * GyroToWheelYaw, metresPerRpm);
                    source_ = YawSource::Gyro;
                }
            }
        }
        if (distrusted_)
            source_ = YawSource::GyroDistrusted;

        // Feedforward with lead (step 2), low speed only.
        const float ff = ref_ + low_ * p.leadS * refRate_;

        // Yaw feedback (step 3). Active while there is a turn asked or one still
        // going (so a spin is stopped when the ask stops), low speed only.
        const float active = low_ * smooth(std::fabs(ref_) + std::fabs(measuredHalf), 2.0f, 6.0f);
        float fb = 0.0f;
        if (active > 0.0f && dt > 0.0f)
        {
            float e = ref_ - measuredHalf;
            e = std::fabs(e) <= p.fbDeadRpm ? 0.0f : e - (e > 0.0f ? p.fbDeadRpm : -p.fbDeadRpm);
            const float pTerm = p.kp * e;
            // Conditional integration: not while the output is pinned the same way.
            const float trial = integral_ + p.ki * e * dt;
            const float clampedTrial = clampf(trial, p.intMaxRpm);
            const bool pinned = std::fabs(pTerm + integral_) >= p.fbMaxRpm && (pTerm + integral_) * e > 0.0f;
            if (!pinned)
                integral_ = clampedTrial;
            fb = active * clampf(pTerm + integral_, p.fbMaxRpm);
        }
        else
            integral_ = 0.0f;

        float half = ff + fb;

        // Middle feedback (step 4): in a pivot (reference wheels of opposite
        // sign), by how deep into one, low speed only. Depth fades in over
        // LEAN_PIVOT_BALANCE_FADE_RPM like balancePivot, so a slow turn whose
        // inside wheel hovers at zero is not touched.
        const float depth = smooth(std::fabs(ref_) - std::fabs(forward), 0.0f, common::LEAN_PIVOT_BALANCE_FADE_RPM);
        const float middle = low_ * depth * clampf(-p.middleGain * (measuredMean - forward), p.middleMaxRpm);
        const float mean = forward + middle;

        return {mean + half, mean - half, half, ref_, measuredHalf, fb, middle, source_};
    }

    // The reference's rate of change, half-difference RPM/s (for an intent layer
    // that wants to take the chair's own yaw acceleration out of the seat
    // reading: it is known here before the chair moves).
    float referenceRate() const { return refRate_; }
    float reference() const { return ref_; }
    YawSource source() const { return source_; }
    bool gyroDistrusted() const { return distrusted_; }

    void reset()
    {
        ref_ = 0.0f;
        refRate_ = 0.0f;
        integral_ = 0.0f;
        low_ = 1.0f;
    }

private:
    static float clampf(float x, float m) { return x > m ? m : (x < -m ? -m : x); }

    float ref_ = 0.0f;
    float refRate_ = 0.0f;
    float integral_ = 0.0f;
    float low_ = 1.0f;
    uint32_t lastMs_ = 0;
    bool started_ = false;
    bool signBad_ = false;
    uint32_t signBadSince_ = 0;
    bool distrusted_ = false;
    YawSource source_ = YawSource::Wheels;
};
} // namespace yawturn
