#pragma once

// Rider intent estimator (Option D, 2026-12-08 overnight study; design and data in
// docs/tuning-options/OPTION-D-intent.md). Behind ONE switch,
// common::LEAN_INTENT_ESTIMATOR in drive_constants.h, which defaults to OFF; off,
// LeanDriveMode and main.cpp run exactly the code they ran before.
//
// The seat's centre of pressure (CoP) is the rider's intent PLUS their body being
// thrown about by the chair's own motion. Today that is handled by three
// compensation shifts (brake_lean_comp.h: inches per m/s^2 of forward
// deceleration, forward acceleration and sideways acceleration, all through a
// 90 ms low-pass), a reverse curve, a standstill hold and a side-lean forward
// smoother. This estimator replaces those five with one model and one rule:
//
// 1. A model of the rider's upper body: a damped mass on a spring (a pendulum),
//    pushed by the chair's forward acceleration, its sideways acceleration and
//    the change in its turn rate. Its output is the thrown-body part of the CoP,
//    which is subtracted. The SD logs of 2026-12-08 (event averages over 670
//    acceleration jolts and 258 turn-rate jolts, Mason, six rides) show the body
//    answering a jolt over 250-500 ms and still swinging after the jolt is over,
//    about like a 0.6-1 Hz pendulum. Today's compensation follows the
//    acceleration within 90 ms instead, so it adds a lean the body has not made
//    yet at the start of every jolt and misses the swing after it. Nothing
//    compensated the turn-rate part at all.
// 2. A safety rule on what the subtraction may do (limitCorrection): it may
//    reduce a lean, restore a lean the rider is visibly making, or turn the
//    reading into a BRAKE against the chair's current motion. It may never make
//    a drive command out of a rider sitting upright. That is what keeps an
//    over-estimated body (too high a gain, a different rider) from latching the
//    chair into a turn or a run.
// 3. Context: the back lean has its own reach and a straight line (the rider
//    sits against a backrest); a quick back lean while rolling forward is held
//    as a brake through the stop (brake only, never reverse); far over to one
//    side below court speed the forward neutral moves forward with the side lean (posture,
//    not intent); and at standstill a small ask does not start the chair (the
//    standstill hold, now on the intent instead of the wheel targets).
//
// None of this filters the CoP itself: a deliberate change of lean reaches the
// command on the same tick as before. The delay added to a real change of
// intent is 0 ms (the doc has the argument; the 5 ms median-of-3 on the raw
// sensors is unchanged).
//
// Pure logic, no Arduino. Tests: tests/native/lean_intent_test.cpp.
// Replay over SD logs: tools/intent_replay.py (compiles tools/intent_replay.cpp
// against this header).

#include <cmath>
#include <cstdint>

namespace intent
{
// ---- Parameters --------------------------------------------------------------
// One rider's body. Defaults are Mason's, from the 2026-12-08 SD logs unless a
// line says otherwise. A rider file (or the sit-still fit in the doc) would fill
// a Params per rider later. The five body numbers (the three gains, bodyHz and
// bodyDamping) are live settings 135-139 since 2026-12-09 (config/DriveSettings.cpp,
// whose defaults are these), copied in on every tick by LeanDriveMode; the rest
// are compile-time.
struct Params
{
    // Forward axis, inches of CoP per m/s^2 of forward acceleration, at the
    // pendulum's steady state. Braking (negative acceleration) throws the body
    // forward, CoP y up. 0.30: fitted to 670 forward-acceleration jolts (>= 2
    // m/s^2) in LEAN0003/15/18/19/22/24, a pendulum driven by acceleration, best
    // fits 0.28-0.37 (fn 0.6 Hz, damping 0.3-0.7); the auto-comp study's
    // closed-loop fit for Mason's game was 0.20-0.21 and his hand-tuned brake and
    // launch settings 0.2 at 90 ms, which the doc explains as the same body seen
    // through a filter that is too fast.
    float forwardGainInPerMS2 = 0.30f;
    // Sideways, inches of CoP x per m/s^2 of lateral acceleration (speed x turn
    // rate; positive toward the rider's left throws the body right, +x).
    // 0.35: the middle of the auto-comp study's gyro-ride fits for Mason
    // (0.31 on 12/05, 0.38 in the 12/08 game, docs/AUTO-LEAN-COMP.md on branch
    // charles/auto-lean-comp), above today's 0.235 setting and its 0.3 cap,
    // which the safety rule makes unnecessary (see limitCorrection).
    float lateralGainInPerMS2 = 0.35f;
    // Sideways, inches of CoP x per rad/s CHANGE in turn rate (positive turn
    // rate = turning left; the chair spinning up to the left leaves the upper
    // body twisted right, +x). 0.34: fitted to the 61 turn-rate jolts (>= 8
    // rad/s^2) at under 0.4 m/s in the same six logs, where speed x turn rate
    // is near zero, so this term is all there is; the CoP moved +0.7 to +0.9 in
    // over 500 ms after a 1.66 rad/s change, against the rider's lean.
    float yawGainInPerRadS = 0.34f;
    // The pendulum. 0.8 Hz natural frequency, damping 0.5: the best fit of the
    // shape (not the size) of the turn-rate responses at low speed, and inside
    // the 0.6-1.0 Hz range of the forward fits. Rise to the peak takes about
    // 0.4 s. A rider who braces (Mason uses his legs) is stiffer, a rider who
    // cannot (Parker) is likely slower and bigger: per-rider numbers.
    float bodyHz = 0.8f;
    float bodyDamping = 0.5f;
    // How long a held turn rate keeps counting as a "change", seconds: the body
    // twisted by spinning up is pulled back upright by the trunk over this time.
    // 5 s is the edge of the fitted range (the logged response had not decayed
    // by 0.8 s); it only matters in a long steady spin.
    float yawWashoutS = 5.0f;
    // The most the thrown-body prediction ever moves the CoP, inches, each axis.
    // 1.2: above Mason's largest measured throws (about 0.8 in fore-aft at
    // 2.5 m/s^2 on the back-ups in LEAN0022; about 1.0 in sideways in turns at
    // speed) and under a full lean (forward reach about 2 in, side about 1.9).
    float maxThrowIn = 1.2f;
    // The forward acceleration believed, m/s^2: a locked or slipping wheel reads
    // more than the chair does (the 4.0 of brake_lean_comp.h MaxBelievedDecel,
    // same reasoning). Lateral acceleration and turn rate are capped likewise
    // (brake_lean_comp.h MaxBelievedLateral 5.0; 6 rad/s is 344 deg/s, above
    // the hand-spun peaks of 230-265 deg/s).
    float maxBelievedAccel = 4.0f;
    float maxBelievedLateral = 5.0f;
    float maxBelievedYawRate = 6.0f;

    // ---- Back lean --------------------------------------------------------
    // Inches behind neutral for the full back command. 1.0: stopped and leaning
    // back, Mason's CoP sat 0.55-0.76 in behind neutral (LEAN0022 19.1, 24.4,
    // 31.8 s and the rest of that ride); the back reach in force was 1.59 in
    // (the 1.35 of fixes 3 was lost at a power-off and never ridden; session
    // write-up on charles/session-writeup-1208), so the old square law turned
    // his lean into 0.05-0.13 of full. Knob: "still slow to back up".
    float backFullIn = 1.0f;
    // The full back command, as a fraction of full speed. Nothing downstream
    // caps reverse: a logged -0.10 asked for 15 wheel RPM, so -1 is about
    // 150 RPM, 4.8 m/s. 0.35 is 1.7 m/s, the top of the hand-pulled reverse
    // (0.8-1.7 m/s, README-2026-12-08). Mason's 0.55-0.76 in leans then ask for
    // 0.14-0.24 of full, 0.7-1.2 m/s; the hand target is 0.5 m/s within 0.2 s
    // of stopping, and the replay on charles/lean-replay put a straight line at
    // 0.82 m/s at that moment. Knob: "still slow to back up" (raise), "backs up
    // too fast" (lower).
    float backMaxCommand = 0.35f;
    // Straight line below neutral (exponent 1.0). Fixes 5 chose 1.2 to keep
    // the first tenth gentle; here the standstill gate does that job.
    float backExponent = 1.0f;

    // ---- Brake hold (backing up from a roll) --------------------------------
    // While rolling forward faster than this, m/s, a back lean (corrected CoP
    // behind the back dead zone) is a brake and is held through the stop.
    // 0.3 m/s is about 9 wheel RPM, the middle of the stop-band guard's 8-14.
    float holdMinSpeedMS = 0.3f;
    // The deepest back lean is held flat for holdFlatS after it was reached,
    // then relaxes toward the live one with holdTauS. On the LEAN0022 back-ups
    // the gap between the deliberate lean back and the reading coming back down
    // (the body thrown forward by the stop and returning) was 0.3-0.63 s, and the
    // body model only predicted +0.02 to +0.16 in of a throw that read +0.3 to
    // +0.5 in (the wheel-speed acceleration was noisy: the wheels bounced
    // 43 -> 23 -> 38 RPM between rows). 0.6 s flat covers the gap; 0.35 s after
    // that lets go of a rider who sat up within about a second.
    float holdFlatS = 0.6f;
    float holdTauS = 0.35f;
    // A forward reading ends the hold only past this many inches forward of
    // neutral. The unpredicted forward throw on those back-ups read +0.30 to
    // +0.52 in (LEAN0022 18.04 s, 23.26 s); 0.6 is past it, and well short of a
    // real forward lean (Mason rides at +1.0 to +1.4 in).
    float holdReleaseIn = 0.6f;
    // The hold ends at once when the chair is down to this speed, m/s (about 5
    // wheel RPM, the VESC's dead band); from there reverse comes only from the
    // live lean. So the hold can only ever slow a forward-rolling chair.
    float holdEndSpeedMS = 0.15f;
    // ...or after this long, seconds: the slowest stops logged from 1.5 m/s took
    // 1.4-2.1 s, and the hold should be long gone by then.
    float holdMaxS = 1.5f;

    // ---- Far side lean -------------------------------------------------------
    // Far over to one side the CoP also sits forward of neutral, and wanders:
    // slow (< 0.4 m/s) rows 1.5-3 in into a side lean read y +0.15 to +0.6 in
    // (median) and +0.6 to +1.25 in (90th percentile), against the 0.25 in
    // forward dead zone (LEAN0015/18/19/22/24; chair motion explained 1-5% of
    // it). That is posture: the forward neutral moves forward with the side
    // lean. So the forward neutral (dead zone AND full lean together) is shifted
    // forward by sideSlope inches per inch of side lean beyond sideStartIn, up to
    // sideMaxExtraIn. Shifting, not widening: a wider dead zone with the full
    // lean where it was makes the curve steeper past the edge, and in replay that
    // made the forward jumps worse (48 a minute against 20), where the shift took
    // them from 20 to 6 a minute over 104 s of far side leans (tools/intent_replay.py).
    // In full up to sideSlowMS, fading out by sideFastMS: carving at court
    // speed riders lean diagonally forward on purpose (median +1.2 in at 1.5-3 in
    // side lean when moving), and that should still drive. 1.0 m/s because the
    // chair's own forward command carries a "pivot" to 1-1.6 m/s within a
    // second (LEAN0018 29.4-30.3 s), and the hand-spun 180s from a roll covered
    // 0.5-1.6 m where the chair carved 1.4-8.6 m (README-2026-12-08).
    float sideStartIn = 1.0f;
    float sideSlope = 0.35f;     // at 2.5 in of side lean: +0.53 in (between the slow rows' median and p90)
    float sideMaxExtraIn = 0.8f; // the most it moves the forward neutral, inches
    float sideSlowMS = 1.0f;
    float sideFastMS = 2.5f;

    // ---- Standstill -------------------------------------------------------
    // The chair counts as still after this long with both wheels under
    // stillRpm (the standstill hold's 300 ms and 3 RPM, drive_constants.h
    // STANDSTILL_*). Still, a forward/back ask under startSpeed and a turn under
    // startTurn give nothing. 0.10 forward: setting 134's default; in the game 34
    // of 61 asks from rest that went nowhere peaked under 10% of full and none of
    // 37 real starts did. 0.30 turn: the same 10% on the wheels after the
    // stopped turn authority (0.45) and the reference knob (0.75), 0.10 / 0.34.
    // Knob: "moves when I shoot".
    // Back asks get their own threshold, 0.105 of full: 0.30 of the back line's
    // span, about 0.48 in behind neutral. In the game (LEAN0003) and LEAN0019/24, the
    // back leans the old 10% gate stopped were of two kinds: held 1.1-3.2 s at
    // 0.64-0.94 in with the chair creeping back (seven: real back-up attempts the
    // old square law answered with 0.05-0.10), and brief, 0.1-0.7 s at 0.43-0.60
    // in (five: body movement, or a change of mind). 0.48 in lets all seven through
    // the moment they pass 0.48 in and stops three of the five.
    uint32_t stillMs = 300;
    float stillRpm = 3.0f;
    float startSpeed = 0.10f;
    float startBack = 0.105f;
    float startTurn = 0.30f;
};

// The safety rule's fades, not per rider. The subtraction may brake against the
// chair's motion in full from fullMotion, not at all at or below startMotion, a
// straight ramp between (forward m/s: 0.2/0.5, brake_lean_comp.h
// FadeStartMS/FadeFullMS; turn rate rad/s: 0.2/0.6, 11 and 34 deg/s, below
// every logged pivot, 100-265 deg/s).
constexpr float ForwardMotionStart = 0.2f, ForwardMotionFull = 0.5f;
constexpr float YawMotionStart = 0.2f, YawMotionFull = 0.6f;

// The chair's motion, from main.cpp each tick.
struct Motion
{
    bool valid = false;       // fresh wheel speeds (brakecomp::Compensator::valid)
    float speedMS = 0.0f;     // mean wheel speed, m/s, forward positive
    float accelMS2 = 0.0f;    // filtered forward acceleration, m/s^2 (Compensator::accel)
    float yawRate = 0.0f;     // rad/s, positive = turning left (gyro_yaw.h, else wheels)
    float maxWheelRpm = 0.0f; // the faster wheel's |RPM|, for "still"
};

// A pendulum with unit gain at rest: x'' = w^2 (u - x) - 2 z w x'.
struct Pendulum
{
    float x = 0.0f, v = 0.0f;
    void reset() { x = v = 0.0f; }
    float step(float u, float dt, float hz, float damping)
    {
        const float w = 6.2831853f * hz;
        // Semi-implicit Euler: stable for w*dt well under 2 (0.8 Hz at 5 ms is
        // 0.025; at the 20 ms of a replay it is 0.1).
        v += dt * (w * w * (u - x) - 2.0f * damping * w * v);
        x += dt * v;
        return x;
    }
};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float ramp(float v, float start, float full)
{
    return v <= start ? 0.0f : (v >= full ? 1.0f : (v - start) / (full - start));
}

// The safety rule (see the top of the file), one axis. measured and corrected
// are the CoP offsets from neutral before and after taking off the predicted
// thrown body, inches, positive = the direction a positive command drives
// (forward; right). motion is the chair's motion on that axis in the same sense
// (forward speed; for the turn, MINUS the turn rate, so positive = turning
// right) and fade 0..1 how much of it counts (ramp above). dead is the axis's
// dead zone, inches.
//  - Toward zero from the measured lean: always allowed (it only asks for less).
//  - Further out on the measured side (restoring a lean the body hid): only as
//    far as the rider is visibly leaning that way, fading in from the dead zone
//    to twice the dead zone; an upright rider gets nothing.
//  - Past zero to the other side: only against the chair's motion (a brake),
//    scaled by fade; with the chair still, nothing.
// Any of these that is ALSO against the motion (a brake) is let through in full
// with the fade; braking is the direction that ends the motion.
inline float limitCorrection(float measured, float corrected, float motion, float fade, float dead)
{
    const bool crossed = (measured >= 0.0f) != (corrected >= 0.0f) && corrected != 0.0f;
    const bool opposesMotion = (corrected > 0.0f && motion < 0.0f) || (corrected < 0.0f && motion > 0.0f);
    if (crossed)
    {
        // Past neutral: a brake only, and only as much as the motion counts.
        return opposesMotion ? corrected * fade : 0.0f;
    }
    if (std::fabs(corrected) <= std::fabs(measured))
        return corrected; // toward zero
    // Further out on the measured side.
    const float extra = corrected - measured;
    const float visible = dead > 0.0f ? clampf((std::fabs(measured) - dead) / dead, 0.0f, 1.0f) : 1.0f;
    const float brake = opposesMotion ? fade : 0.0f;
    return measured + extra * (visible > brake ? visible : brake);
}

enum class State : uint8_t
{
    Still = 0,   // stopped and nothing asked yet
    Drive = 1,   // the ordinary case
    Hold = 2,    // a back lean while rolling forward, held as a brake
};

class Estimator
{
public:
    Params params;

    void reset()
    {
        fwd_.reset();
        lat_.reset();
        yaw_.reset();
        yawSlow_ = 0.0f;
        yawSeeded_ = false;
        state_ = State::Still;
        held_ = 0.0f;
        holdS_ = flatS_ = 0.0f;
        stillForMs_ = 0;
        throwX_ = throwY_ = 0.0f;
        corrX_ = corrY_ = 0.0f;
    }

    // Step 1, every LEAN tick: predict the thrown body from the chair's motion
    // and return the corrected CoP offsets (inches from neutral, x right, y
    // forward) through the safety rule. dx, dy: as measured. deadX, deadY: the
    // axes' dead zones, inches. With motion invalid the prediction is reset to
    // zero and the measured offsets come back untouched.
    void correct(float dt, float dx, float dy, const Motion &m, float deadX, float deadY, float &outX, float &outY)
    {
        if (!m.valid || !(dt > 0.0f))
        {
            fwd_.reset();
            lat_.reset();
            yaw_.reset();
            yawSeeded_ = false;
            throwX_ = throwY_ = 0.0f;
            corrX_ = outX = dx;
            corrY_ = outY = dy;
            return;
        }
        const Params &p = params;
        const float accel = clampf(m.accelMS2, -p.maxBelievedAccel, p.maxBelievedAccel);
        const float yawRate = clampf(m.yawRate, -p.maxBelievedYawRate, p.maxBelievedYawRate);
        const float lateral = clampf(m.speedMS * yawRate, -p.maxBelievedLateral, p.maxBelievedLateral);
        if (!yawSeeded_)
        {
            yawSlow_ = yawRate;
            yawSeeded_ = true;
        }
        yawSlow_ += dt / (p.yawWashoutS + dt) * (yawRate - yawSlow_);
        // Forward: braking (accel < 0) throws the body forward, y up.
        throwY_ = clampf(p.forwardGainInPerMS2 * fwd_.step(-accel, dt, p.bodyHz, p.bodyDamping), -p.maxThrowIn,
                         p.maxThrowIn);
        // Sideways: lateral acceleration toward the left (positive) and spinning
        // up to the left (turn rate rising) both throw the body right, +x.
        throwX_ = clampf(p.lateralGainInPerMS2 * lat_.step(lateral, dt, p.bodyHz, p.bodyDamping) +
                             p.yawGainInPerRadS * yaw_.step(yawRate - yawSlow_, dt, p.bodyHz, p.bodyDamping),
                         -p.maxThrowIn, p.maxThrowIn);
        const float fadeY = ramp(std::fabs(m.speedMS), ForwardMotionStart, ForwardMotionFull);
        const float fadeX = ramp(std::fabs(yawRate), YawMotionStart, YawMotionFull);
        corrY_ = outY = limitCorrection(dy, dy - throwY_, m.speedMS, fadeY, deadY);
        corrX_ = outX = limitCorrection(dx, dx - throwX_, -yawRate, fadeX, deadX);
    }

    // Step 2: the brake hold on the corrected forward offset. backDead is the
    // back dead zone, inches (positive). Returns the forward offset to steer
    // from. The state machine for Hold/Drive lives here; Still is in gate().
    float holdBack(float dt, float y, float backDead, const Motion &m)
    {
        const Params &p = params;
        const float v = m.valid ? m.speedMS : 0.0f;
        if (state_ == State::Hold)
        {
            holdS_ += dt;
            flatS_ += dt;
            if (flatS_ > p.holdFlatS)
                held_ += dt / (p.holdTauS + dt) * (0.0f - held_);
            if (y < held_)
            {
                held_ = y;
                flatS_ = 0.0f;
            }
            // Ends: chair down to a crawl or no longer rolling forward, a
            // deliberate forward lean, or the time limit.
            if (v <= p.holdEndSpeedMS || y > p.holdReleaseIn || holdS_ >= p.holdMaxS)
            {
                state_ = State::Drive;
                held_ = 0.0f;
                return y;
            }
            return y < held_ ? y : held_;
        }
        if (state_ != State::Still && v > p.holdMinSpeedMS && y < -backDead)
        {
            state_ = State::Hold;
            holdS_ = flatS_ = 0.0f;
            held_ = y;
        }
        return y;
    }

    // How far forward the forward neutral moves, inches, for a corrected side
    // lean x (inches) at forward speed v (m/s). 0 below sideStartIn of side lean
    // and above sideFastMS.
    float sideForwardShift(float x, float v) const
    {
        const Params &p = params;
        const float over = std::fabs(x) - p.sideStartIn;
        if (!(over > 0.0f))
            return 0.0f;
        const float slow = 1.0f - ramp(std::fabs(v), p.sideSlowMS, p.sideFastMS);
        const float extra = over * p.sideSlope;
        return (extra < p.sideMaxExtraIn ? extra : p.sideMaxExtraIn) * slow;
    }

    // Shape a back command: undo the forward curve's exponent, apply the back
    // reach and exponent. axisSpeed is the axisLean output for y behind neutral
    // with the CONFIGURED back reach (negative); backOffset the inches behind the
    // dead zone's edge it came from (positive). Kept separate so LeanDriveMode can
    // build the back command straight from inches.
    float backCommand(float inchesBehindDead, float backDead) const
    {
        const Params &p = params;
        const float span = p.backFullIn - backDead;
        if (!(inchesBehindDead > 0.0f) || !(span > 0.0f))
            return 0.0f;
        const float f = clampf(inchesBehindDead / span, 0.0f, 1.0f);
        return -p.backMaxCommand * (p.backExponent == 1.0f ? f : std::pow(f, p.backExponent));
    }

    // Step 3, after shaping: the standstill gate. speed and turn are the shaped
    // commands (-1..1); returns them, or zero while the chair is still and the
    // ask is under the start thresholds. dtMs is the tick in milliseconds.
    void gate(float &speed, float &turn, uint32_t dtMs, const Motion &m)
    {
        const Params &p = params;
        const bool wheelsStill = !m.valid || m.maxWheelRpm <= p.stillRpm;
        stillForMs_ = wheelsStill ? (stillForMs_ + dtMs > 60000u ? 60000u : stillForMs_ + dtMs) : 0u;
        const bool asking = speed >= p.startSpeed || -speed >= p.startBack || std::fabs(turn) >= p.startTurn;
        if (state_ == State::Still)
        {
            if (asking)
            {
                state_ = State::Drive; // a deliberate ask: go, on this tick
                stillForMs_ = 0;
                return;
            }
            speed = turn = 0.0f;
            return;
        }
        // Back to Still once the wheels have been still long enough and the ask
        // is under half the thresholds (hysteresis: a rider holding an ask that
        // just failed to roll the chair is not cut off mid-ask).
        const bool small = std::fabs(speed) < 0.5f * p.startSpeed && std::fabs(turn) < 0.5f * p.startTurn;
        if (state_ == State::Drive && stillForMs_ >= p.stillMs && small)
        {
            state_ = State::Still;
            speed = turn = 0.0f;
        }
    }

    State state() const { return state_; }
    float throwX() const { return throwX_; } // predicted thrown body, inches (+ = right)
    float throwY() const { return throwY_; } // predicted thrown body, inches (+ = forward)
    float correctedX() const { return corrX_; }
    float correctedY() const { return corrY_; }
    float held() const { return held_; } // the held back offset, inches (<= 0), in Hold

private:
    Pendulum fwd_, lat_, yaw_;
    float yawSlow_ = 0.0f;
    bool yawSeeded_ = false;
    State state_ = State::Still;
    float held_ = 0.0f, holdS_ = 0.0f, flatS_ = 0.0f;
    uint32_t stillForMs_ = 0;
    float throwX_ = 0.0f, throwY_ = 0.0f, corrX_ = 0.0f, corrY_ = 0.0f;
};
} // namespace intent
