#pragma once

// Option B, 2026-12-08 (docs/tuning-options/OPTION-B-torque.md): the Teensy
// closes the wheel speed loop itself and sends each VESC a motor CURRENT
// (CAN SET_CURRENT), instead of an RPM setpoint for the VESC's own speed loop.
//
// Why: around zero the RPM chain is poor in ways current control is not.
//  - Speed mode forces duty 0 (a short) for any setpoint under s_pid_min_erpm
//    (mcpwm_foc.c "Brake when set ERPM is below min ERPM"); at speed that short
//    tripped ABS_OVER_CURRENT on 2026-11-22, so the stop-band guard forbids
//    near-zero and reversed setpoints while a wheel rolls.
//  - The guard's hold brake uses brake-current mode, which gets its current by
//    shorting the motor (mcpwm_foc.c CONTROL_MODE_CURRENT_BRAKE), so it fades
//    with speed: about 1.27 A per wheel RPM is all a short can give.
//  - A current command is regulated by the VESC's FOC current loop at any speed
//    and either sign (control_duty stays false in CONTROL_MODE_CURRENT): no dead
//    band, no forbidden zone, no fade. The VESC still applies its own motor
//    limits (l_current_max 32.68 A driving, l_current_min -24 A braking) and the
//    battery regen limit (l_in_current_min through mod_q), mcpwm_foc.c 3655-3671.
//
// The law, per tick (200 Hz), in the chair's two natural modes, MEAN (forward,
// (L+R)/2) and DIFF (turn, (L-R)/2), because the chair responds to them with
// very different gains (fitted from the 2026-12-08 SD logs, see Tuning):
//   1. Speed observer: predicts each mode's speed from the current it was sent
//      (the one thing the Teensy knows exactly), corrected by each new STATUS_1
//      frame (50 Hz, 0-20 ms old, about 3 RPM of noise per frame below 25 RPM).
//      Each innovation is compared with the estimate from when the frame was
//      measured, and clamped (one-frame dropouts to 0 RPM are in the logs).
//   2. Feed-forward from the reference's own acceleration (mass x accel) plus
//      Coulomb drag in the reference's direction: this does most of the work.
//   3. PI on (reference - estimate) for what the model gets wrong (rider mass,
//      slope, the left drivetrain's extra drag). Conditional integration and a
//      small integrator clamp.
//   4. Allocation to the wheels with turn priority, each wheel inside its
//      driving / braking / regen limits; a current slew limit; no drive current
//      past the reference + OverspeedRpm.
//   5. Standstill: once both references and both wheels are still, Mode::Park
//      hands the wheels back to the RPM path (setpoint 0 -> the VESC's duty-0
//      short, exactly today's standstill behaviour).
//   6. Status frames stale: Mode::Hold keeps feed-forward + frozen integrator
//      and ramps the current down; lost: Mode::Fallback hands back to the RPM
//      path (today's behaviour on lost frames). Recovery re-enters cleanly.
// Log-only monitors (house rule: new checks never disarm or stop): a wheel
// whose speed keeps going the opposite way to a large current (sign-suspect),
// and a mode whose error keeps growing while saturated (diverge).
//
// Signs: wheel RPM and currents are forward-positive on BOTH wheels, as for the
// RPM setpoints (vesc_can.h): the right VESC's m_invert_direction = 1 applies to
// current commands and to its reported ERPM alike (mc_interface.c), the same
// convention ASSIST mode already uses with vescSetCurrent.
//
// Pure logic, no Arduino. Tests and the closed-loop model:
// tests/native/torque_loop_test.cpp, tests/native/chair_plant.h.

#include <cmath>
#include <cstdint>

namespace torque
{
struct Tuning
{
    // ---- Plant, fitted 2026-12-08 from LEAN0015/18/19/22/24 (Mason riding,
    // straight rows for MEAN, pivot rows for DIFF; least squares of the wheel
    // acceleration over +-2 rows against the torque-signed motor current,
    // motorX * sign(rpmX), which is how the VESC reports it: power-signed).
    // MEAN: 0.95 RPM/s per amp of (IL + IR), i.e. 1.9 per amp of mean current
    // (0.75-1.08 across files). Physics check: Kt 1.5 x 4 pole pairs x 0.0177 Wb
    // = 0.106 Nm/A x 14.55 / 0.302 m wheel radius = 5.1 N/A per wheel, so 1.9
    // RPM/s/A means about 168 kg moving, chair plus Mason. Brian is heavier: the
    // observer and PI absorb that; the feed-forward then under-delivers a bit.
    float kMean = 1.9f;
    // DIFF: 6.8 RPM/s per amp of half-difference current (6.75-7.05 across files):
    // turning on the spot is about 3.6x lighter than moving the chair.
    float kDiff = 6.8f;
    // Coulomb drag, as amps of current that just hold a steady speed: MEAN about
    // 5 RPM/s (fit -3.8 to -7.1) / 1.9 = 2.6 A; DIFF 27 RPM/s (24-30, caster scrub
    // in a pivot) / 6.8 = 4.0 A.
    float dragMeanA = 2.6f;
    float dragDiffA = 4.0f;
    // Below this many RPM the drag feed-forward fades in linearly (a Coulomb
    // term switching sign at exactly 0 would itself chatter).
    float dragFadeRpm = 3.0f;

    // ---- Feed-forward: the fraction of (accel / k + drag) sent. 1 = trust the
    // fit. Lower if the first rides feel grabby with no overshoot in the log.
    float ffGain = 1.0f;
    // Low-pass on the reference's acceleration (s): the reference moves in
    // 5 ms steps; 0.03 s smooths the smoother's jerk-limited corners only.
    float ffFilterS = 0.03f;

    // ---- PI. Kp sets the loop's response to error: Kp x k = closed-loop rate.
    // MEAN 2.5 A/RPM -> 4.75 rad/s (about 0.2 s). Bounded by noise: the
    // observer leaves about 0.8 RPM of noise on the mean below 25 RPM, x 2.5 =
    // 2 A of current noise, under the cogging the riders already feel. (The
    // VESC's own loop runs 1.14 A/RPM at s_pid_kp 0.012: kp x 58.18 ERPM/RPM /
    // 20 x 32.68 A.)
    float kpMean = 2.5f;
    // Ki = Kp x 1.2/s: the integrator's corner a quarter of the loop rate.
    float kiMean = 3.0f;
    // DIFF 1.2 A/RPM -> 8.2 rad/s (about 0.12 s): the turn plant is lighter, so
    // the same noise budget buys a faster loop.
    float kpDiff = 1.2f;
    float kiDiff = 2.4f;
    // Integrator clamp per mode, A. 6 A is twice the drag: enough for drag
    // error, a court's slope and the left drivetrain's extra pull (it drew 84%
    // more current than the right on 2026-12-08), small enough that a wound-up
    // integrator alone can never push harder than 6 x 1.9 = 11 RPM/s (0.36 m/s2).
    float intMaxA = 6.0f;

    // ---- Observer
    // Fraction of each new frame's innovation taken: 0.25 per 20 ms frame is a
    // 0.07 s correction time constant, and passes sqrt(0.25 / 1.75) = 38% of
    // the frame noise.
    float obsGain = 0.25f;
    // Innovations are clamped to this (RPM per frame). The logs have one-frame
    // dropouts to about 0 RPM with 20+ A spikes (LEAN0022 20.15 s, left: -11.1,
    // -0.8, -8.5); 1-4% of frames below 25 RPM. A real wheel cannot change more
    // than about 40 A x 6.8 RPM/s/A x 20 ms = 5.4 RPM in a frame; 8 leaves room.
    float glitchRpm = 8.0f;

    // ---- Limits (per wheel, amps). The VESCs enforce their own limits anyway;
    // these keep the Teensy's limit the one that bites, so the integrators know.
    // Bring-up values; the end values are the VESC's l_current_max 32.68 and
    // l_current_min -24 (docs/tuning-options/OPTION-B-torque.md "Bring-up").
    // Drive 20 A for the first rides (the VESC allows 32.68); braking 24 A from
    // the start: today's hold and reverse brakes already send 24 A of brake
    // current routinely (drive_constants.h STOP_GUARD_BRAKE_MAX_A), so 24 A of
    // braking is nothing new for the drivetrain or the rider.
    float driveMaxA = 20.0f;
    float brakeMaxA = 24.0f;
    // Battery regen per side (the regen setting, 7.5 A, fixed). A braking
    // current I at wheel RPM v puts about I x 0.84 x 0.00382 x |v| into the pack
    // (2026-12-08 fit: duty = 0.00382 x RPM at 53 V; battery = 0.84 x motor x
    // duty while braking). So the braking cap is regenA / (0.84 x 0.00382 x |v|),
    // x 0.9 so the VESC's own truncation stays just out of reach. It only binds
    // above about 2337 / 24 = 97 RPM (3.1 m/s) at 24 A.
    float regenA = 7.5f;
    float regenAPerRpmPerA = 0.84f * 0.00382f;
    float regenMargin = 0.9f;
    // Current slew per wheel, A/s. 400 A/s = 2 A per 5 ms tick: 0 -> 24 A in
    // 60 ms. It keeps FOC current overshoot far from l_abs_current_max (49 A)
    // and bounds jerk to 400 x 1.9 RPM/s/A x 0.0319 = 24 m/s3 on the mean.
    float slewAps = 400.0f;
    // No drive current (only braking) once a wheel is this far past its own
    // reference in the same direction: the loop cannot push a wheel away.
    float overspeedRpm = 10.0f;

    // ---- Standstill park
    float parkRefRpm = 0.5f;  // |reference| under this on both wheels...
    float parkRpm = 2.0f;     // ...and |estimate| under this (0.06 m/s)...
    uint32_t parkMs = 200;    // ...for this long -> Mode::Park
    // Parked, a wheel measured faster than this takes the loop out of Park even
    // with no ask (pushed, or LEAN entered while rolling): it is then braked to
    // a stop by current. 8 RPM is the stop guard's floor: today's RPM path would
    // itself start guarding a wheel near there (ENGAGE 14).
    float parkExitRpm = 8.0f;
    // ---- Status frame age (STATUS_1 at 50 Hz: 0-20 ms normally, up to 62 ms
    // a few times per thousand rows in the 2026-12-08 logs).
    uint32_t staleMs = 70;    // older -> Mode::Hold (no feedback)
    uint32_t lostMs = 150;    // older -> Mode::Fallback (RPM path, as today)
    uint32_t recoverMs = 100; // fresh this long before leaving Fallback

    // ---- VESC shortfall: a wheel whose reported current (torque-signed) stays
    // under shortfallFraction of what it was sent, with at least shortfallMinA
    // sent, for shortfallFrames new frames (3 = 60 ms) is being limited by the
    // VESC. 2026-12-08 19:27:08 and 21:20:18: the bus swung 41-58 V, which puts
    // it past l_battery_regen_cut_start 55 V / l_battery_cut_start 48 V (VESC
    // config): the VESC cuts our current there. Slew (2 A per tick) means the
    // ask a frame ago can differ from now by 8 A, so only a large shortfall counts.
    float shortfallMinA = 4.0f;
    float shortfallFraction = 0.5f;
    uint8_t shortfallFrames = 3;

    // ---- Log-only monitors
    // A wheel pushed with a mean current above signSuspectA over a window,
    // moving the other way (faster than signSuspectMinRpm) and speeding up that
    // way by more than signSuspectRpmS, signWindows windows in a row: one event.
    // 8 A is at least 15 RPM/s (1.9 x 8) of push on the chair. 15 RPM/s of
    // growth is 1.5 RPM per 100 ms window: above the window's noise once the
    // wheel is past 5 RPM (frames then carry 1-3 RPM, averaged by the PLL).
    float signSuspectA = 8.0f;
    float signSuspectMinRpm = 5.0f;
    float signSuspectRpmS = 15.0f;
    uint32_t signWindowMs = 100;
    uint8_t signWindows = 2;
    float divergeRpm = 25.0f;       // |error| above this, saturated, still growing...
    uint32_t divergeMs = 300;       // ...for this long: one event
};

// Wheels off the ground (bench): each wheel is free and light. 12/01 bench
// (logs/live/2026-12-01-182337.csv, VESC speed loop): 0 -> 60 RPM in 160 ms,
// ramp-limited, 1.4-1.9 A to hold 60 RPM. A 24 in wheel and tyre (about
// 0.25 kg m2) plus the rotor through 14.55:1 take about 50 RPM/s per amp; the
// sign check (torque_bench.h) measures it before anything closes the loop. With
// the chair's gains on that plant the loop would run 26x too fast and ring, so
// the bench uses its own: the same 6 rad/s target, Kp = 6 / 50.
inline Tuning benchTuning()
{
    Tuning t;
    t.kMean = t.kDiff = 50.0f;
    t.dragMeanA = t.dragDiffA = 1.5f;
    t.kpMean = t.kpDiff = 0.12f;
    t.kiMean = t.kiDiff = 0.18f;
    t.intMaxA = 3.0f;
    t.driveMaxA = t.brakeMaxA = 8.0f;
    t.glitchRpm = 30.0f; // a free wheel really can change 20+ RPM in a frame
    return t;
}

enum class Mode : uint8_t
{
    Torque,  // send ampsL/ampsR with vescSetCurrent
    Park,    // both still: the caller runs today's RPM path (0 -> VESC short)
    Hold,    // frames stale: still Torque output, feed-forward only, ramping down
    Fallback // frames lost: the caller runs today's RPM path
};

inline const char *modeName(Mode m)
{
    switch (m)
    {
    case Mode::Torque: return "torque";
    case Mode::Park: return "park";
    case Mode::Hold: return "hold";
    case Mode::Fallback: return "fallback";
    }
    return "?";
}

struct Inputs
{
    float dt = 0.005f;                // s since the last tick
    uint32_t nowMs = 0;
    float ref[2] = {0, 0};            // reference wheel RPM, L/R (what the RPM path would send before its guard)
    float meas[2] = {0, 0};           // latest STATUS_1 wheel RPM
    uint32_t age[2] = {1000, 1000};   // ms since that frame
    uint32_t frames[2] = {0, 0};      // STATUS_1 frames received (a change = a new frame)
    float motorA[2] = {0, 0};         // latest reported motor current (power-signed, as the VESC reports it)
};

struct Output
{
    Mode mode = Mode::Park;
    float amps[2] = {0, 0}; // torque-signed, forward positive; valid when torque() is true
    bool torque() const { return mode == Mode::Torque || mode == Mode::Hold; }
};

class Loop
{
public:
    explicit Loop(const Tuning &t = Tuning()) : t_(t) {}
    void setTuning(const Tuning &t) { t_ = t; }
    const Tuning &tuning() const { return t_; }

    Output update(const Inputs &in)
    {
        Output out;
        const float dt = in.dt > 0.0f && in.dt < 0.1f ? in.dt : 0.005f;
        const uint32_t worstAge = in.age[0] > in.age[1] ? in.age[0] : in.age[1];
        const bool finite = std::isfinite(in.ref[0]) && std::isfinite(in.ref[1]) && std::isfinite(in.meas[0]) &&
                            std::isfinite(in.meas[1]);

        // ---- Lost frames: hand back to the RPM path until both are fresh again.
        if (!finite || worstAge > t_.lostMs || in.frames[0] == 0 || in.frames[1] == 0)
        {
            if (mode_ != Mode::Fallback)
                ++fallbacks_;
            mode_ = Mode::Fallback;
            freshSince_ = in.nowMs;
            remember(in);
            out.mode = mode_;
            return out;
        }
        if (mode_ == Mode::Fallback)
        {
            if (worstAge > t_.staleMs || in.nowMs - freshSince_ < t_.recoverMs)
            {
                remember(in);
                out.mode = mode_;
                return out;
            }
            enter(in, Mode::Torque);
        }

        // ---- Park: both references and both wheels still for parkMs.
        const bool refStill = std::fabs(in.ref[0]) < t_.parkRefRpm && std::fabs(in.ref[1]) < t_.parkRefRpm;
        if (mode_ == Mode::Park)
        {
            const bool rolling = std::fabs(in.meas[0]) > t_.parkExitRpm || std::fabs(in.meas[1]) > t_.parkExitRpm;
            if (refStill && !rolling)
            {
                remember(in);
                out.mode = mode_;
                return out;
            }
            enter(in, Mode::Torque); // the VESC was shorting a still wheel: about 0 A, a clean start
        }

        // ---- Is the VESC delivering what was asked? (bus voltage out of range, a
        // regen cut, a thermal limit: the VESC truncates our current and says so
        // only in its reported current). While it falls short, the integrators
        // hold, the observer predicts with what it delivers, and the slew restarts
        // from that, so the current comes back at the slew rate, not as a step.
        shortfall(in);
        // ---- Observer: predict with what was applied last tick, correct with new frames.
        predict(dt);
        for (int w = 0; w < 2; ++w)
            if (in.frames[w] != lastFrames_[w])
                correct(w, in.meas[w], in.age[w]);
        lastFrames_[0] = in.frames[0];
        lastFrames_[1] = in.frames[1];
        pushHistory();

        const bool stale = worstAge > t_.staleMs;
        mode_ = stale ? Mode::Hold : Mode::Torque;

        // ---- Reference in modes, and its filtered acceleration for the feed-forward.
        const float refM = 0.5f * (in.ref[0] + in.ref[1]);
        const float refD = 0.5f * (in.ref[0] - in.ref[1]);
        const float alpha = dt / (t_.ffFilterS + dt);
        if (haveRef_)
        {
            accM_ += alpha * ((refM - lastRefM_) / dt - accM_);
            accD_ += alpha * ((refD - lastRefD_) / dt - accD_);
        }
        haveRef_ = true;
        lastRefM_ = refM;
        lastRefD_ = refD;

        const float ffM = t_.ffGain * (accM_ / t_.kMean + t_.dragMeanA * fade(refM));
        const float ffD = t_.ffGain * (accD_ / t_.kDiff + t_.dragDiffA * fade(refD));
        const float errM = refM - estM_;
        const float errD = refD - estD_;
        const float pM = stale ? 0.0f : t_.kpMean * errM;
        const float pD = stale ? 0.0f : t_.kpDiff * errD;
        const float wantM = ffM + pM + intM_;
        const float wantD = ffD + pD + intD_;

        // ---- Per-wheel limits [lo, hi], then allocation with turn priority.
        float lo[2], hi[2];
        for (int w = 0; w < 2; ++w)
            limits(w, in.ref[w], lo[w], hi[w]);
        // Stale: the magnitude allowed ramps down at the slew rate from where it was.
        if (stale)
        {
            holdCap_ = holdCap_ - t_.slewAps * dt;
            if (holdCap_ < 0.0f)
                holdCap_ = 0.0f;
            for (int w = 0; w < 2; ++w)
            {
                lo[w] = lo[w] > -holdCap_ ? lo[w] : -holdCap_;
                hi[w] = hi[w] < holdCap_ ? hi[w] : holdCap_;
            }
        }
        // DIFF first: the largest |d| for which some mean fits both wheels.
        const float dMin = 0.5f * (lo[0] - hi[1]);
        const float dMax = 0.5f * (hi[0] - lo[1]);
        const float d = clamp(wantD, dMin, dMax);
        const float mMin = fmaxf(lo[0] - d, lo[1] + d);
        const float mMax = fminf(hi[0] - d, hi[1] + d);
        const float m = mMin <= mMax ? clamp(wantM, mMin, mMax) : 0.5f * (mMin + mMax);
        float amps[2] = {m + d, m - d};
        // What each wheel is asked for before the slew: the shortfall check
        // compares the VESC's delivery with this, not with the slewed output
        // (which restarts from the delivery while limited).
        asked_[0] = amps[0];
        asked_[1] = amps[1];

        // ---- Slew, then the limits again (they move with speed).
        const float step = t_.slewAps * dt;
        for (int w = 0; w < 2; ++w)
        {
            amps[w] = clamp(amps[w], last_[w] - step, last_[w] + step);
            amps[w] = clamp(amps[w], lo[w], hi[w]);
            if (!std::isfinite(amps[w]))
                amps[w] = 0.0f;
        }
        const float gotM = 0.5f * (amps[0] + amps[1]);
        const float gotD = 0.5f * (amps[0] - amps[1]);

        // ---- Integrators: only when not stale, and not while the output is
        // held short of what was wanted in the direction the error pushes.
        if (!stale && !limited_)
        {
            if (!(errM * (wantM - gotM) > 0.0f && std::fabs(wantM - gotM) > 0.05f))
                intM_ = clamp(intM_ + t_.kiMean * errM * dt, -t_.intMaxA, t_.intMaxA);
            if (!(errD * (wantD - gotD) > 0.0f && std::fabs(wantD - gotD) > 0.05f))
                intD_ = clamp(intD_ + t_.kiDiff * errD * dt, -t_.intMaxA, t_.intMaxA);
            // The stale ramp starts from wherever the current is when frames stop.
            holdCap_ = fmaxf(std::fabs(amps[0]), std::fabs(amps[1]));
        }
        satM_ = std::fabs(wantM - gotM) > 0.5f;
        satD_ = std::fabs(wantD - gotD) > 0.5f;

        monitors(in, errM, errD, amps);

        last_[0] = amps[0];
        last_[1] = amps[1];
        sentM_ = gotM;
        sentD_ = gotD;
        if (limited_)
        {
            // Predict with, and slew from, what the VESC is actually giving.
            for (int w = 0; w < 2; ++w)
                if (short_[w])
                    last_[w] = delivered_[w];
            sentM_ = 0.5f * (last_[0] + last_[1]);
            sentD_ = 0.5f * (last_[0] - last_[1]);
        }

        // ---- Park entry (checked after this tick's output, so it is never abrupt:
        // with both wheels still and both references at 0 the currents are small).
        // The estimate, not the raw frames: those carry about 3 RPM of noise at low speed.
        const bool wheelsStill = std::fabs(estM_ + estD_) < t_.parkRpm && std::fabs(estM_ - estD_) < t_.parkRpm;
        if (refStill && wheelsStill && !stale)
        {
            if (!stillSince_)
                stillSince_ = in.nowMs ? in.nowMs : 1;
            else if (in.nowMs - stillSince_ >= t_.parkMs)
            {
                mode_ = Mode::Park;
                ++parks_;
            }
        }
        else
            stillSince_ = 0;

        out.mode = mode_ == Mode::Park ? Mode::Torque : mode_; // this tick's currents still go out
        out.amps[0] = amps[0];
        out.amps[1] = amps[1];
        return out;
    }

    // Start (or restart) in Park: the caller's RPM path owns the wheels.
    void reset()
    {
        const Tuning t = t_;
        const uint32_t s = signSuspects_, dv = diverges_, g = glitches_, f = fallbacks_, p = parks_, l = limits_;
        *this = Loop(t);
        limits_ = l;
        signSuspects_ = s;
        diverges_ = dv;
        glitches_ = g;
        fallbacks_ = f;
        parks_ = p;
    }

    // ---- For logs and tests.
    Mode mode() const { return mode_; }
    float estimate(int w) const { return w == 0 ? estM_ + estD_ : estM_ - estD_; }
    float integratorMean() const { return intM_; }
    float integratorDiff() const { return intD_; }
    bool saturatedMean() const { return satM_; }
    bool saturatedDiff() const { return satD_; }
    float lastAmps(int w) const { return last_[w]; }
    uint32_t glitches() const { return glitches_; }        // innovations clamped since boot
    uint32_t signSuspects() const { return signSuspects_; } // log-only events since boot
    uint32_t diverges() const { return diverges_; }         // log-only events since boot
    uint32_t fallbacks() const { return fallbacks_; }       // entries into Fallback since boot
    uint32_t parks() const { return parks_; }               // entries into Park since boot
    uint32_t vescLimits() const { return limits_; }         // episodes of the VESC delivering under half the ask
    bool vescLimited() const { return limited_; }
    // The last event of each monitor, for a DBG EVT line: wheel (0/1) or mode (0 mean, 1 diff).
    int lastSignSuspectWheel() const { return lastSignWheel_; }
    int lastDivergeMode() const { return lastDivergeMode_; }

    static constexpr int HistoryTicks = 24; // 120 ms of estimates at 5 ms

private:
    static float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
    float fade(float rpm) const
    {
        const float f = t_.dragFadeRpm > 0.0f ? rpm / t_.dragFadeRpm : (rpm > 0.0f ? 1.0f : (rpm < 0.0f ? -1.0f : 0.0f));
        return clamp(f, -1.0f, 1.0f);
    }

    void remember(const Inputs &in)
    {
        lastFrames_[0] = in.frames[0];
        lastFrames_[1] = in.frames[1];
    }

    // Start closed-loop control from the measured state: estimates at the
    // measured speeds, integrators empty, the slew starting from the current the
    // VESC reports (torque-signed), so a re-entry mid-roll has no step.
    void enter(const Inputs &in, Mode m)
    {
        mode_ = m;
        estM_ = 0.5f * (in.meas[0] + in.meas[1]);
        estD_ = 0.5f * (in.meas[0] - in.meas[1]);
        for (int i = 0; i < HistoryTicks; ++i)
        {
            histM_[i] = estM_;
            histD_[i] = estD_;
        }
        intM_ = intD_ = 0.0f;
        for (int w = 0; w < 2; ++w)
        {
            const float s = in.meas[w] > 1.0f ? 1.0f : (in.meas[w] < -1.0f ? -1.0f : 0.0f);
            last_[w] = std::isfinite(in.motorA[w]) ? in.motorA[w] * s : 0.0f;
        }
        sentM_ = 0.5f * (last_[0] + last_[1]);
        sentD_ = 0.5f * (last_[0] - last_[1]);
        haveRef_ = false;
        accM_ = accD_ = 0.0f;
        holdCap_ = fmaxf(std::fabs(last_[0]), std::fabs(last_[1]));
        stillSince_ = 0;
        divergeMs_[0] = divergeMs_[1] = 0;
        lastFrames_[0] = in.frames[0];
        lastFrames_[1] = in.frames[1];
        for (int w = 0; w < 2; ++w)
        {
            winStarted_[w] = false;
            wrongWindows_[w] = 0;
            lastOutlier_[w] = 0;
            shortFrames_[w] = 0;
            short_[w] = false;
            lastFramesShort_[w] = in.frames[w];
        }
        limited_ = false;
    }

    void shortfall(const Inputs &in)
    {
        bool any = false;
        for (int w = 0; w < 2; ++w)
        {
            if (in.frames[w] != lastFramesShort_[w])
            {
                lastFramesShort_[w] = in.frames[w];
                // Torque-signed: the VESC reports power-signed current; the sign of
                // the speed turns it round (sign checked on 2026-12-08 SD rows at
                // |RPM| > 15). Near 0 RPM the sign is unknown: no judgement.
                const bool known = std::fabs(in.meas[w]) > 2.0f && std::isfinite(in.motorA[w]);
                delivered_[w] = known ? in.motorA[w] * (in.meas[w] > 0.0f ? 1.0f : -1.0f) : last_[w];
                const float ask = short_[w] ? asked_[w] : last_[w];
                const bool lacking = known && std::fabs(ask) > t_.shortfallMinA &&
                                     std::fabs(delivered_[w]) < t_.shortfallFraction * std::fabs(ask);
                shortFrames_[w] = lacking ? shortFrames_[w] + 1 : 0;
                short_[w] = shortFrames_[w] >= t_.shortfallFrames;
            }
            any = any || short_[w];
        }
        if (any && !limited_)
            ++limits_;
        limited_ = any;
    }

    void predict(float dt)
    {
        estM_ += (t_.kMean * (sentM_ - t_.dragMeanA * fade(estM_))) * dt;
        estD_ += (t_.kDiff * (sentD_ - t_.dragDiffA * fade(estD_))) * dt;
    }

    void pushHistory()
    {
        head_ = (head_ + 1) % HistoryTicks;
        histM_[head_] = estM_;
        histD_[head_] = estD_;
    }

    // A frame measured ageMs ago: compare it with the estimate from then, clamp
    // the innovation, and move today's estimate by obsGain of it.
    void correct(int w, float meas, uint32_t ageMs)
    {
        int back = static_cast<int>((ageMs + 2) / 5); // 5 ms ticks
        if (back >= HistoryTicks)
            back = HistoryTicks - 1;
        const int i = (head_ - back + HistoryTicks) % HistoryTicks;
        const float then = w == 0 ? histM_[i] + histD_[i] : histM_[i] - histD_[i];
        float e = meas - then;
        // A single frame far off is a dropout (clamped). Two in a row the same
        // way are the truth: the model is wrong (a heavier rider, a wheel held,
        // a wrong current sign) and the estimate must follow the wheel, or the
        // loop would be blind to exactly the case it most needs to see.
        const int side = e > t_.glitchRpm ? 1 : (e < -t_.glitchRpm ? -1 : 0);
        if (side != 0 && side != lastOutlier_[w])
        {
            ++glitches_;
            e = side * t_.glitchRpm;
        }
        lastOutlier_[w] = side;
        const float c = t_.obsGain * e;
        estM_ += 0.5f * c;
        estD_ += w == 0 ? 0.5f * c : -0.5f * c;
    }

    void limits(int w, float ref, float &lo, float &hi) const
    {
        const float v = estimate(w);
        // Braking = current against the wheel's motion. The VESC decides by the
        // sign of its modulation, which follows the speed; within 1 RPM of zero
        // either limit may apply, so the smaller one is used both ways.
        const float regenCap = std::fabs(v) > 1.0f
                                   ? t_.regenMargin * t_.regenA / (t_.regenAPerRpmPerA * std::fabs(v))
                                   : 1e9f;
        const float brake = fminf(t_.brakeMaxA, regenCap);
        const float both = fminf(brake, t_.driveMaxA);
        if (v > 1.0f)
        {
            lo = -brake;
            hi = t_.driveMaxA;
        }
        else if (v < -1.0f)
        {
            lo = -t_.driveMaxA;
            hi = brake;
        }
        else
        {
            lo = -both;
            hi = both;
        }
        // Overspeed: past the reference by overspeedRpm in the direction of motion, no drive.
        if (v > 0.0f && v > (ref > 0.0f ? ref : 0.0f) + t_.overspeedRpm && hi > 0.0f)
            hi = 0.0f;
        if (v < 0.0f && v < (ref < 0.0f ? ref : 0.0f) - t_.overspeedRpm && lo < 0.0f)
            lo = 0.0f;
    }

    void monitors(const Inputs &in, float errM, float errD, const float *amps)
    {
        // Sign: a wheel driven hard one way whose speed keeps changing the other
        // way. Judged over windows of signWindowMs (frame-to-frame differences
        // carry about 200 RPM/s of noise at low speed): the window's speed change
        // against the window's mean current; signWindows wrong windows in a row
        // make one event.
        for (int w = 0; w < 2; ++w)
        {
            winAmps_[w] += amps[w];
            ++winTicks_[w];
            if (in.frames[w] == lastFramesMon_[w])
                continue;
            lastFramesMon_[w] = in.frames[w];
            if (!winStarted_[w])
            {
                winStarted_[w] = true;
                winStartMs_[w] = in.nowMs;
                winStartRpm_[w] = in.meas[w];
                winAmps_[w] = 0.0f;
                winTicks_[w] = 0;
                continue;
            }
            const uint32_t span = in.nowMs - winStartMs_[w];
            if (span < t_.signWindowMs)
                continue;
            const float meanA = winTicks_[w] ? winAmps_[w] / winTicks_[w] : 0.0f;
            // Moving against the push, and getting FASTER that way: drag and the
            // caster flip can only slow a wheel down, never speed it up against
            // the motor. (A shove stronger than the motor, or a steep slope,
            // would also do it: log only.)
            const float growth = (std::fabs(in.meas[w]) - std::fabs(winStartRpm_[w])) * 1000.0f / span;
            const bool wrong = std::fabs(meanA) > t_.signSuspectA && in.meas[w] * meanA < 0.0f &&
                               std::fabs(in.meas[w]) > t_.signSuspectMinRpm && growth > t_.signSuspectRpmS;
            wrongWindows_[w] = wrong ? wrongWindows_[w] + 1 : 0;
            if (wrongWindows_[w] >= t_.signWindows)
            {
                ++signSuspects_;
                lastSignWheel_ = w;
                wrongWindows_[w] = 0;
            }
            winStartMs_[w] = in.nowMs;
            winStartRpm_[w] = in.meas[w];
            winAmps_[w] = 0.0f;
            winTicks_[w] = 0;
        }
        // Divergence: saturated, error large and growing.
        const float errs[2] = {errM, errD};
        const bool sat[2] = {satM_, satD_};
        for (int k = 0; k < 2; ++k)
        {
            const bool bad = sat[k] && std::fabs(errs[k]) > t_.divergeRpm && std::fabs(errs[k]) >= lastErr_[k];
            lastErr_[k] = std::fabs(errs[k]);
            if (!bad)
                divergeMs_[k] = 0;
            else if (!divergeMs_[k])
                divergeMs_[k] = in.nowMs ? in.nowMs : 1;
            else if (in.nowMs - divergeMs_[k] >= t_.divergeMs)
            {
                ++diverges_;
                lastDivergeMode_ = k;
                divergeMs_[k] = 0;
            }
        }
    }

    Tuning t_;
    Mode mode_ = Mode::Park;
    float estM_ = 0, estD_ = 0;
    float histM_[HistoryTicks] = {}, histD_[HistoryTicks] = {};
    int head_ = 0;
    float intM_ = 0, intD_ = 0;
    float sentM_ = 0, sentD_ = 0;
    float last_[2] = {0, 0};
    float accM_ = 0, accD_ = 0, lastRefM_ = 0, lastRefD_ = 0;
    bool haveRef_ = false;
    float holdCap_ = 0;
    bool satM_ = false, satD_ = false;
    uint32_t lastFrames_[2] = {0, 0};
    uint32_t lastFramesMon_[2] = {0, 0};
    uint32_t freshSince_ = 0, stillSince_ = 0;
    uint32_t divergeMs_[2] = {0, 0};
    bool winStarted_[2] = {false, false};
    uint32_t winStartMs_[2] = {0, 0};
    float winStartRpm_[2] = {0, 0}, winAmps_[2] = {0, 0};
    uint32_t winTicks_[2] = {0, 0};
    uint8_t wrongWindows_[2] = {0, 0};
    float lastErr_[2] = {0, 0};
    uint32_t lastFramesShort_[2] = {0, 0};
    float delivered_[2] = {0, 0}, asked_[2] = {0, 0};
    uint8_t shortFrames_[2] = {0, 0};
    bool short_[2] = {false, false};
    bool limited_ = false;
    uint32_t limits_ = 0;
    int lastOutlier_[2] = {0, 0};
    uint32_t glitches_ = 0, signSuspects_ = 0, diverges_ = 0, fallbacks_ = 0, parks_ = 0;
    int lastSignWheel_ = -1, lastDivergeMode_ = -1;
};
} // namespace torque
