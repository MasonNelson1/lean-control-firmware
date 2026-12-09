// Rider intent estimator (src/lean_intent.h, Option D) and its wiring through
// LeanDriveMode on the corner layout. Does not command hardware.
#include "lean_intent.h"
#include "driveModes/LeanDriveMode.h"
#include "driveModes/lean_layout.h"
#include "config/DriveSettings.h"
#include "telemetry/Telemetry.h"
#include <Arduino.h>
#include <cassert>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static std::string messages;
void telemetry::Telemetry::logf(const char *format, ...)
{
    char line[256];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    assert(length > 0 && length < 256);
    messages += line;
}

namespace
{
    using intent::Estimator;
    using intent::limitCorrection;
    using intent::Motion;
    using intent::State;

    bool near(float a, float b, float tolerance = 0.0001f) { return std::fabs(a - b) <= tolerance; }
    constexpr float Dt = 0.005f; // the control tick
    constexpr uint32_t DtMs = 5;

    Motion rolling(float speed, float accel = 0.0f, float yaw = 0.0f)
    {
        Motion m;
        m.valid = true;
        m.speedMS = speed;
        m.accelMS2 = accel;
        m.yawRate = yaw;
        m.maxWheelRpm = std::fabs(speed) / 0.0319f + std::fabs(yaw) * 0.47f / 0.0319f;
        return m;
    }

    void pendulumHasUnitGainAtRest()
    {
        intent::Pendulum p;
        for (int i = 0; i < 2000; ++i) // 10 s
            p.step(1.0f, Dt, 0.8f, 0.5f);
        assert(near(p.x, 1.0f, 0.001f));
        // Damping 0.5 overshoots by about 16%, and the peak comes about 0.7 s in.
        p.reset();
        float peak = 0.0f;
        int peakAt = 0;
        for (int i = 0; i < 400; ++i)
            if (p.step(1.0f, Dt, 0.8f, 0.5f) > peak)
                peak = p.x, peakAt = i;
        assert(peak > 1.12f && peak < 1.20f && peakAt * Dt > 0.5f && peakAt * Dt < 0.9f);
    }

    void predictsTheThrow()
    {
        // Braking at 2 m/s^2 from 3 m/s: the body ends up 0.3 x 2 = 0.6 in forward,
        // and takes a few tenths of a second to get there (not 90 ms).
        Estimator e;
        e.reset();
        float x, y;
        float v = 3.0f;
        for (int i = 0; i < 20; ++i) // first 100 ms
        {
            v -= 2.0f * Dt;
            e.correct(Dt, 0.0f, 0.0f, rolling(v, -2.0f), 0.25f, 0.25f, x, y);
        }
        assert(e.throwY() > 0.0f && e.throwY() < 0.1f);
        for (int i = 0; i < 280; ++i) // to 1.5 s
        {
            v -= 2.0f * Dt;
            e.correct(Dt, 0.0f, 0.0f, rolling(v, -2.0f), 0.25f, 0.25f, x, y);
        }
        assert(near(e.throwY(), 0.6f, 0.1f));
        assert(e.throwX() == 0.0f);

        // Spinning up to the left on the spot, 2 rad/s: the body is left twisted
        // right, +x, about 0.34 x 2 in, then the trunk catches up (5 s washout).
        e.reset();
        float peak = 0.0f;
        for (int i = 0; i < 300; ++i)
        {
            e.correct(Dt, 0.0f, 0.0f, rolling(0.0f, 0.0f, 2.0f), 0.25f, 0.25f, x, y);
            peak = std::fmax(peak, e.throwX());
        }
        // Seeded at the first reading, so a spin already going at reset counts as
        // no change; a spin starting from rest is the case that matters:
        assert(peak < 0.01f);
        e.reset();
        e.correct(Dt, 0.0f, 0.0f, rolling(0.0f), 0.25f, 0.25f, x, y);
        peak = 0.0f;
        for (int i = 0; i < 300; ++i)
        {
            e.correct(Dt, 0.0f, 0.0f, rolling(0.0f, 0.0f, 2.0f), 0.25f, 0.25f, x, y);
            peak = std::fmax(peak, e.throwX());
        }
        assert(peak > 0.55f && peak < 0.85f);
        // The cap.
        e.params.yawGainInPerRadS = 10.0f;
        e.reset();
        e.correct(Dt, 0.0f, 0.0f, rolling(0.0f), 0.25f, 0.25f, x, y);
        for (int i = 0; i < 300; ++i)
            e.correct(Dt, 0.0f, 0.0f, rolling(0.0f, 0.0f, 2.0f), 0.25f, 0.25f, x, y);
        assert(e.throwX() <= e.params.maxThrowIn);
        // No motion data: the measured offsets come back untouched, prediction 0.
        e.correct(Dt, 0.7f, -0.4f, Motion{}, 0.25f, 0.25f, x, y);
        assert(x == 0.7f && y == -0.4f && e.throwX() == 0.0f && e.throwY() == 0.0f);
    }

    void theSafetyRule()
    {
        const float dead = 0.25f;
        // Toward zero: always.
        assert(limitCorrection(1.0f, 0.4f, 0.0f, 0.0f, dead) == 0.4f);
        assert(limitCorrection(-1.0f, -0.4f, 0.0f, 0.0f, dead) == -0.4f);
        // Further out on the side the rider leans: only as far as they visibly
        // lean. Upright (inside the dead zone): nothing added.
        assert(limitCorrection(0.2f, 0.8f, 0.0f, 0.0f, dead) == 0.2f);
        assert(limitCorrection(0.6f, 1.2f, 0.0f, 0.0f, dead) == 1.2f);           // twice the dead zone and more: all of it
        assert(near(limitCorrection(0.375f, 0.975f, 0.0f, 0.0f, dead), 0.675f)); // half way: half
        // Past neutral: a brake only, scaled by how much the motion counts.
        assert(limitCorrection(0.3f, -0.5f, 1.0f, 1.0f, dead) == -0.5f);  // rolling forward, reads back: brake
        assert(limitCorrection(0.3f, -0.5f, 1.0f, 0.4f, dead) == -0.2f);  // slower: less
        assert(limitCorrection(0.3f, -0.5f, 0.0f, 0.0f, dead) == 0.0f);   // still: nothing
        assert(limitCorrection(0.3f, -0.5f, -1.0f, 1.0f, dead) == 0.0f);  // rolling BACK: that would drive, never
        assert(limitCorrection(-0.1f, 0.5f, 1.0f, 1.0f, dead) == 0.0f);   // forward, while rolling forward: never
        // An upright rider in a brake: the brake may grow with the motion.
        assert(limitCorrection(-0.1f, -0.6f, 1.0f, 1.0f, dead) == -0.6f);
        // ...but not with the chair still.
        assert(limitCorrection(-0.1f, -0.6f, 1.0f, 0.0f, dead) == -0.1f);
    }

    // The failure to design out: the estimator latching a command with the rider
    // upright. A crude closed loop: the chair answers the command (2 m/s^2 per
    // unit of speed, turn rate following 3 rad/s per unit of turn with a 0.15 s
    // lag), the rider sits upright and passive, and their real body is thrown by
    // `realScale` times what the model predicts (0.5: the model doubles the
    // throw, the dangerous case; 2: it halves it). From a disturbance (rolling at
    // 1.5 m/s and turning at 1.5 rad/s, nobody asking), neither motion may ever
    // grow and the chair must end up stopped and the estimator Still.
    void neverLatchesAnUprightRider()
    {
        for (const float realScale : {0.5f, 1.0f, 2.0f})
            for (const float yawSign : {-1.0f, 1.0f})
            {
                Estimator model;
                model.reset();
                Estimator real; // only for its pendulums: the true body
                real.reset();
                real.params.forwardGainInPerMS2 *= realScale;
                real.params.lateralGainInPerMS2 *= realScale;
                real.params.yawGainInPerRadS *= realScale;
                float v = 1.5f, yaw = 1.5f * yawSign, accel = 0.0f;
                float maxV = v, maxYaw = std::fabs(yaw);
                const lean::Reach reach{2.0f, 1.35f, 1.9f, 1.9f};
                const lean::NeutralZone zone{0.0f, 0.0f, 0.0f, 0.25f, 0.25f};
                for (int i = 0; i < 1600; ++i) // 8 s
                {
                    // The rider's body as thrown (no intent at all).
                    float bx, by;
                    real.correct(Dt, 0.0f, 0.0f, rolling(v, accel, yaw), 0.25f, 0.25f, bx, by);
                    const float dx = real.throwX(), dy = real.throwY();
                    float cx, cy;
                    model.correct(Dt, dx, dy, rolling(v, accel, yaw), 0.25f, 0.25f, cx, cy);
                    cy = model.holdBack(Dt, cy, 0.25f, rolling(v, accel, yaw));
                    auto cmd = lean::cornerCommand({cx, cy}, zone, reach);
                    if (cmd.speed < 0.0f)
                        cmd.speed = model.backCommand(-cy - 0.25f, 0.25f);
                    model.gate(cmd.speed, cmd.turn, DtMs, rolling(v, accel, yaw));
                    // The chair: coasting friction 0.3 m/s^2, the command on top;
                    // a brake command can stop it but not reverse it unless asked.
                    const float target = cmd.speed * 3.0f;
                    accel = std::fmax(-3.0f, std::fmin(3.0f, (target - v) * 2.0f)) - (v > 0 ? 0.3f : 0.0f);
                    v += accel * Dt;
                    if (v < 0.0f && target >= 0.0f)
                        v = 0.0f, accel = 0.0f;
                    // Turn: the chair's yaw follows the turn command, x positive (lean
                    // right) = turning right = yaw negative, and dies away with no ask.
                    yaw += Dt / 0.15f * (-cmd.turn * 3.0f - yaw);
                    maxV = std::fmax(maxV, v);
                    maxYaw = std::fmax(maxYaw, std::fabs(yaw));
                    assert(v > -0.05f); // never drives backward by itself
                }
                assert(maxV <= 1.5f + 1e-4f);
                assert(maxYaw <= 1.5f + 1e-4f);
                assert(v < 0.01f && std::fabs(yaw) < 0.01f);
                assert(model.state() == State::Still);
            }
    }

    void brakeHold()
    {
        Estimator e;
        e.reset();
        float x, y;
        // Rolling forward: out of Still with a forward ask first.
        float s = 0.5f, t = 0.0f;
        e.gate(s, t, DtMs, rolling(1.5f));
        assert(e.state() == State::Drive);
        // A quick lean back while rolling: Hold, and the reading coming back up
        // (the body thrown forward by the braking) does not let go of it.
        y = e.holdBack(Dt, -0.6f, 0.25f, rolling(1.4f, -2.0f));
        assert(e.state() == State::Hold && y == -0.6f);
        float out = 0.0f;
        for (int i = 0; i < 100; ++i) // 0.5 s with the reading at neutral, even a +0.5 in throw
            out = e.holdBack(Dt, i < 50 ? 0.0f : 0.5f, 0.25f, rolling(1.2f, -2.0f));
        assert(e.state() == State::Hold && out == -0.6f); // flat for holdFlatS (0.6 s)
        for (int i = 0; i < 40; ++i) // then 0.2 s more: decaying with holdTauS
            out = e.holdBack(Dt, 0.0f, 0.25f, rolling(1.1f, -2.0f));
        assert(e.state() == State::Hold && out < -0.3f && out > -0.6f);
        // Deeper live lean wins at once.
        out = e.holdBack(Dt, -0.9f, 0.25f, rolling(1.0f, -2.0f));
        assert(out == -0.9f);
        // Down to a crawl: the hold ends, the live lean drives (reverse comes only
        // from the rider's real back lean).
        out = e.holdBack(Dt, -0.1f, 0.25f, rolling(0.15f, -2.0f));
        assert(e.state() == State::Drive && out == -0.1f);
        // A deliberate forward lean ends it.
        e.holdBack(Dt, -0.6f, 0.25f, rolling(1.4f));
        assert(e.state() == State::Hold);
        out = e.holdBack(Dt, 0.5f, 0.25f, rolling(1.4f)); // a thrown body is not enough
        assert(e.state() == State::Hold && out == -0.6f);
        out = e.holdBack(Dt, 0.7f, 0.25f, rolling(1.4f));
        assert(e.state() == State::Drive && out == 0.7f);
        // And the time limit, rolling on and reading neutral (a rider who sat up).
        e.holdBack(Dt, -0.6f, 0.25f, rolling(1.4f));
        int ticks = 0;
        while (e.state() == State::Hold && ticks < 1000)
        {
            e.holdBack(Dt, 0.0f, 0.25f, rolling(1.4f));
            ++ticks;
        }
        assert(ticks * Dt <= e.params.holdMaxS + Dt);
        // Rolling backward or slowly: no hold at all.
        e.holdBack(Dt, -0.6f, 0.25f, rolling(-1.0f));
        assert(e.state() == State::Drive);
        e.holdBack(Dt, -0.6f, 0.25f, rolling(0.2f));
        assert(e.state() == State::Drive);
        (void)x;
    }

    void standstillGate()
    {
        Estimator e;
        e.reset();
        Motion still = rolling(0.0f);
        float s = 0.08f, t = 0.0f;
        e.gate(s, t, DtMs, still);
        assert(s == 0.0f && e.state() == State::Still);
        s = 0.0f, t = 0.25f;
        e.gate(s, t, DtMs, still);
        assert(t == 0.0f);
        // Back asks have their own, higher start (brief back sways at rest).
        s = -0.09f, t = 0.0f;
        e.gate(s, t, DtMs, still);
        assert(s == 0.0f && e.state() == State::Still);
        // A real ask goes through on the same tick, untouched.
        s = 0.12f, t = 0.0f;
        e.gate(s, t, DtMs, still);
        assert(s == 0.12f && e.state() == State::Drive);
        s = 0.0f, t = 0.31f;
        e.reset();
        e.gate(s, t, DtMs, still);
        assert(t == 0.31f && e.state() == State::Drive);
        // Once going, small asks pass (fine control under the hoop).
        s = 0.06f, t = 0.0f;
        e.gate(s, t, DtMs, rolling(0.3f));
        assert(s == 0.06f);
        // Back to Still after 300 ms with the wheels still and the ask under half.
        for (int i = 0; i < 59; ++i)
        {
            s = 0.03f, t = 0.0f;
            e.gate(s, t, DtMs, still);
        }
        assert(e.state() == State::Drive);
        s = 0.03f, t = 0.0f;
        e.gate(s, t, DtMs, still);
        assert(e.state() == State::Still && s == 0.0f);
        // Holding an ask that has not rolled the chair yet is not cut off.
        s = 0.2f;
        e.gate(s, t, DtMs, still);
        for (int i = 0; i < 200; ++i)
        {
            s = 0.07f, t = 0.0f;
            e.gate(s, t, DtMs, still);
        }
        assert(e.state() == State::Drive && s == 0.07f);
    }

    void sideAndBack()
    {
        Estimator e;
        assert(e.sideForwardShift(0.9f, 0.0f) == 0.0f);
        assert(near(e.sideForwardShift(2.5f, 0.0f), 0.525f));
        assert(near(e.sideForwardShift(-2.5f, 1.0f), 0.525f));
        assert(near(e.sideForwardShift(5.0f, 0.0f), 0.8f));
        assert(near(e.sideForwardShift(2.5f, 1.75f), 0.2625f));
        assert(e.sideForwardShift(2.5f, 2.6f) == 0.0f);
        // Mason's back lean, 0.6 in behind neutral, 0.25 dead zone: 0.47 of the
        // back line, 0.16 of full (0.8 m/s).
        assert(near(e.backCommand(0.35f, 0.25f), -0.35f * 0.35f / 0.75f));
        assert(e.backCommand(0.0f, 0.25f) == 0.0f && near(e.backCommand(5.0f, 0.25f), -0.35f));
    }

    // ---- Through LeanDriveMode --------------------------------------------------
    constexpr lean::Counts ActiveNeutral{{657, 1038, 864, 790}};
    constexpr lean::Counts Forward{{1058, 927, 756, 1390}};
    constexpr lean::Counts BackTouch{{469, 1093, 891, 484}};
    lean::Counts blend(const lean::Counts &a, const lean::Counts &b, float k)
    {
        lean::Counts out;
        for (size_t i = 0; i < lean::Channels; ++i)
            out[i] = static_cast<int>(a[i] + (b[i] - a[i]) * k + 0.5f);
        return out;
    }
    void sensors(const lean::Counts &raw)
    {
        sensorInputs[common::PIN_F] = raw[lean::F];
        sensorInputs[common::PIN_B] = raw[lean::B];
        sensorInputs[common::PIN_L] = raw[lean::L];
        sensorInputs[common::PIN_R] = raw[lean::R];
    }
    void cornerLayout()
    {
        const auto value = static_cast<uint8_t>(lean::SensorLayout::Corner);
        assert(settings::sensorLayout.update(&value, 1));
    }
    LeanDriveMode calibratedMode(bool on)
    {
        LeanDriveMode mode;
        mode.setIntentEnabled(on);
        mode.updateResponseCurve();
        mode.resetDynamicGains();
        sensors(ActiveNeutral);
        mode.calibrate();
        return mode;
    }

    void offIsTheOldCode()
    {
        assert(!common::LEAN_INTENT_ESTIMATOR); // ships off
        cornerLayout();
        LeanDriveMode fresh = calibratedMode(false);
        assert(!fresh.intentEnabled());
        LeanDriveMode other = calibratedMode(false);
        // Feed both the same postures and compensation inputs; one also gets
        // motion for the estimator, which must change nothing while it is off.
        other.setIntentMotion(rolling(1.5f, -2.0f, 1.0f));
        const lean::Counts path[] = {ActiveNeutral, Forward, blend(Forward, BackTouch, 0.5f), BackTouch,
                                     blend(ActiveNeutral, BackTouch, 0.3f), ActiveNeutral};
        for (size_t k = 1; k < sizeof(path) / sizeof(path[0]); ++k)
            for (int step = 1; step <= 40; ++step)
            {
                sensors(blend(path[k - 1], path[k], step / 40.0f));
                for (LeanDriveMode *m : {&fresh, &other})
                {
                    m->setBrakeLeanShift(0.1f * step / 40.0f);
                    m->setLaunchLeanShift(0.05f);
                    m->setTickSeconds(Dt);
                    m->setRollingFraction(0.2f);
                }
                const MotorTargets a = fresh.getTargets();
                const MotorTargets b = other.getTargets();
                assert(a.left == b.left && a.right == b.right);
                assert(fresh.getTelemetry().speed == other.getTelemetry().speed &&
                       fresh.getTelemetry().turn == other.getTelemetry().turn);
            }
    }

    void onAddsNoDelay()
    {
        cornerLayout();
        // A full forward lean from neutral, chair still: with the estimator on, the
        // command on every tick equals the old one (same curve, nothing filtered),
        // once past the standstill gate, and it is past it from the first tick the
        // old standstill hold would have let go.
        LeanDriveMode off = calibratedMode(false);
        LeanDriveMode on = calibratedMode(true);
        for (LeanDriveMode *m : {&off, &on})
        {
            m->setTickSeconds(Dt);
            m->setRollingFraction(0.0f);
            m->setIntentMotion(rolling(0.0f));
        }
        for (int step = 1; step <= 40; ++step)
        {
            sensors(blend(ActiveNeutral, Forward, step / 40.0f));
            off.getTargets();
            on.getTargets();
            const float old = off.getTelemetry().speed, now = on.getTelemetry().speed;
            if (old >= on.intentParams().startSpeed)
                assert(now == old);
            else
                assert(now == 0.0f);
        }
        assert(on.getTelemetry().speed > 0.9f);
    }

    void onBacksUp()
    {
        cornerLayout();
        // Stopped, leaning back 0.8 of the way to the backrest posture: the old
        // square law asks for little, the estimator's back line for a lot more.
        LeanDriveMode off = calibratedMode(false);
        LeanDriveMode on = calibratedMode(true);
        for (LeanDriveMode *m : {&off, &on})
        {
            m->setTickSeconds(Dt);
            m->setRollingFraction(0.0f);
            m->setIntentMotion(rolling(0.0f));
        }
        const lean::Counts back = blend(ActiveNeutral, BackTouch, 0.4f);
        for (int step = 1; step <= 40; ++step)
        {
            sensors(blend(ActiveNeutral, back, step / 40.0f));
            off.getTargets();
            on.getTargets();
        }
        const float dy = on.getCentreOfPressure().at.y - on.getNeutral().at.y;
        const float oldSpeed = off.getTelemetry().speed, newSpeed = on.getTelemetry().speed;
        std::fprintf(stderr, "  back lean %.2f in: old %.3f, estimator %.3f\n", dy, oldSpeed, newSpeed);
        assert(dy < -0.4f);
        assert(newSpeed < oldSpeed);
        assert(near(newSpeed, -0.35f * std::fmin((-dy - 0.25f) / 0.75f, 1.0f), 0.01f));
    }

    // ---- The body settings (135-139), live -------------------------------------
    template <class T> void put(config::ConfigField<T> &f, T v)
    {
        assert(f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)));
    }
    void defaultBody()
    {
        settings::intentForwardGain.reset();
        settings::intentSideGain.reset();
        settings::intentYawGain.reset();
        settings::intentBodyHz.reset();
        settings::intentBodyDamping.reset();
    }
    bool sameParams(const intent::Params &a, const intent::Params &b)
    {
        return std::memcmp(&a, &b, sizeof(intent::Params)) == 0;
    }
    // A ride that moves every part of the body model: a forward lean while the
    // chair speeds up, brakes and turns. Returns every tick's speed and turn.
    std::vector<float> ride(LeanDriveMode &m)
    {
        std::vector<float> out;
        m.setTickSeconds(Dt);
        m.setRollingFraction(0.3f);
        const lean::Counts path[] = {ActiveNeutral, Forward, blend(Forward, BackTouch, 0.5f), BackTouch,
                                     blend(ActiveNeutral, BackTouch, 0.3f), ActiveNeutral};
        int tick = 0;
        for (size_t k = 1; k < sizeof(path) / sizeof(path[0]); ++k)
            for (int step = 1; step <= 60; ++step, ++tick)
            {
                sensors(blend(path[k - 1], path[k], step / 60.0f));
                const float phase = tick * Dt;
                m.setIntentMotion(rolling(1.5f + 0.5f * std::sin(phase * 3.0f), 2.5f * std::sin(phase * 5.0f),
                                          1.2f * std::sin(phase * 4.0f)));
                m.getTargets();
                out.push_back(m.getTelemetry().speed);
                out.push_back(m.getTelemetry().turn);
            }
        return out;
    }

    void bodySettingsDefaultsAreTheOldParams()
    {
        cornerLayout();
        defaultBody();
        // The settings' defaults are intent::Params' own, bit for bit, so a D
        // build at the defaults runs exactly the Params it ran before.
        const intent::Params old{};
        assert(settings::intentForwardGain.get() == old.forwardGainInPerMS2);
        assert(settings::intentSideGain.get() == old.lateralGainInPerMS2);
        assert(settings::intentYawGain.get() == old.yawGainInPerRadS);
        assert(settings::intentBodyHz.get() == old.bodyHz);
        assert(settings::intentBodyDamping.get() == old.bodyDamping);
        LeanDriveMode on = calibratedMode(true);
        const std::vector<float> first = ride(on);
        assert(sameParams(on.intentParams(), old));
        // The copy-in every tick leaves the Params exactly as compiled (above),
        // and the ride is repeatable, so the streams are the old ones.
        LeanDriveMode again = calibratedMode(true);
        assert(ride(again) == first);
        bool moved = false;
        for (float v : first)
            moved = moved || v != 0.0f;
        assert(moved);
    }

    void bodySettingsActLive()
    {
        cornerLayout();
        defaultBody();
        LeanDriveMode base = calibratedMode(true);
        const std::vector<float> ref = ride(base);
        // Each setting reaches the estimator on the next tick.
        put(settings::intentForwardGain, 0.9f);
        put(settings::intentSideGain, 1.5f);
        put(settings::intentYawGain, 1.0f);
        put(settings::intentBodyHz, 2.2f);
        put(settings::intentBodyDamping, 0.57f);
        LeanDriveMode tuned = calibratedMode(true);
        const std::vector<float> changed = ride(tuned);
        assert(tuned.intentParams().forwardGainInPerMS2 == 0.9f && tuned.intentParams().lateralGainInPerMS2 == 1.5f &&
               tuned.intentParams().yawGainInPerRadS == 1.0f && tuned.intentParams().bodyHz == 2.2f &&
               tuned.intentParams().bodyDamping == 0.57f);
        assert(changed != ref);
        // Out of range is refused and the value stands.
        const float tooFast = 5.0f;
        assert(!settings::intentBodyHz.update(reinterpret_cast<const uint8_t *>(&tooFast), sizeof(tooFast)));
        assert(settings::intentBodyHz.get() == 2.2f);
        // Back to the defaults: the old stream again.
        defaultBody();
        LeanDriveMode back = calibratedMode(true);
        assert(ride(back) == ref);
        assert(sameParams(back.intentParams(), intent::Params{}));
    }

    void bodySettingsDoNothingWithDOff()
    {
        cornerLayout();
        defaultBody();
        LeanDriveMode a = calibratedMode(false);
        const std::vector<float> ref = ride(a);
        put(settings::intentForwardGain, 1.5f);
        put(settings::intentSideGain, 2.0f);
        put(settings::intentYawGain, 1.5f);
        put(settings::intentBodyHz, 0.3f);
        put(settings::intentBodyDamping, 0.1f);
        LeanDriveMode b = calibratedMode(false);
        assert(ride(b) == ref);
        defaultBody();
    }
} // namespace

int main()
{
    pendulumHasUnitGainAtRest();
    predictsTheThrow();
    theSafetyRule();
    neverLatchesAnUprightRider();
    brakeHold();
    standstillGate();
    sideAndBack();
    puts("Intent estimator: pendulum, throw, safety rule, no latch, brake hold, standstill gate, side and back tests passed");
    offIsTheOldCode();
    onAddsNoDelay();
    onBacksUp();
    bodySettingsDefaultsAreTheOldParams();
    bodySettingsActLive();
    bodySettingsDoNothingWithDOff();
    puts("Intent estimator through LeanDriveMode: off is the old code, no delay, backing up, body settings 135-139 "
         "(defaults are the old Params, live, nothing with D off) tests passed");
}
