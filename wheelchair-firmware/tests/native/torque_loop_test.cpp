// Host test for Option B's torque loop and its bench sign check (does not
// command hardware): torque_loop.h, torque_bench.h, run against the chair model
// in chair_plant.h (docs/tuning-options/OPTION-B-torque.md).
#include "torque_bench.h"
#include "torque_loop.h"
#include "chair_plant.h"

#include <cassert>
#include <cmath>
#include <cstdio>

using torque::Inputs;
using torque::Loop;
using torque::Mode;
using torque::Output;
using torque::Tuning;

static int checks = 0;
#define CHECK(cond)                                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        ++checks;                                                                                                      \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            std::printf("%s:%d CHECK failed: %s\n", __FILE__, __LINE__, #cond);                                       \
            assert(false);                                                                                             \
        }                                                                                                              \
    } while (0)

// Feed constant inputs with a fresh frame every 20 ms (one per 4 ticks) and return the last output.
struct Feeder
{
    Loop loop;
    Inputs in;
    uint32_t ms = 1000;
    explicit Feeder(const Tuning &t = Tuning()) : loop(t)
    {
        in.frames[0] = in.frames[1] = 1;
        in.age[0] = in.age[1] = 5;
    }
    Output tick(float refL, float refR, float measL, float measR)
    {
        ms += 5;
        in.nowMs = ms;
        in.ref[0] = refL;
        in.ref[1] = refR;
        in.meas[0] = measL;
        in.meas[1] = measR;
        // A healthy VESC: it reports (power-signed) the current it was sent.
        for (int w = 0; w < 2; ++w)
            in.motorA[w] = last.amps[w] * (in.meas[w] >= 0.0f ? 1.0f : -1.0f);
        if (ms % 20 == 0)
        {
            ++in.frames[0];
            ++in.frames[1];
            in.age[0] = in.age[1] = 2;
        }
        else
        {
            in.age[0] += 5;
            in.age[1] += 5;
        }
        last = loop.update(in);
        return last;
    }
    Output last;
};

// Signs: wanting more speed pushes forward, less pushes back, a spin pushes the wheels apart.
static void signs()
{
    {
        Feeder f;
        Output o;
        for (int i = 0; i < 40; ++i)
            o = f.tick(20, 20, 0, 0);
        CHECK(o.torque() && o.amps[0] > 5.0f && o.amps[1] > 5.0f);
    }
    {
        Feeder f;
        Output o;
        for (int i = 0; i < 40; ++i)
            o = f.tick(-20, -20, 0, 0);
        CHECK(o.torque() && o.amps[0] < -5.0f && o.amps[1] < -5.0f);
    }
    {
        Feeder f;
        Output o;
        for (int i = 0; i < 40; ++i)
            o = f.tick(30, -30, 0, 0);
        CHECK(o.torque() && o.amps[0] > 5.0f && o.amps[1] < -5.0f);
    }
    {
        // Rolling forward at 40, asked to back up: both wheels braked (negative current).
        Feeder f;
        Output o;
        for (int i = 0; i < 8; ++i)
            o = f.tick(-10, -10, 40, 40);
        CHECK(o.amps[0] < 0.0f && o.amps[1] < 0.0f);
    }
}

// Limits, slew and the regen cap.
static void limits()
{
    Tuning t;
    t.driveMaxA = 20.0f;
    t.brakeMaxA = 24.0f;
    Feeder f(t);
    float last[2] = {0, 0};
    for (int i = 0; i < 400; ++i)
    {
        const float ref = (i / 40) % 2 ? 150.0f : -150.0f; // big alternating asks
        const Output o = f.tick(ref, -ref, 0, 0);
        for (int w = 0; w < 2; ++w)
        {
            CHECK(std::fabs(o.amps[w]) <= 24.0f + 1e-4f);
            CHECK(std::fabs(o.amps[w] - last[w]) <= t.slewAps * 0.005f + 1e-4f); // 2 A per tick
            last[w] = o.amps[w];
        }
    }
    // At 150 RPM forward, asked to stop: braking capped by regen,
    // 0.9 x 7.5 / (0.84 x 0.00382 x 150) = 14.0 A, not the 24 A brake limit.
    Feeder g(t);
    Output o;
    for (int i = 0; i < 200; ++i)
        o = g.tick(0, 0, 150, 150);
    const float cap = 0.9f * 7.5f / (0.84f * 0.00382f * 150.0f);
    // (The cap follows the loop's speed estimate, a little under the frozen 150 here.)
    CHECK(std::fabs(o.amps[0] + cap) < 0.5f);
    // Driving forward at 20 A max even with a huge error.
    Feeder h(t);
    for (int i = 0; i < 200; ++i)
        o = h.tick(150, 150, 10, 10);
    CHECK(std::fabs(o.amps[0] - 20.0f) < 1e-3f);
}

// A stuck wheel (measured 0 forever, asked 20): the integrator stays inside its clamp.
// A wheel past its reference by more than overspeedRpm gets no drive current.
static void runawayGuards()
{
    Feeder f;
    Output o;
    for (int i = 0; i < 2000; ++i) // 10 s
        o = f.tick(20, 20, 0, 0);
    CHECK(std::fabs(f.loop.integratorMean()) <= f.loop.tuning().intMaxA + 1e-4f);
    CHECK(o.amps[0] <= f.loop.tuning().driveMaxA + 1e-4f);
    // Overspeed: wheel at 50, reference 20 -> only braking, never drive.
    Feeder g;
    for (int i = 0; i < 400; ++i)
    {
        o = g.tick(20, 20, 50, 50);
        CHECK(o.amps[0] <= 1e-4f && o.amps[1] <= 1e-4f);
    }
    // Same backwards.
    Feeder h;
    for (int i = 0; i < 400; ++i)
    {
        o = h.tick(-20, -20, -50, -50);
        CHECK(o.amps[0] >= -1e-4f && o.amps[1] >= -1e-4f);
    }
}

// Park: still and asked for nothing -> the RPM path; asked to move -> torque again.
static void park()
{
    Feeder f;
    Output o = f.tick(0, 0, 0, 0);
    CHECK(o.mode == Mode::Park); // starts parked: today's path owns the wheels
    o = f.tick(5, 5, 0, 0);
    CHECK(o.mode == Mode::Torque);
    for (int i = 0; i < 20; ++i)
        o = f.tick(0, 0, 0, 0);
    CHECK(f.loop.mode() == Mode::Torque); // not yet: 200 ms
    for (int i = 0; i < 40; ++i)
        o = f.tick(0, 0, 0, 0);
    CHECK(f.loop.mode() == Mode::Park && !o.torque());
    CHECK(f.loop.parks() == 1);
}

// Stale frames: feedback off and the current ramps to 0; lost frames: fallback; then recovery.
static void staleAndLost()
{
    Feeder f;
    Output o;
    for (int i = 0; i < 100; ++i)
        o = f.tick(30, 30, 10, 10);
    const float before = o.amps[0];
    CHECK(before > 5.0f);
    // Frames stop: age grows 5 ms per tick.
    Inputs in = f.in;
    float prev = before;
    bool sawHold = false;
    for (int i = 0; i < 40; ++i)
    {
        f.ms += 5;
        in.nowMs = f.ms;
        in.age[0] += 5;
        in.age[1] += 5;
        o = f.loop.update(in);
        if (o.mode == Mode::Hold)
        {
            sawHold = true;
            CHECK(std::fabs(o.amps[0]) <= std::fabs(prev) + 1e-4f); // only ever down
            prev = o.amps[0];
        }
        if (in.age[0] > 150)
            CHECK(o.mode == Mode::Fallback && !o.torque());
    }
    CHECK(sawHold);
    CHECK(f.loop.fallbacks() == 1);
    // Frames come back: 100 ms fresh before torque again, starting from the reported current.
    in.motorA[0] = in.motorA[1] = 4.0f; // power-signed, wheel forward: +4 A torque
    int ticks = 0;
    do
    {
        f.ms += 5;
        in.nowMs = f.ms;
        in.age[0] = in.age[1] = 3;
        ++in.frames[0];
        ++in.frames[1];
        o = f.loop.update(in);
        ++ticks;
    } while (o.mode == Mode::Fallback && ticks < 100);
    CHECK(o.mode == Mode::Torque && ticks >= 20 && ticks <= 22);
    CHECK(std::fabs(o.amps[0] - 4.0f) <= 2.0f + 1e-4f); // slew from the reported 4 A, no step
}

// One-frame dropout to 0 at 20 RPM: the estimate moves at most obsGain x glitchRpm.
static void glitch()
{
    Feeder f;
    for (int i = 0; i < 200; ++i)
        f.tick(20, 20, 20, 20);
    const float est = f.loop.estimate(0);
    f.tick(20, 20, 20, 20);
    f.tick(20, 20, 20, 20);
    f.tick(20, 20, 20, 20);
    Output o = f.tick(20, 20, 0, 20); // the new frame reads 0 on the left
    (void)o;
    CHECK(f.loop.glitches() >= 1);
    CHECK(est - f.loop.estimate(0) <= f.loop.tuning().obsGain * f.loop.tuning().glitchRpm + 1.0f);
}

// Closed loop against the chair model.
struct Run
{
    plant::Chair ch;
    Loop loop;
    explicit Run(const Tuning &t) : loop(t) {}
    Output step(float refL, float refR)
    {
        Inputs in;
        in.dt = 0.005f;
        in.nowMs = ch.ms + 1000;
        in.ref[0] = refL;
        in.ref[1] = refR;
        in.meas[0] = ch.frameRpm[0];
        in.meas[1] = ch.frameRpm[1];
        in.age[0] = ch.age(0);
        in.age[1] = ch.age(1);
        in.frames[0] = ch.frames[0];
        in.frames[1] = ch.frames[1];
        in.motorA[0] = ch.reportedA(0);
        in.motorA[1] = ch.reportedA(1);
        const Output o = loop.update(in);
        for (int w = 0; w < 2; ++w)
        {
            if (o.torque())
                ch.vesc[w].command(plant::Cmd::Current, o.amps[w]);
            else
                ch.vesc[w].command(plant::Cmd::Speed, w ? refR : refL); // the RPM path (still wheels here)
        }
        for (int k = 0; k < 5; ++k)
            ch.step();
        return o;
    }
};

// A reference ramp like the forward smoother's (117 RPM/s cap).
static float ramp(float from, float to, double t, double rate = 117.0)
{
    const double d = to - from;
    const double moved = rate * t;
    return static_cast<float>(std::fabs(d) <= moved ? to : from + (d > 0 ? moved : -moved));
}

static void closedLoop()
{
    Tuning full;
    full.driveMaxA = 32.68f;
    // 1.5 m/s forward, then asked 12 RPM back (Mason's real back lean).
    {
        Run r(full);
        for (int i = 0; i < 800; ++i)
            r.step(ramp(0, 47, i * 0.005), ramp(0, 47, i * 0.005));
        CHECK(std::fabs(r.ch.vm - 47) < 3);
        double tZeroIn = -1, tZeroOut = -1, tBack = -1;
        for (int i = 0; i < 600; ++i)
        {
            const double t = i * 0.005;
            const float ref = ramp(47, -12, t);
            r.step(ref, ref);
            if (tZeroIn < 0 && r.ch.vm <= 3)
                tZeroIn = t;
            if (tZeroIn >= 0 && tZeroOut < 0 && r.ch.vm < -3)
                tZeroOut = t;
            if (tBack < 0 && r.ch.vm <= -6)
                tBack = t;
        }
        std::printf("fwdbackS: zero %.2f..%.2f (dwell %.2f s), half the ask back at %.2f s\n", tZeroIn, tZeroOut,
                    tZeroOut - tZeroIn, tBack);
        CHECK(tZeroIn > 0 && tZeroOut - tZeroIn < 0.30); // today: 0.45 s (model), 0.45-1.1 s on the chair
        CHECK(tBack > 0 && tBack < 1.6);
        CHECK(std::fabs(r.ch.vm + 12) < 3);
        CHECK(r.loop.signSuspects() == 0 && r.loop.diverges() == 0);
    }
    // 1.5 m/s -> stop, then parked with no chatter.
    {
        Run r(full);
        for (int i = 0; i < 800; ++i)
            r.step(ramp(0, 47, i * 0.005), ramp(0, 47, i * 0.005));
        double tStop = -1, minV = 0;
        for (int i = 0; i < 600; ++i)
        {
            const double t = i * 0.005;
            const float ref = ramp(47, 0, t);
            r.step(ref, ref);
            if (tStop < 0 && r.ch.vm <= 1)
                tStop = t;
            if (tStop >= 0)
                minV = std::fmin(minV, r.ch.vm);
        }
        std::printf("stop from 1.5 m/s: %.2f s, rolled back to %.2f RPM\n", tStop, minV);
        CHECK(tStop > 0 && tStop < 1.15); // today: 1.41 s (model)
        CHECK(minV > -2.0);                // no reverse creep after the stop
        CHECK(r.loop.mode() == Mode::Park);
    }
    // Spin on the spot from rest to 62 RPM a side (240 deg/s), then straight into the other way.
    {
        Run r(full);
        const double y0 = r.ch.yawDeg;
        double t90 = -1;
        for (int i = 0; i < 300; ++i)
        {
            const float d = ramp(0, 62, i * 0.005, 300.0); // the pivot turn rate, 300 RPM/s
            r.step(d, -d);
            if (t90 < 0 && r.ch.yawDeg - y0 >= 90)
                t90 = i * 0.005;
        }
        std::printf("spin: 90 deg at %.2f s, DIFF %.1f RPM after 1.5 s\n", t90, r.ch.vd);
        CHECK(t90 > 0 && t90 < 0.65); // hand: 0.46-0.52 s
        CHECK(std::fabs(r.ch.vd - 62) < 4);
        double tIn = -1, tOut = -1;
        for (int i = 0; i < 300; ++i)
        {
            const float d = ramp(62, -62, i * 0.005, 300.0);
            r.step(d, -d);
            if (tIn < 0 && std::fabs(r.ch.vd) <= 3)
                tIn = i * 0.005;
            if (tIn >= 0 && tOut < 0 && r.ch.vd < -3)
                tOut = i * 0.005;
        }
        std::printf("flip: %.3f s within +-3 RPM\n", tOut - tIn);
        CHECK(tIn > 0 && tOut - tIn < 0.10); // hand: 0.04-0.08 s
        CHECK(r.loop.signSuspects() == 0 && r.loop.diverges() == 0);
    }
    // Brian: 30% heavier than the fit. Still converges, no divergence events.
    {
        Run r(full);
        r.ch.massScale = 1.3;
        for (int i = 0; i < 1200; ++i)
        {
            const double t = i * 0.005;
            const float ref = t < 2.0 ? ramp(0, 47, t) : ramp(47, -16, t - 2.0);
            r.step(ref, ref);
        }
        CHECK(std::fabs(r.ch.vm + 16) < 3);
        CHECK(r.loop.diverges() == 0 && r.loop.signSuspects() == 0);
    }
}

// The battery drops off the bus (2026-12-08 19:27:08, 21:20:18: 41-58 V): the
// VESCs cut our current to nothing for 300 ms, then deliver again. The loop must
// notice, hold its integrators, and come back at the slew rate, not as a step.
static void busDropout()
{
    Tuning full;
    full.driveMaxA = 32.68f;
    Run r(full);
    for (int i = 0; i < 800; ++i)
        r.step(ramp(0, 30, i * 0.005), ramp(0, 30, i * 0.005));
    const float intBefore = r.loop.integratorMean();
    for (auto &v : r.ch.vesc)
        v.p.driveA = v.p.brakeA = 0.0; // bus out of range: the VESC gives nothing
    for (int i = 0; i < 60; ++i)       // 300 ms, still asked for 30 RPM
        r.step(30, 30);
    CHECK(r.loop.vescLimits() >= 1 && r.loop.vescLimited());
    // Held, not wound up (the error grew while the chair coasted).
    CHECK(std::fabs(r.loop.integratorMean() - intBefore) < 1.0f);
    for (auto &v : r.ch.vesc)
        v.p = plant::VescParams();
    float last = r.loop.lastAmps(0);
    float biggest = 0;
    for (int i = 0; i < 200; ++i)
    {
        r.step(30, 30);
        biggest = std::fmax(biggest, std::fabs(r.loop.lastAmps(0) - last));
        last = r.loop.lastAmps(0);
    }
    std::printf("bus dropout: limited episodes %u, largest current step after %.1f A per tick, back at %.1f RPM\n",
                r.loop.vescLimits(), biggest, r.ch.vm);
    CHECK(biggest <= full.slewAps * 0.005f + 1e-3f);
    CHECK(std::fabs(r.ch.vm - 30) < 3);
    CHECK(!r.loop.vescLimited());
}

// A wheel whose current sign is wrong: the log-only monitor reports it.
// (The loop then pushes that wheel the wrong way at its limit: the bench sign
// check below is what keeps such a chair from ever being ridden.)
static void wrongSign()
{
    Run r{Tuning()};
    r.ch.invert[1] = true;
    uint32_t firstMs = 0;
    for (int i = 0; i < 200 && !firstMs; ++i)
    {
        r.step(20, 20);
        if (r.loop.signSuspects())
            firstMs = (i + 1) * 5;
    }
    std::printf("wrong sign on the right wheel: sign-suspect after %u ms (wheel R at %.1f RPM)\n", firstMs,
                r.ch.wheel(1));
    // About 0.8 s and 1 m/s the wrong way (2026-12-08 model): too late to be a
    // protection, which is why it only logs and why the bench check exists.
    CHECK(firstMs > 0 && firstMs <= 1000);
    CHECK(r.loop.lastSignSuspectWheel() == 1);
}

// Wheels off with the bench tuning: a 0 -> 60 RPM step settles without ringing.
static void benchLoop()
{
    Run r(torque::benchTuning());
    r.ch.wheelsOff();
    double peak = 0, t90 = -1;
    for (int i = 0; i < 600; ++i)
    {
        r.step(60, 60);
        peak = std::fmax(peak, r.ch.wheel(0));
        if (t90 < 0 && r.ch.wheel(0) >= 54)
            t90 = i * 0.005;
    }
    std::printf("bench step 0->60: t90 %.2f s, peak %.1f RPM, end %.1f\n", t90, peak, r.ch.wheel(0));
    CHECK(t90 > 0 && t90 < 1.0);
    CHECK(peak < 60 * 1.2);
    CHECK(std::fabs(r.ch.wheel(0) - 60) < 3 && std::fabs(r.ch.wheel(1) - 60) < 3);
}

// The bench sign check, against the wheels-off model.
static int signCheck(bool invertRight)
{
    plant::Chair ch;
    ch.wheelsOff();
    ch.invert[1] = invertRight;
    torque::SignCheck sc;
    bench::Inputs in;
    in.mode = common::DISARM;
    in.requested = true;
    for (int i = 0; i < 25; ++i)
        ch.step(); // first frames
    in.fresh[0] = in.fresh[1] = true;
    in.nowMs = ch.ms;
    CHECK(sc.start(in));
    for (int i = 0; i < 4000 && sc.active(); ++i)
    {
        in.nowMs = ch.ms;
        in.rpm[0] = ch.frameRpm[0];
        in.rpm[1] = ch.frameRpm[1];
        const auto o = sc.update(in);
        if (sc.hasLine())
        {
            std::printf("  %s", sc.line());
            sc.popLine();
        }
        for (int w = 0; w < 2; ++w)
        {
            if (o.cmd == torque::SignCheck::Cmd::Current)
                ch.vesc[w].command(plant::Cmd::Current, o.value);
            else if (o.cmd == torque::SignCheck::Cmd::Brake)
                ch.vesc[w].command(plant::Cmd::Brake, o.value);
            else
                ch.vesc[w].command(plant::Cmd::Current, 0.0);
        }
        for (int k = 0; k < 5; ++k)
            ch.step();
    }
    CHECK(!sc.active());
    return sc.passed() ? 1 : 0;
}

static void benchSign()
{
    CHECK(signCheck(false) == 1);
    CHECK(signCheck(true) == 0);
    // Refused when seated, like the bench.
    torque::SignCheck sc;
    bench::Inputs in;
    in.mode = common::DISARM;
    in.seated = true;
    in.fresh[0] = in.fresh[1] = true;
    CHECK(!sc.start(in) && sc.failed());
}

int main()
{
    std::setvbuf(stdout, nullptr, _IONBF, 0); // results survive a failed assert
    signs();
    limits();
    runawayGuards();
    park();
    staleAndLost();
    glitch();
    closedLoop();
    busDropout();
    wrongSign();
    benchLoop();
    benchSign();
    std::printf("torque_loop: %d checks passed\n", checks);
    return 0;
}
