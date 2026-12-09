// Option B simulator (docs/tuning-options/OPTION-B-torque.md): the manoeuvres
// of the 2026-12-08 targets table, run through the REAL firmware pieces (the
// forward RPM smoother, the turn smoother, the stop-band guard and hold/reverse
// brake as main.cpp uses them, and torque_loop.h) against the chair model in
// tests/native/chair_plant.h. Prints one row per controller and manoeuvre.
//
// Build and run (Windows, zig from `uv tool install ziglang`):
//   zig c++ -std=c++17 -O2 -I src -I tests/native tools/option_b/sim.cpp -o .pio/optb_sim.exe
//   .pio\optb_sim.exe            (all controllers)
//   .pio\optb_sim.exe trace B fwdback   (a 5 ms CSV trace of one run)
//
// Controllers:
//   today  the RPM path as on d655fff7..fixes-6: smoother -> guard -> hold brake
//          (24 A, 0.75 A/RPM), reverse brake (24 A, on the ask), VESC speed loop
//          kp 0.012 ki 0.006, min ERPM 150.
//   B0     VESC settings only: kp 0.03 ki 0.03 (2.5x), min ERPM 100, the
//          Teensy's hold brake and reverse brake set to 0, so a held wheel is
//          braked by the speed loop's current (no fade) down to the 8 RPM floor.
//   B0h    as B0 but keeping today's hold and reverse brake.
//   B      Option B: torque_loop.h with its default tuning (first-ride limits: 20 A drive, 24 A brake).
//   Bfull  Option B at the VESC's own limits (32.68 A drive, 24 A brake).
//   Bbrian Bfull with a rider 30% heavier than the fit (Brian).

#include "chair_plant.h"
#include "lean_wheel_targets.h"
#include "rpm_setpoint_pid.h"
#include "stop_band_guard.h"
#include "torque_loop.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>

using plant::Chair;
using plant::Cmd;

struct Ctl
{
    const char *name;
    bool torque;
    double kp, ki, minRpm; // VESC speed loop (A/RPM, A/RPM.s, RPM)
    float holdMaxA, holdGain, reverseA;
    float driveA, brakeA;
    double mass;
    float kpMean = 0, kpDiff = 0; // Option B gain overrides (0 = torque_loop.h default)
    double vescNoise = 0.0;       // RPM of noise on the VESC's own speed estimate (hall-based near 0)
};

static const Ctl Controllers[] = {
    {"today", false, 1.14, 0.57, 2.58, 24.0f, 0.75f, 24.0f, 0, 0, 1.0},
    {"B0", false, 2.85, 2.85, 1.72, 0.0f, 0.75f, 0.0f, 0, 0, 1.0},
    {"B0h", false, 2.85, 2.85, 1.72, 24.0f, 0.75f, 24.0f, 0, 0, 1.0},
    {"B", true, 0, 0, 0, 0, 0, 0, 20.0f, 24.0f, 1.0},
    {"Bfull", true, 0, 0, 0, 0, 0, 0, 32.68f, 24.0f, 1.0},
    {"Bbrian", true, 0, 0, 0, 0, 0, 0, 32.68f, 24.0f, 1.3},
    // Sensitivity: B0 with half the gain raise; B0 with 1.5 RPM of hall noise
    // in the VESC's own speed (unknown on the chair: 0 above); Option B stiffer.
    {"B0x2", false, 2.28, 1.14, 1.72, 0.0f, 0.75f, 0.0f, 0, 0, 1.0},
    {"B0noisy", false, 2.85, 2.85, 1.72, 0.0f, 0.75f, 0.0f, 0, 0, 1.0, 0, 0, 1.5},
    {"todayNs", false, 1.14, 0.57, 2.58, 24.0f, 0.75f, 24.0f, 0, 0, 1.0, 0, 0, 1.5},
    {"Bstiff", true, 0, 0, 0, 0, 0, 0, 32.68f, 24.0f, 1.0, 4.0f, 2.0f},
};

// A manoeuvre: the rider's wheel asks (RPM) from t = 0, after a warm-up.
struct Scenario
{
    const char *name;
    float warmL, warmR; // ask during the 4 s warm-up (from rest)
    float askL, askR;   // ask from t = 0
    float pivot;        // pivot weight for the turn smoother's rate (0..1)
    double runS;
};

static const Scenario Scenarios[] = {
    {"fwdback", 47.0f, 47.0f, -25.0f, -25.0f, 0.0f, 3.0},  // 1.5 m/s -> 0.8 m/s back
    {"restback", 0.0f, 0.0f, -25.0f, -25.0f, 0.0f, 2.5},   // standstill -> back
    {"fwdbackS", 47.0f, 47.0f, -12.0f, -12.0f, 0.0f, 3.0}, // the same with Mason's real back lean (7-20 RPM)
    {"restbackS", 0.0f, 0.0f, -12.0f, -12.0f, 0.0f, 2.5},
    {"stop", 47.0f, 47.0f, 0.0f, 0.0f, 0.0f, 3.0},         // 1.5 m/s -> stop
    {"spin", 0.0f, 0.0f, 62.0f, -62.0f, 1.0f, 1.5},        // 180 on the spot (240 deg/s = 62 RPM)
    {"flip", 62.0f, -62.0f, -62.0f, 62.0f, 1.0f, 1.5},     // left spin straight into right spin
};

struct Result
{
    double tStop = -1, zeroDwell = -1, tBack05 = -1, peakBack = 0;
    double t90 = -1, t180 = -1, peakDegS = 0, tSpin90 = -1, flipDwell = -1, tFlip90 = -1;
    double maxJerk = 0, chatterA = 0, overshoot = 0;
    uint32_t glitches = 0, suspects = 0, diverges = 0;
};

// Replay: the rider's asks from a logged ride (targetL/R and pivot, LEAN rows).
struct AskRow
{
    double t;
    float l, r, pivot;
};
static std::vector<AskRow> replayRows;
static std::vector<float> lagRef[2], lagWheel[2]; // every 20 ms: MEAN/DIFF of the reference and of the wheels
static std::vector<float> wheelEvery20[2];          // every 20 ms: true L/R wheel RPM (for the jolt count)

static Result run(const Ctl &c, const Scenario &s, FILE *trace)
{
    Chair ch;
    ch.massScale = c.mass;
    for (auto &v : ch.vesc)
    {
        v.p.kpA = c.kp ? c.kp : v.p.kpA;
        v.p.kiA = c.ki ? c.ki : v.p.kiA;
        v.p.minRpm = c.minRpm ? c.minRpm : v.p.minRpm;
    }
    RPMSetpointPID pidL(RPMSetpointPID::defaultTuning()), pidR(RPMSetpointPID::defaultTuning());
    leantargets::TurnSmoother turn;
    stopguard::Wheel guard[2];
    torque::Tuning tt;
    if (c.torque)
    {
        tt.driveMaxA = c.driveA;
        tt.brakeMaxA = c.brakeA;
        if (c.kpMean > 0)
        {
            tt.kiMean *= c.kpMean / tt.kpMean;
            tt.kpMean = c.kpMean;
        }
        if (c.kpDiff > 0)
        {
            tt.kiDiff *= c.kpDiff / tt.kpDiff;
            tt.kpDiff = c.kpDiff;
        }
    }
    for (auto &v : ch.vesc)
        v.speedNoise = c.vescNoise;
    torque::Loop loop(tt);
    const float fullRPM = common::MAX_SPEED * common::LINEAR_TO_RPM;
    const int warmMs = 4000;
    const bool replay = !std::strcmp(s.name, "replay");
    const int total = replay ? static_cast<int>(replayRows.back().t * 1000) : warmMs + static_cast<int>(s.runS * 1000);
    size_t row = 0;
    for (int k = 0; k < 2; ++k)
    {
        lagRef[k].clear();
        lagWheel[k].clear();
        wheelEvery20[k].clear();
    }
    Result r;
    double prevAcc = 0, prevVm = 0, yaw0 = 0;
    bool crossed = false, inZero = false;
    double zeroIn = -1, crossT = -1;
    double flipIn = -1;
    double chatterSum = 0;
    int chatterN = 0;
    for (int ms = 0; ms < total; ++ms)
    {
        const double tTick = (ms - warmMs) / 1000.0;
        if (ms % 5 == 0)
        {
            const bool warm = !replay && ms < warmMs;
            float askL = warm ? s.warmL : s.askL, askR = warm ? s.warmR : s.askR;
            float pivotW = s.pivot;
            if (replay)
            {
                while (row + 1 < replayRows.size() && replayRows[row + 1].t * 1000 <= ms)
                    ++row;
                askL = replayRows[row].l;
                askR = replayRows[row].r;
                pivotW = replayRows[row].pivot;
            }
            const float dt = 0.005f;
            const uint32_t now = static_cast<uint32_t>(ms);
            const float measL = ch.frameRpm[0], measR = ch.frameRpm[1];
            const float fwdT = 0.5f * (askL + askR);
            const float fwd = 0.5f * (pidL.smoothRPM(fwdT, dt, common::MAX_SPEED, common::MAX_ACCEL) +
                                      pidR.smoothRPM(fwdT, dt, common::MAX_SPEED, common::MAX_ACCEL));
            const float rate = common::LEAN_TURN_MAX_RATE_RPM_S +
                               pivotW * (common::LEAN_PIVOT_RATE_DEFAULT_RPM_S - common::LEAN_TURN_MAX_RATE_RPM_S);
            const float tr = turn.update(0.5f * (askL - askR), dt, now, common::LEAN_TURN_TAU_S, rate);
            const float measMean = 0.5f * (measL + measR);
            const float mean = fminf(fmaxf(fwd, measMean - common::MAX_RPM_COMMAND_DIFF),
                                     measMean + common::MAX_RPM_COMMAND_DIFF);
            const float wantL = fminf(fmaxf(mean + tr, -fullRPM), fullRPM);
            const float wantR = fminf(fmaxf(mean - tr, -fullRPM), fullRPM);
            bool useTorque = false;
            if (c.torque)
            {
                torque::Inputs in;
                in.dt = dt;
                in.nowMs = now;
                in.ref[0] = wantL;
                in.ref[1] = wantR;
                in.meas[0] = measL;
                in.meas[1] = measR;
                in.age[0] = ch.age(0);
                in.age[1] = ch.age(1);
                in.frames[0] = ch.frames[0];
                in.frames[1] = ch.frames[1];
                in.motorA[0] = ch.reportedA(0);
                in.motorA[1] = ch.reportedA(1);
                const torque::Output o = loop.update(in);
                if (o.torque())
                {
                    useTorque = true;
                    ch.vesc[0].command(Cmd::Current, o.amps[0]);
                    ch.vesc[1].command(Cmd::Current, o.amps[1]);
                    guard[0].reset();
                    guard[1].reset();
                }
            }
            if (!useTorque)
            {
                // main.cpp setMotorPower, from the guard on.
                const bool fresh0 = ch.age(0) <= 100, fresh1 = ch.age(1) <= 100;
                const float gL = guard[0].apply(wantL, measL, fresh0);
                const float gR = guard[1].apply(wantR, measR, fresh1);
                const bool sameWay = wantL * wantR > 0.0f;
                const float askMean = 0.5f * (askL + askR);
                const bool askReverse = askL * askR > 0.0f && askL * measL < 0.0f && askR * measR < 0.0f &&
                                        guard[0].rolling() && guard[1].rolling();
                const float askAmps = askReverse ? fminf(c.reverseA, c.holdMaxA) *
                                                       fminf(fabsf(askMean) / (common::REVERSE_BRAKE_FULL_ASK * fullRPM), 1.0f)
                                                 : 0.0f;
                const float g[2] = {gL, gR}, want[2] = {wantL, wantR}, meas[2] = {measL, measR};
                for (int w = 0; w < 2; ++w)
                {
                    float amps = guard[w].engaged() ? stopguard::holdBrakeAmps(want[w], meas[w], c.holdGain, c.holdMaxA) : 0.0f;
                    if (guard[w].engaged() && c.holdMaxA > 0.0f && sameWay)
                        amps = stopguard::reverseBrakeAmps(amps, want[w], meas[w], c.reverseA, c.holdMaxA);
                    if (askAmps > amps)
                        amps = askAmps;
                    if (amps > 0.0f)
                        ch.vesc[w].command(Cmd::Brake, amps);
                    else
                        ch.vesc[w].command(Cmd::Speed, g[w]);
                }
            }
            if (replay && ms % 20 == 0)
            {
                lagRef[0].push_back(0.5f * (wantL + wantR));
                lagRef[1].push_back(0.5f * (wantL - wantR));
                lagWheel[0].push_back(static_cast<float>(ch.vm));
                lagWheel[1].push_back(static_cast<float>(ch.vd));
                wheelEvery20[0].push_back(static_cast<float>(ch.wheel(0)));
                wheelEvery20[1].push_back(static_cast<float>(ch.wheel(1)));
            }
            if (trace && !warm)
                std::fprintf(trace, "%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s\n", tTick, wantL, wantR, ch.wheel(0),
                             ch.wheel(1), measL, measR, ch.vesc[0].iq, ch.vesc[1].iq,
                             c.torque ? torque::modeName(loop.mode()) : "rpm");
        }
        ch.step();
        if (replay)
            continue;
        if (ms < warmMs)
        {
            yaw0 = ch.yawDeg;
            prevVm = ch.vm;
            continue;
        }
        const double t = (ms + 1 - warmMs) / 1000.0;
        // Jerk of the mean, m/s3, from 10 ms differences.
        if (ms % 10 == 0)
        {
            const double acc = (ch.vm - prevVm) / 0.01 * plant::rpmToMs;
            if (t > 0.02)
                r.maxJerk = std::fmax(r.maxJerk, std::fabs(acc - prevAcc) / 0.01);
            prevAcc = acc;
            prevVm = ch.vm;
        }
        const double vm = ch.vm, vd = ch.vd;
        const bool fromRest = !std::strncmp(s.name, "restback", 8);
        // "0.5 m/s back" for a full ask; half the ask for Mason's small one.
        const double backRpm = std::fabs(s.askL) >= 20.0f ? 0.5 / plant::rpmToMs : 0.5 * std::fabs(s.askL);
        if (!std::strncmp(s.name, "fwdback", 7) || !std::strcmp(s.name, "stop") || fromRest)
        {
            if (r.tStop < 0 && vm <= 3.0 && !fromRest)
                r.tStop = t;
            if (!inZero && std::fabs(vm) <= 3.0 && zeroIn < 0 && !fromRest)
            {
                inZero = true;
                zeroIn = t;
            }
            if (inZero && std::fabs(vm) > 3.0)
            {
                inZero = false;
                r.zeroDwell = t - zeroIn;
            }
            if (!crossed && vm <= 0.0)
            {
                crossed = true;
                crossT = t;
            }
            if (crossed && r.tBack05 < 0 && vm <= -backRpm)
                r.tBack05 = t - (fromRest ? 0.0 : crossT);
            r.peakBack = std::fmin(r.peakBack, vm * plant::rpmToMs);
            if (!std::strcmp(s.name, "stop") && t > 1.0)
            {
                r.overshoot = std::fmin(r.overshoot, vm);
                if (t > 2.0)
                {
                    chatterSum += ch.vesc[0].iq * ch.vesc[0].iq;
                    ++chatterN;
                }
            }
        }
        else
        {
            const double degS = 2.0 * vd * plant::rpmToMs / plant::trackM * 57.29578;
            const double yaw = ch.yawDeg - yaw0;
            if (!std::strcmp(s.name, "spin"))
            {
                if (r.t90 < 0 && yaw >= 90)
                    r.t90 = t;
                if (r.t180 < 0 && yaw >= 180)
                    r.t180 = t;
                if (r.tSpin90 < 0 && vd >= 0.9 * 62)
                    r.tSpin90 = t;
                r.peakDegS = std::fmax(r.peakDegS, degS);
            }
            else
            {
                if (flipIn < 0 && std::fabs(vd) <= 3.0)
                    flipIn = t;
                if (flipIn >= 0 && r.flipDwell < 0 && vd < -3.0)
                    r.flipDwell = t - flipIn;
                if (r.tFlip90 < 0 && vd <= -0.9 * 62)
                    r.tFlip90 = t;
            }
        }
    }
    if (inZero)
        r.zeroDwell = s.runS - zeroIn; // never left
    r.chatterA = chatterN ? std::sqrt(chatterSum / chatterN) : 0;
    r.glitches = loop.glitches();
    r.suspects = loop.signSuspects();
    r.diverges = loop.diverges();
    return r;
}

static void cell(double v, const char *fmt = "%6.2f")
{
    if (v < 0)
        std::printf("  never");
    else
        std::printf(fmt, v);
    std::printf(" ");
}

// Best lag (ms, 20 ms steps) of b behind a, and the rms difference at that lag.
static void bestLag(const std::vector<float> &a, const std::vector<float> &b, int &lagMs, double &rms)
{
    double best = 1e30;
    lagMs = 0;
    for (int lag = 0; lag < 30; ++lag)
    {
        double e = 0;
        size_t n = 0;
        for (size_t i = 0; i + lag < a.size() && i + lag < b.size(); ++i, ++n)
            e += (a[i] - b[i + lag]) * (a[i] - b[i + lag]);
        if (n && e / n < best)
        {
            best = e / n;
            lagMs = lag * 20;
        }
    }
    rms = std::sqrt(best);
}

static bool loadReplay(const char *path)
{
    std::ifstream f(path);
    std::string line;
    if (!std::getline(f, line))
        return false;
    std::vector<std::string> head;
    {
        std::stringstream ss(line);
        std::string h;
        while (std::getline(ss, h, ','))
            head.push_back(h);
    }
    auto col = [&](const char *n) {
        for (size_t i = 0; i < head.size(); ++i)
            if (head[i] == n)
                return static_cast<int>(i);
        return -1;
    };
    const int ct = col("time_ms"), cm = col("mode"), cl = col("targetL"), cr = col("targetR"), cp = col("pivot");
    double t0 = -1;
    while (std::getline(f, line))
    {
        std::vector<std::string> v;
        std::stringstream ss(line);
        std::string x;
        while (std::getline(ss, x, ','))
            v.push_back(x);
        if (static_cast<int>(v.size()) <= cp || v[cm] != "LEAN")
            continue;
        const double t = std::atof(v[ct].c_str()) / 1000.0;
        if (t0 < 0)
            t0 = t;
        replayRows.push_back({t - t0, static_cast<float>(std::atof(v[cl].c_str())),
                              static_cast<float>(std::atof(v[cr].c_str())), static_cast<float>(std::atof(v[cp].c_str()))});
    }
    return replayRows.size() > 10;
}

int main(int argc, char **argv)
{
    if (argc >= 3 && !std::strcmp(argv[1], "replay"))
    {
        if (!loadReplay(argv[2]))
        {
            std::printf("no LEAN rows in %s\n", argv[2]);
            return 1;
        }
        // Note: LEAN rows are joined end to end; a DISARM gap becomes a jump in the ask.
        std::printf("replay %s: %.0f s of LEAN asks. Lag of the wheels behind the reference (what the RPM path\n"
                    "would send before its guard), best fit in 20 ms steps, and the rms error at that lag.\n",
                    argv[2], replayRows.back().t);
        static const Scenario rs = {"replay", 0, 0, 0, 0, 0, 0};
        for (const Ctl &c : Controllers)
        {
            const Result r = run(c, rs, nullptr);
            int lm, ld;
            double em, ed;
            bestLag(lagRef[0], lagWheel[0], lm, em);
            bestLag(lagRef[1], lagWheel[1], ld, ed);
            // Jolts as the 2026-12-08 README counts them: 300 RPM/s or more between two
            // ~50 ms rows, per wheel, per minute (here samples 60 ms apart).
            int jolts = 0;
            for (int w = 0; w < 2; ++w)
                for (size_t i = 3; i < wheelEvery20[w].size(); i += 3)
                    if (std::fabs(wheelEvery20[w][i] - wheelEvery20[w][i - 3]) / 0.06 >= 300.0)
                        ++jolts;
            std::printf("%-8s MEAN lag %3d ms rms %5.1f RPM | DIFF lag %3d ms rms %5.1f RPM | jolts/min %5.1f | glitches %u sus %u div %u\n",
                        c.name, lm, em, ld, ed, jolts * 60.0 / replayRows.back().t, r.glitches, r.suspects, r.diverges);
        }
        return 0;
    }
    if (argc >= 4 && !std::strcmp(argv[1], "trace"))
    {
        for (const Ctl &c : Controllers)
            for (const Scenario &s : Scenarios)
                if (!std::strcmp(c.name, argv[2]) && !std::strcmp(s.name, argv[3]))
                {
                    std::printf("t,refL,refR,vL,vR,measL,measR,iL,iR,mode\n");
                    run(c, s, stdout);
                    return 0;
                }
        std::printf("unknown controller or scenario\n");
        return 1;
    }
    std::printf("fwdback: 1.5 m/s, ask 0.8 m/s back. S = Mason's real back lean, 12 RPM (0.38 m/s); 'back' = half of it.\n");
    std::printf("restback: standstill, the same asks. stop: 1.5 m/s, ask 0. spin: 62 RPM pivot from rest. flip: +62 -> -62.\n");
    std::printf("Seconds from the change of ask; zero = time within +-3 RPM; back = from crossing 0 (fwdback) or from the ask (restback).\n\n");
    std::printf("%-7s| fwdback: stop  zero   back  pkBk  jerk| fwdbackS: zero  back| restback: full    S  | stop:  stop under chatA| spin: t90   t180  peak   t90%%| flip: dwell t90%% | glitches\n", "");
    for (const Ctl &c : Controllers)
    {
        Result r[7];
        for (int i = 0; i < 7; ++i)
            r[i] = run(c, Scenarios[i], nullptr);
        const Result &fb = r[0], &rb = r[1], &fbs = r[2], &rbs = r[3], &st = r[4], &sp = r[5], &fl = r[6];
        std::printf("%-7s|        ", c.name);
        cell(fb.tStop);
        cell(fb.zeroDwell);
        cell(fb.tBack05);
        cell(-fb.peakBack);
        cell(fb.maxJerk, "%5.0f");
        std::printf("|         ");
        cell(fbs.zeroDwell);
        cell(fbs.tBack05);
        std::printf("|         ");
        cell(rb.tBack05);
        cell(rbs.tBack05);
        std::printf("|      ");
        cell(st.tStop);
        cell(-st.overshoot, "%5.1f");
        cell(st.chatterA, "%5.1f");
        std::printf("|      ");
        cell(sp.t90);
        cell(sp.t180);
        cell(sp.peakDegS, "%5.0f");
        cell(sp.tSpin90);
        std::printf("|      ");
        cell(fl.flipDwell);
        cell(fl.tFlip90);
        uint32_t g = 0, su = 0, dv = 0;
        for (const Result &x : r)
        {
            g += x.glitches;
            su += x.suspects;
            dv += x.diverges;
        }
        std::printf("| %u sus=%u div=%u\n", g, su, dv);
    }
    return 0;
}
