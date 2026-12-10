// Host test for spin_exit.h: the forward-moving wheel keeps accelerating when a
// spin in place ends straight into a forward ask (ride 7, 2026-12-09 19:47:41).
// Sim mirrors setMotorPower's non-yaw path (main.cpp): forward smoothers, turn
// smoother, the spin-exit re-seat, the mean / per-wheel clamp, the stop guard.
#include <cmath>
#include <cstdio>
#include <vector>

#include "drive_constants.h"
#include "lean_wheel_targets.h"
#include "rpm_setpoint_pid.h"
#include "spin_exit.h"
#include "stop_band_guard.h"

static int failures = 0, total = 0;
static void check(bool ok, const char *what)
{
    ++total;
    if (!ok)
    {
        ++failures;
        std::printf("FAIL: %s\n", what);
    }
}

constexpr float Dt = 0.005f;
constexpr uint32_t DtMs = 5;
constexpr float Diff = common::MAX_RPM_COMMAND_DIFF;

static RPMSetpointPID::Tuning leanTuning()
{
    // The LEAN forward smoother as seeded in main.cpp (lowTau 0.08, kd 0.5, jerk 2500).
    return {0.08f, 0.1f, 0.0f, 0.5f, 0.02f, DriveConstants::MAX_ACCEL, DriveConstants::MAX_ACCEL,
            common::LEAN_FORWARD_JERK_SAVED};
}

struct Sim
{
    bool fix;
    float turnRate;
    RPMSetpointPID pl{leanTuning()}, pr{leanTuning()};
    leantargets::TurnSmoother turn;
    spinexit::SpinExit spin;
    stopguard::Wheel guard[2];
    uint32_t ms = 1000;
    float cmdL = 0, cmdR = 0;   // after the clamp (the "wanted" commands)
    float sentL = 0, sentR = 0; // after the stop guard

    Sim(bool f, float rate = common::LEAN_TURN_MAX_RATE_RPM_S) : fix(f), turnRate(rate) {}

    void step(float tl, float tr, float ml, float mr)
    {
        ms += DtMs;
        if (fix)
        {
            const float pf = 0.5f * (pl.rpm() + pr.rpm());
            const float pt = turn.current(ms);
            const float at = spin.reseatAt(pf + pt, pf - pt, ml, mr, tl, tr);
            if (!std::isnan(at))
            {
                pl.reseat(at);
                pr.reseat(at);
                turn.set(0.0f);
            }
        }
        const float ft = 0.5f * (tl + tr);
        const float f = 0.5f * (pl.smoothRPM(ft, Dt, DriveConstants::MAX_SPEED, DriveConstants::MAX_ACCEL) +
                                pr.smoothRPM(ft, Dt, DriveConstants::MAX_SPEED, DriveConstants::MAX_ACCEL));
        const float t = turn.update(0.5f * (tl - tr), Dt, ms, common::LEAN_TURN_TAU_S, turnRate);
        float l = f + t, r = f - t;
        const bool perWheel = fix && spin.clampPerWheel(l, r, ml, mr, Diff);
        const float mm = 0.5f * (ml + mr);
        const float mean = perWheel ? 0.5f * (l + r) : std::fmin(std::fmax(0.5f * (l + r), mm - Diff), mm + Diff);
        const float half = 0.5f * (l - r);
        cmdL = mean + half;
        cmdR = mean - half;
        sentL = guard[0].apply(cmdL, ml, true);
        sentR = guard[1].apply(cmdR, mr, true);
    }
};

// Runs the same ask/measurement sequence with and without the fix; true if every
// command matched bit for bit.
struct Tick
{
    float tl, tr;
};
static bool identical(const std::vector<Tick> &ticks, float lag = 0.2f)
{
    Sim a(false), b(true);
    float ml = 0, mr = 0;
    for (const Tick &k : ticks)
    {
        a.step(k.tl, k.tr, ml, mr);
        b.step(k.tl, k.tr, ml, mr);
        if (a.sentL != b.sentL || a.sentR != b.sentR || a.cmdL != b.cmdL || a.cmdR != b.cmdR)
            return false;
        ml += lag * (a.sentL - ml); // first-order wheels
        mr += lag * (a.sentR - mr);
    }
    return true;
}
static void hold(std::vector<Tick> &v, float tl, float tr, int n)
{
    for (int i = 0; i < n; ++i)
        v.push_back({tl, tr});
}

// Spin at +58/-83 with the commands settled (wheels on their commands), then
// the targets jump to 116/116 and the wheels' measured speeds stay put (worst
// case: the first 300 ms before they respond). Returns the outer (left) wanted
// commands after the jump.
static std::vector<float> spinExit(Sim &s)
{
    for (int i = 0; i < 600; ++i)
        s.step(58.0f, -83.0f, s.cmdL, s.cmdR);
    const float ml = s.cmdL, mr = s.cmdR;
    std::vector<float> out{s.cmdL};
    for (int i = 0; i < 60; ++i)
    {
        s.step(116.0f, 116.0f, ml, mr);
        out.push_back(s.cmdL);
    }
    return out;
}

int main()
{
    {
        Sim s(true);
        const std::vector<float> outer = spinExit(s);
        check(std::fabs(outer[0] - 58.0f) < 1.0f, "spin settled: outer command at its target");
        bool rises = true;
        for (size_t i = 1; i < outer.size(); ++i)
            rises = rises && outer[i] > outer[i - 1];
        check(rises, "spin exit: outer command rises every tick from the first tick");
        check(outer.back() > outer[0] + 25.0f, "spin exit: outer up >25 RPM in 300 ms (accel-limited)");
        check(s.sentR == -common::STOP_GUARD_FLOOR_RPM, "spin exit: inner wheel still rolling back is held at the guard floor");
        check(s.cmdL <= 58.0f + Diff + 1e-3f, "spin exit: outer never above its own measured + limit");
    }
    {
        Sim s(false); // today's path: the outer wheel stalls or falls
        const std::vector<float> outer = spinExit(s);
        check(outer[30] <= outer[0] + 1.0f, "old path reproduces the frozen outer wheel at +150 ms");
    }
    {
        // Slower turn smoother (a live setting) gives the same: rises every tick.
        Sim s(true, 400.0f);
        const std::vector<float> outer = spinExit(s);
        bool rises = true;
        for (size_t i = 1; i < outer.size(); ++i)
            rises = rises && outer[i] > outer[i - 1];
        check(rises, "spin exit at turn rate 400: outer rises every tick");
    }

    // Everything else is bit-for-bit what it was.
    std::vector<Tick> v;
    hold(v, 116, 116, 400); // straight launch
    hold(v, 0, 0, 400);     // stop
    check(identical(v), "straight launch and stop unchanged");
    v.clear();
    hold(v, -60, -60, 400); // back-up
    hold(v, 0, 0, 300);
    check(identical(v), "back-up unchanged");
    v.clear();
    hold(v, 90, 40, 500); // carve
    hold(v, 40, 90, 500);
    check(identical(v), "carves unchanged");
    v.clear();
    hold(v, 58, -83, 500); // pivot / spin, then spin exit to reverse and to stop
    hold(v, -80, -80, 300);
    hold(v, -83, 58, 500);
    hold(v, 0, 0, 300);
    check(identical(v), "pivots and spin exits into reverse or stop unchanged");
    v.clear();
    for (int i = 0; i < 600; ++i) // slow turn, inside target wobbling through zero
        v.push_back({60.0f, (i / 10) % 2 ? 4.0f : -4.0f});
    check(identical(v), "slow turn with the inside target flickering through zero unchanged");

    std::printf("%d/%d passed\n", total - failures, total);
    return failures ? 1 : 0;
}
