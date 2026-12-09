// Offline replay of the turn layer (Option C, docs/tuning-options/OPTION-C-yaw.md).
//
// Runs the REAL firmware headers (leantargets::shape/balancePivot/TurnSmoother,
// RPMSetpointPID, turnbrake::holdOutside, stopguard, yawturn::Layer) on a two-wheel
// chair model fitted from the 2026-12-08 SD logs, for two turn layers:
//   off = setMotorPower as it is on charles/mason-fixes-6 (YAW_TURN_LAYER false)
//   on  = the yaw layer (YAW_TURN_LAYER true)
// The glue below mirrors main.cpp setMotorPower line for line; when one changes,
// change the other.
//
// Build (Windows, zig as in tools/run_tests.py):
//   zig c++ -std=c++17 -O2 -I src tools/yaw_sim/yaw_sim.cpp -o .pio/yaw_sim.exe
// Run:
//   .pio/yaw_sim.exe scripted [kh]          spot 180, rolling 180, left into right
//   .pio/yaw_sim.exe replay <csv> <t0> <t1> [kh]   Mason's logged speed/turn through both layers
//   .pio/yaw_sim.exe validate <csv> <t0> <t1> [kh]  the model driven by the logged setpoints vs measured
//
// The model (fitted by simulation error on LEAN0018/19/24, 279 windows of 0.6 s
// with wheel difference > 30 RPM; it cuts the 0.6 s prediction error of the half
// difference from 13.3 RPM (no change) to 3.8 RPM):
//   per wheel: VESC speed loop I = kp*(sp - rpm) + ki*integral, kp 1.1 A/RPM,
//   ki 0.5 A/(RPM s), limits +32.7 A driving, -24 A braking (and the 7.5 A
//   battery regen limit as 7.5 * 170 / |rpm|), nothing below min ERPM (5.2
//   wheel RPM setpoint). Brake-current mode: that current against the rotation.
//   d(mean)/dt = km * (IL + IR)/2 - dm * mean    km 2.5 RPM/s per A, dm 0.1/s
//   d(half)/dt = kh * (IL - IR)/2 - dh * half    kh 8 (fit 6.5-8; current
//                regression 5.1), dh 1.0/s
//   status (wheel RPM) every 20 ms, 30 ms old; gyro every 42 ms, 0.945 x the
//   wheel yaw, 0.04 rad/s noise (all from tonight's logs).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <map>
#include <random>

#include "drive_constants.h"
#include "lean_wheel_targets.h"
#include "rpm_setpoint_pid.h"
#include "stop_band_guard.h"
#include "turn_brake_hold.h"
#include "yaw_turn.h"

static const float MetresPerRpm = common::WHEEL_CIRCUMFERENCE_M / 60.0f;
static const float FullRpm = common::MAX_SPEED * 60.0f / common::WHEEL_CIRCUMFERENCE_M;
static const float Deg = 57.29578f;

struct Model
{
    float km = 2.5f, kh = 8.0f, dm = 0.1f, dh = 1.0f, kp = 1.1f, ki = 0.5f;
    float imax = 32.7f, ibrk = 24.0f, minRpm = 5.2f;
    // Robustness: the right wheel's torque x weakR (README 2026-12-08: the right
    // wheel takes about twice as long to pass through zero; 0.6 is a guess).
    float weakR = 1.0f;
};
// Overrides from the command line (key=value): kh, weakR, nogyro=1, and the
// yawturn::Params fields kp, ki, mid, up, down, lead, fbmax, flick.
static Model gModel;
static yawturn::Params gP;
static bool gNoGyro = false;

struct Plant
{
    Model m;
    float L = 0, R = 0, intL = 0, intR = 0, IL = 0, IR = 0;
    float x = 0, y = 0, heading = 0; // middle position m, heading rad (left positive)
    float wheelCurrent(float sp, float rpm, float &integ, float brake, bool braking, float dt)
    {
        if (braking)
        {
            integ = 0;
            const float a = std::fmin(brake, m.ibrk);
            return rpm > 0.5f ? -a : (rpm < -0.5f ? a : 0.0f);
        }
        if (std::fabs(sp) < m.minRpm)
        {
            integ = 0;
            return 0.0f;
        }
        const float e = sp - rpm;
        integ = std::fmax(-m.imax, std::fmin(m.imax, integ + m.ki * e * dt));
        float I = m.kp * e + integ;
        const bool opposing = I * rpm < 0.0f;
        const float lim = opposing ? std::fmin(m.ibrk, 7.5f * 170.0f / std::fmax(std::fabs(rpm), 1.0f)) : m.imax;
        return std::fmax(-lim, std::fmin(lim, I));
    }
    void step(float spL, float spR, float brakeL, float brakeR, bool bL, bool bR, float dt)
    {
        IL = wheelCurrent(spL, L, intL, brakeL, bL, dt);
        IR = wheelCurrent(spR, R, intR, brakeR, bR, dt) * m.weakR;
        float mean = 0.5f * (L + R), half = 0.5f * (L - R);
        mean += dt * (m.km * 0.5f * (IL + IR) - m.dm * mean);
        half += dt * (m.kh * 0.5f * (IL - IR) - m.dh * half);
        L = mean + half;
        R = mean - half;
        // Rolling resistance per wheel, never past zero: 6 RPM/s = 0.19 m/s^2
        // (about 0.02 g, a guess for casters and tyres on a court; without it a
        // wheel under the VESC's minimum setpoint coasts for ever in the model).
        const auto fric = [dt](float &w) { const float d = 6.0f * dt; w = std::fabs(w) <= d ? 0.0f : w - (w > 0 ? d : -d); };
        fric(L);
        fric(R);
        const float yaw = yawturn::yawFromHalf(half, MetresPerRpm) / yawturn::GyroToWheelYaw; // true yaw
        heading += yaw * dt;
        x += mean * MetresPerRpm * std::cos(heading) * dt;
        y += mean * MetresPerRpm * std::sin(heading) * dt;
    }
};

// LeanDriveMode corner mixing (LeanDriveMode.cpp): speed +- turn * authority * 0.75.
static void mixLean(float speed, float turn, float rollingFraction, float &l, float &r)
{
    float f = (std::fabs(rollingFraction) - 0.2f) / (0.5f - 0.2f);
    f = f > 0 ? (f < 1 ? f : 1) : 0;
    const float authority = 0.45f + f * (0.25f - 0.45f);
    const float t = std::fmax(-1.0f, std::fmin(1.0f, turn)) * authority * 0.75f;
    l = std::fmax(-1.0f, std::fmin(1.0f, speed + t));
    r = std::fmax(-1.0f, std::fmin(1.0f, speed - t));
}

struct Controller
{
    bool yawLayer;
    yawturn::Params P;
    // settings as on the chair (DriveSettings.cpp defaults, build d7a8829)
    float carry = 0.8f, crawl = 45.0f, spin = 62.0f, pivotRate = 300.0f, lead = 30.0f, driftGain = 25.0f,
          driftSet = 0.5f, holdGain = 0.75f, holdMax = 24.0f, reverseA = 24.0f;
    float maxRpm = FullRpm; // knob at full
    RPMSetpointPID pidL{{0.08f, 0.1f, 0.0f, 2.0f, 0.02f, common::MAX_ACCEL, common::MAX_ACCEL, 500.0f}};
    RPMSetpointPID pidR{{0.08f, 0.1f, 0.0f, 2.0f, 0.02f, common::MAX_ACCEL, common::MAX_ACCEL, 500.0f}};
    leantargets::TurnSmoother turnSmoother;
    yawturn::Layer layer;
    stopguard::Wheel guard[2];
    float lastSent[2] = {0, 0};
    // outputs
    float spL = 0, spR = 0, brakeL = 0, brakeR = 0;
    bool bL = false, bR = false;
    float targetL = 0, targetR = 0, halfRef = 0;

    void tick(float tL, float tR, float lm, float rm, float gyroL, float gyroR, float leanFwdIn, float dt,
              uint32_t nowMs)
    {
        const float measuredMean = 0.5f * (lm + rm);
        const leantargets::Wheels wheels = leantargets::shape(tL * FullRpm, tR * FullRpm, measuredMean,
                                                              std::fmax(maxRpm, 1.0f), carry, crawl, spin, leanFwdIn,
                                                              driftGain, driftSet);
        targetL = wheels.left;
        targetR = wheels.right;
        float leftRpms, rightRpms, halfDiff;
        if (!yawLayer)
        {
            const float forwardTarget = 0.5f * (wheels.left + wheels.right);
            const float forward = 0.5f * (pidL.smoothRPM(forwardTarget, dt, common::MAX_SPEED, common::MAX_ACCEL) +
                                          pidR.smoothRPM(forwardTarget, dt, common::MAX_SPEED, common::MAX_ACCEL));
            const float turnRate = 120.0f + wheels.pivot * std::fmax(pivotRate - 120.0f, 0.0f);
            const float turn = turnSmoother.update(0.5f * (wheels.left - wheels.right), dt, nowMs, 0.04f, turnRate);
            const float mean = std::fmax(measuredMean - 50.0f, std::fmin(measuredMean + 50.0f, forward));
            halfDiff = turn;
            const auto c = [this](float v) { return std::fmax(-maxRpm, std::fmin(maxRpm, v)); };
            const leantargets::Wheels b = leantargets::balancePivot(c(mean + turn), c(mean - turn), lm, rm, lead,
                                                                    wheels.left, wheels.right);
            leftRpms = b.left;
            rightRpms = b.right;
            halfRef = turn;
        }
        else
        {
            const float halfAsk = 0.5f * (wheels.left - wheels.right);
            const float ref = layer.reference(halfAsk, measuredMean, dt, nowMs, P, MetresPerRpm);
            const float forwardTarget =
                yawturn::flickForward(0.5f * (wheels.left + wheels.right), 0.5f * (tL + tR) * FullRpm, measuredMean, ref,
                                      wheels.pivot, MetresPerRpm, P);
            const float forward = 0.5f * (pidL.smoothRPM(forwardTarget, dt, common::MAX_SPEED, common::MAX_ACCEL) +
                                          pidR.smoothRPM(forwardTarget, dt, common::MAX_SPEED, common::MAX_ACCEL));
            const yawturn::Output out = layer.wheels(forward, lm, rm, gyroL, gyroR, dt, nowMs, P, MetresPerRpm);
            const float mean = std::fmax(measuredMean - 50.0f, std::fmin(measuredMean + 50.0f, 0.5f * (out.left + out.right)));
            halfDiff = out.half;
            leftRpms = std::fmax(-maxRpm, std::fmin(maxRpm, mean + out.half));
            rightRpms = std::fmax(-maxRpm, std::fmin(maxRpm, mean - out.half));
            halfRef = ref;
        }
        if (std::fabs(halfDiff) > 5.0f)
        {
            const bool leftOutside = halfDiff > 0.0f;
            float &outside = leftOutside ? leftRpms : rightRpms;
            outside = turnbrake::holdOutside(outside, leftOutside ? lm : rm, leftOutside ? rm : lm,
                                             lastSent[leftOutside ? 0 : 1], 15.0f, maxRpm);
        }
        const float leftWanted = leftRpms, rightWanted = rightRpms;
        leftRpms = guard[0].apply(leftRpms, lm, true);
        rightRpms = guard[1].apply(rightRpms, rm, true);
        const bool sameWay = leftWanted * rightWanted > 0.0f;
        const float askMean = 0.5f * (wheels.left + wheels.right);
        const bool askReverse = wheels.left * wheels.right > 0.0f && wheels.left * lm < 0.0f && wheels.right * rm < 0.0f &&
                                guard[0].rolling() && guard[1].rolling();
        const float askAmps =
            askReverse ? std::fmin(reverseA, holdMax) * std::fmin(std::fabs(askMean) / (common::REVERSE_BRAKE_FULL_ASK * FullRpm), 1.0f)
                       : 0.0f;
        const auto amps = [&](int side, float wanted, float measured) {
            float a = guard[side].engaged() ? stopguard::holdBrakeAmps(wanted, measured, holdGain, holdMax) : 0.0f;
            if (guard[side].engaged() && holdMax > 0.0f && sameWay)
                a = stopguard::reverseBrakeAmps(a, wanted, measured, reverseA, holdMax);
            return askAmps > a ? askAmps : a;
        };
        brakeL = amps(0, leftWanted, lm);
        brakeR = amps(1, rightWanted, rm);
        bL = brakeL > 0.0f;
        bR = brakeR > 0.0f;
        spL = leftRpms;
        spR = rightRpms;
        lastSent[0] = leftRpms;
        lastSent[1] = rightRpms;
    }
};

// One run: lean inputs from a function of (t, state) -> (speed, turn, leanFwdIn).
struct Sample
{
    float t, speed, turn, L, R, spL, spR, yawTrue, x, y, heading, IL, IR, targetHalf, refHalf;
};

struct Sim
{
    Plant plant;
    Controller ctl;
    std::mt19937 rng{1};
    std::normal_distribution<float> noise{0.0f, 0.04f};
    std::vector<Sample> log;
    float t = 0;
    // sensor holds
    float lmHeld = 0, rmHeld = 0, gyroHeld = NAN;
    std::vector<std::pair<float, std::pair<float, float>>> wheelHist;
    explicit Sim(bool yawLayer, float kh)
    {
        ctl.yawLayer = yawLayer;
        ctl.P = gP;
        plant.m = gModel;
        plant.m.kh = kh;
    }
    void start(float L, float R)
    {
        plant.L = L;
        plant.R = R;
        lmHeld = L;
        rmHeld = R;
    }
    template <class F> void run(float duration, F &&lean)
    {
        const float dt = 0.005f;
        int k = 0;
        float lastStatus = -1, lastGyro = -1;
        for (; t < duration - 1e-6f; t += dt, ++k)
        {
            wheelHist.push_back({t, {plant.L, plant.R}});
            // status every 20 ms, 30 ms old
            if (t - lastStatus >= 0.0199f)
            {
                lastStatus = t;
                for (auto it = wheelHist.rbegin(); it != wheelHist.rend(); ++it)
                    if (it->first <= t - 0.030f)
                    {
                        lmHeld = it->second.first;
                        rmHeld = it->second.second;
                        break;
                    }
            }
            if (t - lastGyro >= 0.0419f)
            {
                lastGyro = t;
                gyroHeld = gNoGyro ? NAN : (plant.R - plant.L) * MetresPerRpm / yawturn::TrackM / yawturn::GyroToWheelYaw + noise(rng);
            }
            float speed, turn, fwdIn;
            lean(t, *this, speed, turn, fwdIn);
            float tL, tR;
            mixLean(speed, turn, 0.5f * (lmHeld + rmHeld) * MetresPerRpm / common::MAX_SPEED, tL, tR);
            ctl.tick(tL, tR, lmHeld, rmHeld, gyroHeld, gyroHeld, fwdIn, dt, static_cast<uint32_t>(t * 1000.0f + 0.5f));
            plant.step(ctl.spL, ctl.spR, ctl.brakeL, ctl.brakeR, ctl.bL, ctl.bR, dt);
            const float yawTrue = (plant.R - plant.L) * MetresPerRpm / yawturn::TrackM / yawturn::GyroToWheelYaw;
            log.push_back({t, speed, turn, plant.L, plant.R, ctl.spL, ctl.spR, yawTrue, plant.x, plant.y, plant.heading,
                           plant.IL, plant.IR, 0.5f * (ctl.targetL - ctl.targetR), ctl.halfRef});
        }
    }
};

// Wheel-yaw deg/s from a sample (the units of the README tables).
static float wheelYawDps(const Sample &s) { return (s.R - s.L) * MetresPerRpm / yawturn::TrackM * Deg; }

struct Summary
{
    float t90 = NAN, t180 = NAN, tSettle = NAN, peak = 0, finalHeading = 0, drift = 0, travel = 0, maxAccel = 0,
          maxJolt = 0, tPeak = 0, delay = 0;
};

// Times are from MOTION onset (|yaw| over 5 deg/s), like the hand profiles;
// s.delay is lean start -> motion onset.
static Summary summarize(const std::vector<Sample> &log, float leanStart, float target)
{
    Summary s;
    float t0 = leanStart;
    for (const Sample &a : log)
        if (a.t >= leanStart && std::fabs(wheelYawDps(a)) > 5.0f)
        {
            t0 = a.t;
            break;
        }
    s.delay = t0 - leanStart;
    float h0 = NAN, x0 = 0, y0 = 0;
    float prevYaw = NAN, prevT = 0;
    for (size_t i = 0; i < log.size(); ++i)
    {
        const Sample &a = log[i];
        if (a.t < t0)
            continue;
        if (std::isnan(h0))
        {
            h0 = a.heading;
            x0 = a.x;
            y0 = a.y;
        }
        const float ang = std::fabs(a.heading - h0) * Deg;
        const float y = std::fabs(wheelYawDps(a));
        if (y > s.peak)
        {
            s.peak = y;
            s.tPeak = a.t - t0;
        }
        if (std::isnan(s.t90) && ang >= 90.0f)
            s.t90 = a.t - t0;
        if (std::isnan(s.t180) && ang >= target - 5.0f)
            s.t180 = a.t - t0;
        // settle: within 10 deg of the target and turning slower than 20 deg/s from here on
        s.finalHeading = ang;
        // yaw acceleration over 0.1 s windows
        if (i >= 20 && log[i - 20].t >= t0)
        {
            const float acc = std::fabs(wheelYawDps(a) - wheelYawDps(log[i - 20])) / (a.t - log[i - 20].t);
            s.maxAccel = std::fmax(s.maxAccel, acc);
        }
        // wheel jolts: RPM/s over 50 ms (the README's jolt = 300 RPM/s between 50 ms rows)
        if (i >= 10 && log[i - 10].t >= t0)
        {
            const float j = std::fmax(std::fabs(a.L - log[i - 10].L), std::fabs(a.R - log[i - 10].R)) / 0.05f;
            s.maxJolt = std::fmax(s.maxJolt, j);
        }
        s.travel += 0.5f * (a.L + a.R) * MetresPerRpm * 0.005f;
        s.drift = std::hypot(a.x - x0, a.y - y0);
        (void)prevYaw;
        (void)prevT;
    }
    // settle time
    for (size_t i = log.size(); i-- > 0;)
    {
        const Sample &a = log[i];
        if (a.t < t0)
            break;
        const float ang = std::fabs(a.heading - h0) * Deg;
        if (std::fabs(ang - target) > 10.0f || std::fabs(wheelYawDps(a)) > 20.0f)
        {
            s.tSettle = (i + 1 < log.size() ? log[i + 1].t : a.t) - t0;
            break;
        }
    }
    return s;
}

static void printTrace(const std::vector<Sample> &log, float t0, float t1, float step)
{
    std::printf("   t    turn  yaw(dps) half(sp) L     R    spL    spR    IL    IR   head  v(m/s)\n");
    float next = t0;
    for (const Sample &a : log)
        if (a.t >= next - 1e-4f && a.t <= t1)
        {
            std::printf("%5.2f %6.2f %7.0f %7.1f %6.1f %6.1f %6.1f %6.1f %5.1f %5.1f %5.0f %6.2f\n", a.t - t0, a.turn,
                        wheelYawDps(a), 0.5f * (a.spL - a.spR), a.L, a.R, a.spL, a.spR, a.IL, a.IR,
                        std::fabs(a.heading) * Deg, 0.5f * (a.L + a.R) * MetresPerRpm);
            next += step;
        }
}

// A rider who leans fully over (rising over riseS, Mason: 0.1 -> 1.0 in 0.26 s
// at LEAN0024 276.67 s) and lets go (over the same time) when the heading
// reaches `release` degrees. The release point is searched so the chair ends at
// `target` (an ideal rider who has learned the chair).
struct Flick
{
    float release, riseS = 0.25f, startT = 0.2f, forward = 0.0f, fwdIn = 0.0f, dir = 1.0f, preForward = 0.0f;
    bool released = false;
    float releasedAt = 0, turnAtRelease = 0;
    void operator()(float t, Sim &s, float &speed, float &turn, float &fwdIn)
    {
        float on = (t - startT) / riseS;
        on = on < 0 ? 0 : (on > 1 ? 1 : on);
        // Rolling in: the forward lean that holds the speed, let go as the side lean comes in.
        speed = preForward + on * (forward - preForward);
        if (released)
            speed = forward;
        fwdIn = this->fwdIn;
        if (!released && std::fabs(s.plant.heading) * Deg >= release)
        {
            released = true;
            releasedAt = t;
            turnAtRelease = on;
        }
        if (released)
        {
            float off = 1.0f - (t - releasedAt) / riseS;
            on = turnAtRelease * (off < 0 ? 0 : off);
        }
        turn = dir * on;
    }
};

static bool gTrace = false;
static float gFwdIn = 0.0f; // rider's forward lean, inches from neutral (pivot drift set point is 0.5)
static Summary flick180(bool yawLayer, float kh, float startRpm, float forward, float target, bool trace,
                        float *releaseOut = nullptr)
{
    // search the release heading
    float lo = 5, hi = target, best = target;
    for (int it = 0; it < 18; ++it)
    {
        const float mid = 0.5f * (lo + hi);
        Sim s(yawLayer, kh);
        s.start(startRpm, startRpm);
        Flick f{mid};
        f.forward = forward;
        f.fwdIn = gFwdIn;
        f.preForward = startRpm / FullRpm;
        s.run(3.0f, f);
        const float fin = std::fabs(s.plant.heading) * Deg;
        if (fin > target)
            hi = mid;
        else
            lo = mid;
        best = mid;
    }
    Sim s(yawLayer, kh);
    s.start(startRpm, startRpm);
    Flick f{best};
    f.forward = forward;
    f.fwdIn = gFwdIn;
    f.preForward = startRpm / FullRpm;
    s.run(3.0f, f);
    // time from the lean starting
    Summary S = summarize(s.log, f.startT, target);
    if (releaseOut)
        *releaseOut = best;
    if (trace)
        printTrace(s.log, f.startT, f.startT + 2.0f, 0.05f);
    return S;
}

static void scripted(float kh)
{
    const char *name[2] = {"OFF (today)", "ON (yaw layer)"};
    for (int on = 0; on < 2; ++on)
    {
        std::printf("\n===== %s, kh=%.1f =====\n", name[on], kh);
        float rel;
        gFwdIn = 0.5f;
        Summary a0 = flick180(on, kh, 0.0f, 0.0f, 180.0f, false, &rel);
        std::printf("SPOT 180, lean at the drift set point (no back-off): release %.0f; t90 %.2f, t(175) %.2f, settled %.2f s, peak %.0f "
                    "dps at %.2f s, max accel %.0f, drift %.2f m\n",
                    rel, a0.t90, a0.t180, a0.tSettle, a0.peak, a0.tPeak, a0.maxAccel, a0.drift);
        gFwdIn = 0.0f;
        Summary a = flick180(on, kh, 0.0f, 0.0f, 180.0f, gTrace, &rel);
        std::printf("SPOT 180, neutral lean (pivot drift backs off): release at %.0f deg; t90 %.2f s, t(175) %.2f s, settled(+-10deg,<20dps) %.2f s, peak %.0f dps at "
                    "%.2f s, max yaw accel %.0f dps2, drift %.2f m, end heading %.0f, max wheel jolt %.0f RPM/s, lean->motion %.2f s\n",
                    rel, a.t90, a.t180, a.tSettle, a.peak, a.tPeak, a.maxAccel, a.drift, a.finalHeading, a.maxJolt, a.delay);
        for (float v : {0.8f, 1.2f})
        {
            const float rpm = v / MetresPerRpm;
            Summary b = flick180(on, kh, rpm, 0.03f, 180.0f, gTrace && v == 1.2f, &rel);
            std::printf("ROLLING 180 from %.1f m/s (forward lean 0.03): release %.0f; t90 %.2f, t(175) %.2f, settled %.2f s, peak %.0f "
                        "dps, max accel %.0f, travel %.2f m, drift %.2f m, end %.0f, jolt %.0f\n",
                        v, rel, b.t90, b.t180, b.tSettle, b.peak, b.maxAccel, b.travel, b.drift, b.finalHeading, b.maxJolt);
        }
        // Left straight into right: full left until 160 deg, then full right.
        {
            Sim s(on, kh);
            struct LR
            {
                int phase = 0;
                float switchedAt = 0, firstSwitch = 0;
                float h0 = 0;
                void operator()(float t, Sim &s, float &speed, float &turn, float &fwdIn)
                {
                    speed = 0;
                    fwdIn = 0;
                    const float h = s.plant.heading * Deg;
                    if (phase == 0 && h >= 140.0f)
                    {
                        phase = 1;
                        switchedAt = firstSwitch = t;
                    }
                    if (phase == 1 && h <= 0.0f)
                    {
                        phase = 2;
                        switchedAt = t;
                    }
                    float on = std::fmin(1.0f, std::fmax(0.0f, (t - 0.2f) / 0.25f));
                    if (phase == 0)
                        turn = -on; // turn<0 = left (right wheel faster)
                    else if (phase == 1)
                        turn = std::fmax(-1.0f, std::fmin(1.0f, -1.0f + 2.0f * (t - switchedAt) / 0.25f)) * 1.0f;
                    else
                        turn = std::fmax(0.0f, 1.0f - (t - switchedAt) / 0.25f);
                }
            } lr;
            s.run(3.5f, lr);
            if (gTrace)
                printTrace(s.log, 0.0f, 3.5f, 0.05f);
            // peak left, time from peak left to peak right, slope through zero, max accel
            float pkL = 0, tL = 0, pkR = 0, tR = 0, tz = NAN, maxAcc = 0;
            for (size_t i = 0; i < s.log.size(); ++i)
            {
                const float y = wheelYawDps(s.log[i]);
                if (y > pkL && s.log[i].t < lr.firstSwitch + 0.3f)
                {
                    pkL = y;
                    tL = s.log[i].t;
                }
                if (-y > pkR)
                {
                    pkR = -y;
                    tR = s.log[i].t;
                }
                if (std::isnan(tz) && i > 0 && s.log[i].t > tL && tL > 0 && y <= 0 && wheelYawDps(s.log[i - 1]) > 0)
                    tz = s.log[i].t;
                if (i >= 20)
                    maxAcc = std::fmax(maxAcc, std::fabs(y - wheelYawDps(s.log[i - 20])) / 0.1f);
            }
            float slope = NAN;
            if (!std::isnan(tz))
            {
                const size_t iz = static_cast<size_t>(tz / 0.005f);
                if (iz >= 10 && iz + 10 < s.log.size())
                    slope = (wheelYawDps(s.log[iz - 10]) - wheelYawDps(s.log[iz + 10])) / 0.1f;
            }
            std::printf("LEFT INTO RIGHT: peak left %.0f dps, peak right %.0f dps, peak-to-peak %.2f s, slope through zero %.0f "
                        "dps2, max yaw accel %.0f dps2\n",
                        pkL, pkR, tR - tL, slope, maxAcc);
        }
    }
}

// CSV rows of a decoded SD log.
struct Row
{
    float t;
    std::map<std::string, float> v;
    std::string mode;
};
static std::vector<Row> loadCsv(const char *path, float t0, float t1)
{
    std::ifstream in(path);
    std::string line;
    std::vector<std::string> cols;
    std::vector<Row> rows;
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        std::stringstream ss(line);
        std::string cell;
        std::vector<std::string> cells;
        while (std::getline(ss, cell, ','))
            cells.push_back(cell);
        if (cols.empty() || (cells.size() > 0 && cells[0] == "time_ms"))
        {
            cols = cells;
            continue;
        }
        if (cells.size() != cols.size() || cells[0].empty() || !(cells[0][0] >= '0' && cells[0][0] <= '9'))
            continue;
        Row r;
        r.t = std::atof(cells[0].c_str()) / 1000.0f;
        if (r.t < t0 || r.t > t1)
            continue;
        for (size_t i = 1; i < cols.size(); ++i)
        {
            if (cols[i] == "mode")
                r.mode = cells[i];
            else
                r.v[cols[i]] = cells[i] == "nan" ? NAN : static_cast<float>(std::atof(cells[i].c_str()));
        }
        rows.push_back(r);
    }
    return rows;
}

// Replay the rider's logged lean commands (speed, turn) through both layers.
static void replay(const char *path, float t0, float t1, float kh, bool trace)
{
    const std::vector<Row> rows = loadCsv(path, t0, t1);
    if (rows.size() < 2)
    {
        std::printf("no rows\n");
        return;
    }
    std::printf("\n===== replay %s %.1f-%.1f s, kh %.1f =====\n", path, t0, t1, kh);
    std::printf("logged: ");
    {
        float pk = 0, h = 0, jol = 0;
        int jolts = 0;
        for (size_t i = 1; i < rows.size(); ++i)
        {
            const float y = (rows[i].v.at("rpmR") - rows[i].v.at("rpmL")) * MetresPerRpm / yawturn::TrackM * Deg;
            pk = std::fmax(pk, std::fabs(y));
            h += y * (rows[i].t - rows[i - 1].t);
            if (i >= 2)
            {
                const float dt = rows[i].t - rows[i - 2].t;
                const float j = std::fmax(std::fabs(rows[i].v.at("rpmL") - rows[i - 2].v.at("rpmL")),
                                          std::fabs(rows[i].v.at("rpmR") - rows[i - 2].v.at("rpmR"))) / dt;
                jol = std::fmax(jol, j);
                if (j >= 300.0f)
                    ++jolts;
            }
        }
        std::printf("peak %.0f dps, net heading %.0f deg, max jolt %.0f RPM/s, jolt rows %d\n", pk, h, jol, jolts);
    }
    for (int on = 0; on < 2; ++on)
    {
        Sim s(on, kh);
        s.start(rows[0].v.at("rpmL"), rows[0].v.at("rpmR"));
        size_t idx = 0;
        const float base = rows[0].t;
        auto lean = [&](float t, Sim &, float &speed, float &turn, float &fwdIn) {
            while (idx + 1 < rows.size() && rows[idx + 1].t - base <= t)
                ++idx;
            speed = rows[idx].v.at("speed");
            turn = rows[idx].v.at("turn");
            // copDy: inches forward of neutral? not logged as such; neutral.
            fwdIn = 0.0f;
        };
        s.run(rows.back().t - base, lean);
        float pk = 0, jol = 0, acc = 0;
        int jolts = 0;
        for (size_t i = 0; i < s.log.size(); ++i)
        {
            pk = std::fmax(pk, std::fabs(wheelYawDps(s.log[i])));
            if (i >= 10)
            {
                const float j = std::fmax(std::fabs(s.log[i].L - s.log[i - 10].L), std::fabs(s.log[i].R - s.log[i - 10].R)) / 0.05f;
                jol = std::fmax(jol, j);
                if (j >= 300.0f && i % 4 == 0)
                    ++jolts; // ~ per 20 ms row
            }
            if (i >= 20)
                acc = std::fmax(acc, std::fabs(wheelYawDps(s.log[i]) - wheelYawDps(s.log[i - 20])) / 0.1f);
        }
        std::printf("%s: peak %.0f dps, net heading %.0f deg, max yaw accel %.0f dps2, max jolt %.0f RPM/s, jolt rows %d, "
                    "middle travel %.2f m\n",
                    on ? "ON " : "OFF", pk, s.plant.heading * Deg * yawturn::GyroToWheelYaw, acc, jol, jolts,
                    std::hypot(s.plant.x, s.plant.y));
        if (trace)
            printTrace(s.log, 0.0f, rows.back().t - base, 0.05f);
    }
}

// The model alone, driven by the logged setpoints (and guard brake), vs measured.
static void validate(const char *path, float t0, float t1, float kh)
{
    const std::vector<Row> rows = loadCsv(path, t0, t1);
    Plant p;
    p.m.kh = kh;
    p.L = rows[0].v.at("rpmL");
    p.R = rows[0].v.at("rpmR");
    std::printf("   t    measL  simL   measR  simR\n");
    for (size_t i = 0; i + 1 < rows.size(); ++i)
    {
        const Row &a = rows[i];
        const float dt = rows[i + 1].t - a.t;
        const int n = std::max(1, static_cast<int>(dt / 0.005f));
        const bool gL = a.v.at("guardL") > 0, gR = a.v.at("guardR") > 0;
        const float bLa = gL ? std::fmin(0.75f * std::fabs(a.v.at("rpmL") - a.v.at("targetL")), 24.0f) : 0;
        const float bRa = gR ? std::fmin(0.75f * std::fabs(a.v.at("rpmR") - a.v.at("targetR")), 24.0f) : 0;
        for (int k = 0; k < n; ++k)
            p.step(a.v.at("sentL"), a.v.at("sentR"), bLa, bRa, gL, gR, dt / n);
        if (i % 3 == 0)
            std::printf("%6.2f %6.1f %6.1f %6.1f %6.1f\n", rows[i + 1].t, rows[i + 1].v.at("rpmL"), p.L, rows[i + 1].v.at("rpmR"), p.R);
    }
}

int main(int argc, char **argv)
{
    // key=value overrides anywhere on the line; removed before the positional parse.
    int n = 1;
    for (int i = 1; i < argc; ++i)
    {
        const char *eq = std::strchr(argv[i], '=');
        if (!eq)
        {
            argv[n++] = argv[i];
            continue;
        }
        const std::string k(argv[i], eq - argv[i]);
        const float v = static_cast<float>(std::atof(eq + 1));
        if (k == "weakR") gModel.weakR = v;
        else if (k == "nogyro") gNoGyro = v > 0;
        else if (k == "kp") gP.kp = v;
        else if (k == "ki") gP.ki = v;
        else if (k == "mid") gP.middleGain = v;
        else if (k == "up") gP.accelUpDps2 = v;
        else if (k == "down") gP.accelDownDps2 = v;
        else if (k == "lead") gP.leadS = v;
        else if (k == "fbmax") gP.fbMaxRpm = v;
        else if (k == "flick") gP.flickLateralAccel = v;
        else std::printf("unknown key %s\n", k.c_str());
    }
    argc = n;
    if (argc >= 2 && !std::strcmp(argv[1], "scripted"))
    {
        gTrace = argc >= 4;
        scripted(argc >= 3 ? static_cast<float>(std::atof(argv[2])) : 8.0f);
        return 0;
    }
    if (argc >= 5 && !std::strcmp(argv[1], "replay"))
    {
        replay(argv[2], static_cast<float>(std::atof(argv[3])), static_cast<float>(std::atof(argv[4])),
               argc >= 6 ? static_cast<float>(std::atof(argv[5])) : 8.0f, argc >= 7);
        return 0;
    }
    if (argc >= 5 && !std::strcmp(argv[1], "validate"))
    {
        validate(argv[2], static_cast<float>(std::atof(argv[3])), static_cast<float>(std::atof(argv[4])),
                 argc >= 6 ? static_cast<float>(std::atof(argv[5])) : 8.0f);
        return 0;
    }
    std::printf("usage: yaw_sim scripted [kh] | replay <csv> <t0> <t1> [kh] [trace] | validate <csv> <t0> <t1> [kh]\n");
    return 1;
}
