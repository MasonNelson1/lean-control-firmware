#pragma once

// A small model of the chair and its two VESCs, for Option B's tests and for
// tools/option_b/sim.cpp (docs/tuning-options/OPTION-B-torque.md). Not the
// chair twin (branch charles/chair-twin): only what the low-speed motor layer
// needs. Every number is fitted from the 2026-12-08 SD logs or read from the
// VESC firmware source (docs/vesc-firmware-ref); see each comment.
//
// The chair is modelled in its two natural modes, MEAN = (L+R)/2 and
// DIFF = (L-R)/2, in wheel RPM, driven by torque-signed motor currents
// (forward positive on both wheels).

#include <cmath>
#include <cstdint>

namespace plant
{
constexpr double kMean = 1.9;       // RPM/s per amp of mean current (LEAN0015-24 fit, 0.75-1.08 per amp of IL+IR)
constexpr double kDiff = 6.8;       // RPM/s per amp of half-difference current (6.75-7.05)
constexpr double dragMean = 5.0;    // RPM/s Coulomb (fit 3.8-7.1)
constexpr double viscMean = 0.08;   // 1/s (fit 0.04-0.10)
constexpr double dragDiff = 27.0;   // RPM/s Coulomb, caster scrub (fit 24-30)
// Caster flip: after the chair changes direction the front casters must swing
// round before it rolls freely. 2026-12-08 logs: wheels stuck within 3 RPM for
// 0.3-0.7 s on a forward-to-back change while the VESCs pushed 6-22 A backward
// (LEAN0022 18.5-19.4 s; LEAN0018 53.8 s and 67.8 s: breakaway at 6.5 and 10.3 A
// mean), against 2.6 A of drag once rolling. Modelled as extra Coulomb drag that
// is full at the change of direction and gone after flipTravel of travel:
// 18 RPM/s = 9.5 A of mean current (breakaway about 12 A mean in all), over
// 1.5 RPM.s = 4.8 cm. DIFF (a spin changing direction): 15 RPM/s, a guess (no
// clean event in the logs).
constexpr double flipMean = 18.0;
constexpr double flipDiff = 15.0;
constexpr double flipTravel = 1.5;
constexpr double rpmToMs = 0.0319;  // 1 wheel RPM, m/s (README 2026-12-08)
constexpr double trackM = 0.94;     // wheel track, m

// VESC model (fw 6.06 mcpwm_foc.c / foc_math.c, settings on the chair 2026-12-08).
struct VescParams
{
    double kpA = 1.14;    // A per wheel RPM of error: s_pid_kp 0.012 x 58.18 / 20 x 32.68 A
    double kiA = 0.57;    // A per RPM.s: s_pid_ki 0.006 x 58.18 / 20 x 32.68
    double minRpm = 2.58; // s_pid_min_erpm 150 / 58.18
    double rampRpmS = 430.0; // s_pid_ramp_erpms_s 25000 / 58.18
    double driveA = 32.68;   // l_current_max
    double brakeA = 24.0;    // -l_current_min
    double regenA = 7.5;     // battery regen per side (l_in_current_min)
    double regenPerRpmA = 0.84 * 0.00382; // battery A per motor A per RPM while braking (2026-12-08 fit)
    double shortAPerRpm = 1.27; // duty-0 short: ~40 A per m/s (drive_constants.h STOP_GUARD comment)
};

// Deterministic noise (no <random>: same numbers on every compiler).
struct Rng
{
    uint32_t s = 12345;
    double uniform()
    {
        s = s * 1664525u + 1013904223u;
        return ((s >> 8) + 0.5) / 16777216.0;
    }
    double gauss()
    {
        const double u1 = uniform(), u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2);
    }
};

enum class Cmd : uint8_t
{
    Current, // CAN SET_CURRENT, torque-signed amps
    Speed,   // CAN SET_RPM, wheel RPM
    Brake    // CAN SET_CURRENT_BRAKE, amps >= 0
};

struct Vesc
{
    VescParams p;
    Cmd cmd = Cmd::Current;
    double set = 0.0;
    double rampSet = 0.0;
    double iTerm = 0.0;
    double iq = 0.0; // torque-signed amps actually flowing
    Cmd lastMode = Cmd::Current;
    double speedNoise = 0.0; // RPM, on the speed the VESC's own loop sees
    Rng *rng = nullptr;

    void command(Cmd c, double value)
    {
        cmd = c;
        set = value;
    }

    // Motor current the VESC would produce at true wheel speed v this ms.
    double step(double v, double dt)
    {
        double i = 0.0;
        if (cmd == Cmd::Speed)
        {
            if (lastMode != Cmd::Speed) // foc_math.c 507: integrator reset outside speed mode
            {
                iTerm = 0.0;
                rampSet = v;
            }
            const double stepMax = p.rampRpmS * dt;
            rampSet += std::fmax(-stepMax, std::fmin(stepMax, set - rampSet));
            if (std::fabs(rampSet) < p.minRpm)
            {
                // Duty 0: the motor is shorted (mcpwm_foc.c "Brake when set ERPM is below min ERPM").
                iTerm = 0.0;
                i = -p.shortAPerRpm * v;
            }
            else
            {
                const double e = rampSet - (v + (rng && speedNoise > 0 ? rng->gauss() * speedNoise : 0.0));
                i = std::fmax(-p.driveA, std::fmin(p.driveA, p.kpA * e + iTerm));
                iTerm = std::fmax(-p.driveA, std::fmin(p.driveA, iTerm + p.kiA * e * dt));
            }
        }
        else if (cmd == Cmd::Brake)
        {
            // Brake mode gets its current by shorting: no more than the short can give.
            const double a = std::fmin(std::fabs(set), p.shortAPerRpm * std::fabs(v));
            i = v > 0 ? -a : (v < 0 ? a : 0.0);
        }
        else
            i = set;
        lastMode = cmd;
        // VESC limits (mcpwm_foc.c 3655-3671): braking against motion <= brakeA and regen, driving <= driveA.
        const bool braking = i * v < 0.0 && std::fabs(v) > 0.5;
        if (braking)
        {
            const double regenCap = std::fabs(v) > 1.0 ? p.regenA / (p.regenPerRpmA * std::fabs(v)) : 1e9;
            const double cap = std::fmin(p.brakeA, regenCap);
            i = std::fmax(-cap, std::fmin(cap, i));
        }
        else
            i = std::fmax(-p.driveA, std::fmin(p.driveA, i));
        iq = i;
        return i;
    }
};

struct Chair
{
    double vm = 0.0, vd = 0.0; // true MEAN / DIFF speed, RPM
    double yawDeg = 0.0, x = 0.0;
    int dirM = 1, dirD = 0;          // last direction of motion (casters trail it); 0 = unknown, flip either way
    double travelM = 9, travelD = 0; // RPM.s since the last change of direction
    double massScale = 1.0;    // 1 = Mason; Brian heavier
    // Plant constants (defaults: the chair on the court, above). wheelsOff() for the bench.
    double kM = kMean, kD = kDiff, dM = dragMean, dD = dragDiff, fM = flipMean, fD = flipDiff, visc = viscMean;
    bool invert[2] = {false, false}; // a wheel whose current sign is wrong (for the sign tests)
    void wheelsOff()
    {
        // Free wheels: about 50 RPM/s per amp each, 1.5 A to hold speed (torque_loop.h benchTuning).
        // Each wheel independent: MEAN and DIFF see the same gain.
        kM = kD = 50.0;
        dM = dD = 75.0;
        fM = fD = 0.0;
        visc = 0.0;
    }
    Vesc vesc[2];
    // STATUS_1: 50 Hz per VESC; the right's phase offset by 7 ms.
    double noiseLow = 3.2;   // RPM per frame below 25 RPM (2nd-difference sd 7.8 / sqrt 6)
    double noiseHigh = 1.0;  // above (2nd-difference sd 1.9-4.2)
    double noiseStill = 0.3; // RPM, a wheel at rest
    double glitchP = 0.02;   // one-frame dropouts to ~0 below 25 RPM (1-4% of frames)
    Rng rng;
    Chair()
    {
        vesc[0].rng = &rng;
        vesc[1].rng = &rng;
    }
    float frameRpm[2] = {0, 0};
    uint32_t frames[2] = {0, 0};
    uint32_t frameMs[2] = {0, 0};
    uint32_t ms = 0;

    double wheel(int w) const { return w == 0 ? vm + vd : vm - vd; }

    // Advance 1 ms.
    void step()
    {
        const double dt = 0.001;
        const double iL = (invert[0] ? -1 : 1) * vesc[0].step(wheel(0), dt);
        const double iR = (invert[1] ? -1 : 1) * vesc[1].step(wheel(1), dt);
        const double im = 0.5 * (iL + iR), id = 0.5 * (iL - iR);
        // Coulomb with stiction and caster flip, MEAN and DIFF.
        const auto coulomb = [](double v, double drive, double base, double flip, int dir, double travel) {
            const int want = v > 0 ? 1 : (v < 0 ? -1 : (drive > 0 ? 1 : -1));
            const double extra = want != dir ? flip : flip * std::fmax(0.0, 1.0 - travel / flipTravel);
            return (base + extra) * want;
        };
        double am = kM / massScale * im - visc * vm;
        const double cm = coulomb(vm, am, dM, fM, dirM, travelM);
        if (std::fabs(vm) < 0.05 && std::fabs(am) < std::fabs(cm))
        {
            vm = 0.0;
            am = 0.0;
        }
        else
            am -= cm;
        double ad = kD / massScale * id;
        const double cd = coulomb(vd, ad, dD, fD, dirD, travelD);
        if (std::fabs(vd) < 0.05 && std::fabs(ad) < std::fabs(cd))
        {
            vd = 0.0;
            ad = 0.0;
        }
        else
            ad -= cd;
        const double vm0 = vm, vd0 = vd;
        vm += am * dt;
        vd += ad * dt;
        // Coulomb cannot reverse a wheel on its own.
        if (vm0 != 0 && vm * vm0 < 0)
            vm = 0;
        if (vd0 != 0 && vd * vd0 < 0)
            vd = 0;
        const auto track = [dt](double v, int &dir, double &travel) {
            const int now = v > 0.05 ? 1 : (v < -0.05 ? -1 : 0);
            if (now != 0 && now != dir)
            {
                dir = now;
                travel = 0.0;
            }
            travel += std::fabs(v) * dt;
        };
        track(vm, dirM, travelM);
        track(vd, dirD, travelD);
        yawDeg += (2.0 * vd) * rpmToMs / trackM * dt * 57.29578;
        x += vm * rpmToMs * dt;
        ++ms;
        for (int w = 0; w < 2; ++w)
        {
            const uint32_t phase = w == 0 ? 0 : 7;
            if ((ms + 20 - phase) % 20 == 0)
            {
                const double v = wheel(w);
                const bool low = std::fabs(v) < 25.0;
                // A still wheel has no hall edges: it reads about 0 (noiseStill).
                const double sd = std::fabs(v) < 0.5 ? noiseStill : (low ? noiseLow : noiseHigh);
                double m = v + rng.gauss() * sd;
                if (low && std::fabs(v) >= 0.5 && rng.uniform() < glitchP)
                    m = 0.3 * rng.gauss();
                frameRpm[w] = static_cast<float>(m);
                frameMs[w] = ms;
                ++frames[w];
            }
        }
    }
    uint32_t age(int w) const { return frames[w] ? ms - frameMs[w] : 1000; }
    // Motor current as the VESC reports it: power-signed.
    float reportedA(int w) const
    {
        const double v = wheel(w);
        return static_cast<float>(vesc[w].iq * (v >= 0 ? 1.0 : -1.0));
    }
};
} // namespace plant
