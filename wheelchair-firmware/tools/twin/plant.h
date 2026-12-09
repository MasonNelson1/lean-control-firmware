#pragma once
// The chair as the VESCs and the floor see it: two VESC 6 speed loops (their
// own code), two hall-sensored motors, belt and gearbox, chair and rider mass,
// casters and floor. Integrated at 10 kHz (the VESC's PLL and the hall sectors
// need it); the VESC speed PID runs at 1 kHz as configured (sp_pid_loop_rate 5).
//
// From the VESC configuration (logs/vesc-snapshots/2026-12-02-201057.json,
// firmware 6.06; WHERE-WE-ARE.md for the later kp/ki writes), not fitted:
//   s_pid_kp 0.012, ki 0.006, kd 0.0001, kd filter 0.2, min ERPM 150 (2.58 wheel
//   RPM, NOT the 5.2 in the 12/08 README), ramp 25000 ERPM/s, current limits
//   +32.68 / -24 A, battery 30 A drive and 7.5 A regen per side (Charles: fixed),
//   foc_sensor_mode 2 = HALL sensors up to hall_sl_erpm 2000 (34 wheel RPM),
//   hall interpolation only above foc_hall_interp_erpm 500 (8.6 wheel RPM): below
//   it the rotor angle is known to one of six 60-degree sectors. PLL kp 2000, ki
//   30000 (foc_pll). Motor R 0.0749 / 0.0770 ohm, L 0.24 mH, flux linkage
//   0.01769 / 0.01778 Wb (left / right).
// What the VESC code does that matters here (docs/vesc-firmware-ref):
//   - speed mode, |setpoint| < min ERPM: duty forced to 0, i.e. the phases are
//     shorted (mcpwm_foc.c 3372): braking current = back-EMF / impedance.
//   - brake-current mode: the phases stay shorted until the short current can
//     reach the asked current (mcpwm_foc.c 3345-3366), so the brake available
//     is min(asked, short current): it fades to nothing as the wheel stops.
//   - the speed the PID and STATUS_1 report is the PLL's, which below 500 ERPM
//     tracks a staircase (hall sectors): slow and noisy near zero.
// Fitted from the SD logs (tools/twin/fit_plant.py -> params/plant.json):
//   acceleration and yaw per amp (per rider), left/right torque ratio, wheel
//   drag (Coulomb + viscous, per side, in amps), chair stiction, pivot scrub,
//   current loop lag.
#include <cmath>

namespace plant
{
constexpr double PI = 3.14159265358979;

struct VescConf
{
    double kp = 0.012, ki = 0.006, kd = 0.0001, kdFilter = 0.2;
    double minErpm = 150, rampErpmS = 25000;
    double currentMax = 32.68, currentMinAbs = 24.0;
    double batteryDriveA = 30.0, batteryRegenA = 7.5;
    double hallInterpErpm = 500;
    double pllKp = 2000, pllKi = 30000;
    double r = 0.075, l = 0.00024, flux = 0.0177;
};

struct Params
{
    // Chair, per rider (fitted): m/s^2 per amp of the two wheels' sum, and
    // rad/s^2 per amp of (right - left). Both include rotor and wheel inertia.
    double accelPerAmp = 0.014;
    double yawPerAmp = 0.035;
    // Torque per amp, left / right relative (left = 1 + side, right = 1 - side).
    double side = 0.0;
    // Wheel drag in amps: Coulomb (with a 0.5 RPM smoothing) + viscous per RPM.
    double dragA[2] = {2.0, 2.0};
    double viscA[2] = {0.02, 0.02};
    // Chair at rest stays at rest until the drive exceeds this (m/s^2; rad/s^2).
    double stictionAccel = 0.2, stictionYaw = 0.5;
    // Pivot scrub (casters dragged sideways), rad/s^2 against the turn.
    double scrubYaw = 0.5;
    // First-order lag of the motor current behind the VESC's setpoint, s.
    double currentTau = 0.004;
    // Reported (STATUS_1) current: the VESC's filtered one, s.
    double reportTau = 0.01;
    // Battery: duty per wheel RPM (for the battery current limits).
    double dutyPerRpm = 0.0049;
    // ERPM per wheel RPM (14.5454 gearing x 4 pole pairs, vesc_can.h) and track.
    double erpmPerRpm = 58.1816, trackM = 0.94, mpsPerRpm = 74.75 * 0.0254 / 60.0;
};

// What the firmware asked a VESC for.
struct Command
{
    enum Kind { Rpm, Brake, Current } kind = Current;
    double value = 0; // wheel RPM or amps
};

struct Vesc
{
    VescConf conf;
    Command cmd;
    double setErpm = 0;      // after the ramp
    double iTerm = 0, prevErr = 0, dFilter = 0;
    double iqSet = 0;        // what the current loop is asked for (signed, + = forward torque)
    double iq = 0;           // the current flowing
    double reported = 0;     // STATUS_1 current (motoring +)
    // Hall / PLL
    double theta = 0;        // true electrical angle, rad
    double pllPhase = 0, pllSpeed = 0; // rad, rad/s (electrical)
    bool controlled = false; // speed mode with a setpoint above min ERPM (for logs)
    bool shorted = false;

    double rpmEstimate(const Params &p) const { return pllSpeed * 60.0 / (2 * PI) / p.erpmPerRpm; }

    // The current the shorted phases carry at this wheel speed (negative = braking a forward wheel).
    double shortCurrent(double wheelRpm, const Params &p) const
    {
        const double we = wheelRpm * p.erpmPerRpm * 2 * PI / 60.0;
        const double z2 = conf.r * conf.r + (we * conf.l) * (we * conf.l);
        return -conf.flux * we * conf.r / z2 * 1.5; // x1.5: three-phase dq scaling, as the VESC counts amps
    }

    // 1 kHz: the speed PID (foc_math.c foc_run_pid_control_speed, unchanged in substance).
    void pid(double dt, const Params &p)
    {
        if (cmd.kind != Command::Rpm)
        {
            iTerm = prevErr = dFilter = 0;
            controlled = false;
            return;
        }
        const double target = cmd.value * p.erpmPerRpm;
        const double step = conf.rampErpmS * dt;
        setErpm += std::fmax(-step, std::fmin(step, target - setErpm));
        const double rpm = pllSpeed * 60.0 / (2 * PI);
        const double err = setErpm - rpm;
        if (std::fabs(setErpm) < conf.minErpm)
        {
            iTerm = 0;
            prevErr = err;
            controlled = false;
            return;
        }
        controlled = true;
        const double pTerm = err * conf.kp / 20.0;
        double dTerm = (err - prevErr) * (conf.kd / dt) / 20.0;
        dFilter += conf.kdFilter * (dTerm - dFilter);
        dTerm = dFilter;
        prevErr = err;
        double out = pTerm + iTerm + dTerm;
        out = std::fmax(-1.0, std::fmin(1.0, out));
        iTerm += err * conf.ki * dt / 20.0;
        iTerm = std::fmax(-1.0, std::fmin(1.0, iTerm));
        iqSet = out * conf.currentMax;
    }

    // Every step (10 kHz): the current the FOC loop sets, the hall angle and the PLL.
    void fast(double dt, double wheelRpm, const Params &p, double &torqueCurrent)
    {
        // Hall sectors and PLL (foc_pll on the hall angle; exact angle once interpolating).
        const double we = wheelRpm * p.erpmPerRpm * 2 * PI / 60.0;
        theta += we * dt;
        double angle = theta;
        if (std::fabs(pllSpeed * 60.0 / (2 * PI)) < conf.hallInterpErpm)
            angle = (std::floor(theta / (PI / 3)) + 0.5) * (PI / 3);
        double d = angle - pllPhase;
        d = std::remainder(d, 2 * PI);
        pllPhase += (pllSpeed + conf.pllKp * d) * dt;
        pllSpeed += conf.pllKi * d * dt;

        // The current asked for.
        const double sc = shortCurrent(wheelRpm, p);
        double want;
        shorted = false;
        if (cmd.kind == Command::Rpm)
        {
            if (std::fabs(setErpm) < conf.minErpm)
            {
                want = sc; // duty 0: shorted
                shorted = true;
            }
            else
                want = iqSet;
        }
        else if (cmd.kind == Command::Brake)
        {
            const double asked = std::fabs(cmd.value);
            if (std::fabs(sc) < asked)
            {
                want = sc;
                shorted = true;
            }
            else
                want = wheelRpm > 0 ? -asked : asked;
        }
        else
            want = cmd.value;
        // Limits: motoring vs braking (relative to the wheel's direction), then the battery.
        const double dir = wheelRpm >= 0 ? 1.0 : -1.0;
        const double motoring = want * dir;
        const double duty = std::fmax(std::fabs(wheelRpm) * p.dutyPerRpm, 0.02);
        if (!shorted)
        {
            const double maxMotor = std::fmin(conf.currentMax, conf.batteryDriveA / duty);
            const double maxBrake = std::fmin(conf.currentMinAbs, conf.batteryRegenA / duty);
            const double limited = std::fmax(-maxBrake, std::fmin(maxMotor, motoring));
            want = limited * dir;
        }
        iq += (want - iq) * (dt / (p.currentTau + dt));
        // Torque from current placed at the estimated angle (hall-quantised below interpolation).
        torqueCurrent = iq * std::cos(std::remainder(angle - theta, 2 * PI));
        const double rep = iq * dir;
        reported += (rep - reported) * (dt / (p.reportTau + dt));
    }
};

struct Chair
{
    Params p;
    Vesc vesc[2];
    double v = 0, yawRate = 0; // m/s forward, rad/s (+ = turning left: right wheel faster)
    double x = 0, y = 0, heading = 0; // m, m, rad (for scoring manoeuvres)
    double accel = 0, yawAccel = 0;   // last step, for the rider model
    double pidAccum = 0;

    double wheelRpm(int side) const
    {
        const double ws = side == 0 ? v - yawRate * p.trackM / 2 : v + yawRate * p.trackM / 2;
        return ws / p.mpsPerRpm;
    }

    void setWheelSpeeds(double left, double right)
    {
        const double l = left * p.mpsPerRpm, r = right * p.mpsPerRpm;
        v = 0.5 * (l + r);
        yawRate = (r - l) / p.trackM;
        for (int s = 0; s < 2; ++s)
        {
            const double w = s == 0 ? left : right;
            vesc[s].pllSpeed = w * p.erpmPerRpm * 2 * PI / 60.0;
            vesc[s].setErpm = w * p.erpmPerRpm;
        }
    }

    // One step (100 us).
    void step(double dt)
    {
        pidAccum += dt;
        if (pidAccum >= 0.001 - 1e-9)
        {
            for (auto &e : vesc)
                e.pid(pidAccum, p);
            pidAccum = 0;
        }
        double tq[2];
        double drag[2];
        for (int s = 0; s < 2; ++s)
        {
            const double w = wheelRpm(s);
            vesc[s].fast(dt, w, p, tq[s]);
            drag[s] = p.dragA[s] * std::tanh(w / 0.5) + p.viscA[s] * w;
        }
        const double kl = 1.0 + p.side, kr = 1.0 - p.side;
        const double fl = kl * tq[0] - drag[0], fr = kr * tq[1] - drag[1];
        double a = p.accelPerAmp * (fl + fr);
        double ya = p.yawPerAmp * (fr - fl);
        // Pivot scrub: casters dragged sideways resist the turn.
        ya -= p.scrubYaw * std::tanh(yawRate / 0.05);
        // Stiction: a chair at rest stays at rest under a small drive.
        const bool resting = std::fabs(v) < 0.004 && std::fabs(yawRate) < 0.01;
        if (resting && std::fabs(a) < p.stictionAccel && std::fabs(ya) < p.stictionYaw)
        {
            a = -v / dt;
            ya = -yawRate / dt;
        }
        accel = a;
        yawAccel = ya;
        v += a * dt;
        yawRate += ya * dt;
        heading += yawRate * dt;
        x += v * std::cos(heading) * dt;
        y += v * std::sin(heading) * dt;
    }
};
} // namespace plant
