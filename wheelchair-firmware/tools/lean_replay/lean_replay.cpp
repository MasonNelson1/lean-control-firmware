// lean_replay: run a recorded ride's seat readings and wheel speeds through the
// firmware's own lean code with candidate settings, open loop. Laptop only.
//
// Driven by tools/lean_replay.py, which builds this file with the native-test
// compiler (tools/run_tests.py), turns an SD ride log into the input below and
// scores the output. Run it directly only to debug it.
//
//   lean_replay INPUT.txt OUTPUT.csv [name=value ...]
//
// What is the firmware's own code, linked or included unchanged:
//   LeanDriveMode.cpp + lean_layout.cpp (CoP, neutral zone, reach, dead zone,
//   response curves, turn authority), DriveSettings.cpp (every default),
//   brake_lean_comp.h (braking / launch / turn compensation),
//   lean_wheel_targets.h (shape, balancePivot, TurnSmoother), rpm_setpoint_pid.h,
//   stop_band_guard.h, turn_brake_hold.h.
// What is COPIED from main.cpp, because it is static there (keep in step):
//   the LEAN part of the control tick (the compensation setters, the lean filter
//   alpha, reverse steer, rolling fraction), standstillHold() and the
//   setMotorPower() chain up to what is sent. Marked "main.cpp copy" below.
// What is NOT in the firmware and only exists here (all off unless set):
//   revKnee   a separate response curve for reverse (speed < 0).
//   revMax    a cap on the reverse command (fraction of full speed, e.g. 0.35 = 1.7 m/s).
//   sideTau   forward-command smoothing that grows with the side lean.
//
// Input lines (all times are the chair's millis()):
//   S,t,mode,rawF,rawB,rawL,rawR,rpmL,rpmR,ageL,ageR,yawL,yawR   one logged sample
//   C,t,F,B,L,R      a neutral calibration press: the 20-sample averages it logged
//   E,t              the calibrate button released (the tick returns early until then)
//   R,t,f,b,l,r      a hold calibration wrote these reaches (unless overridden)
//   K,t,m/s          the speed knob's cap from then on (unless speedLimit is overridden)
//   P,name,value     a setting the ride had (same names as the command line)
// mode: 0 LEAN, 1 REMOTE, 2 DISARM, 3 ASSIST (sd_decode.py MODES).
#include "driveModes/LeanDriveMode.h"
#include "driveModes/lean_layout.h"
#include "config/DriveSettings.h"
#include "telemetry/Telemetry.h"
#include "brake_lean_comp.h"
#include "lean_wheel_targets.h"
#include "rpm_setpoint_pid.h"
#include "stop_band_guard.h"
#include "turn_brake_hold.h"
#include "drive_constants.h"
#include "common.h"
#include <Arduino.h>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace common;

void telemetry::Telemetry::logf(const char *, ...) {}

namespace
{
constexpr int LEAN = 0, DISARM = 2; // REMOTE (1) and ASSIST (3) are replayed as not driving by lean

struct Sample
{
    uint32_t t = 0;
    int mode = DISARM;
    int raw[4] = {};
    float rpm[2] = {};
    int age[2] = {255, 255};
    float yaw[2] = {NAN, NAN};
};

struct Event
{
    char kind;
    uint32_t t;
    float v[4];
};

// ------------------------------------------------------------ settings
std::map<std::string, config::ConfigField<float> *> floatFields()
{
    return {
        {"reachForward", &settings::reachForward}, {"reachBack", &settings::reachBack},
        {"reachLeft", &settings::reachLeft}, {"reachRight", &settings::reachRight},
        {"deadzone", &settings::cornerDeadzone}, {"passiveMargin", &settings::passiveMargin},
        {"brakeComp", &settings::brakeLeanComp}, {"brakeTurnFade", &settings::brakeTurnFade},
        {"launchComp", &settings::launchLeanComp}, {"turnComp", &settings::turnLeanComp},
        {"leanFilter", &settings::leanFilterTime}, {"breakaway", &settings::standstillBreakaway},
        {"lowTau", &settings::normalPid.lowTau}, {"highTau", &settings::normalPid.highTau},
        {"kd", &settings::normalPid.kd}, {"maxJerk", &settings::normalPid.maxJerk},
        {"turnResponseTime", &settings::turnResponseTime}, {"turnMaxRate", &settings::turnMaxRate},
        {"turnCarrySpeed", &settings::turnCarrySpeed}, {"crawlPivotSpeed", &settings::crawlPivotSpeed},
        {"pivotSpinSpeed", &settings::pivotSpinSpeed}, {"pivotTurnRate", &settings::pivotTurnRate},
        {"pivotLeadLimit", &settings::pivotLeadLimit}, {"pivotDriftGain", &settings::pivotDriftGain},
        {"pivotDriftSetPoint", &settings::pivotDriftSetPoint}, {"wheelCircumference", &settings::wheelCircumference},
    };
}

// Replay-only options and the speed knob (not settings in the firmware).
struct Options
{
    float speedLimitMS = 3.69f; // the knob position the ride had ("Knobs: speed 3/4 (3.69 m/s")
    bool revCurve = false;
    float revExponent = 2.0f; // used only with revCurve
    float revMax = 0.0f;      // cap on the reverse command, fraction of full; 0 = none
    float sideTau = 0.0f;     // s at full side lean; 0 = off
    float sideStart = 0.6f, sideFull = 1.0f; // |turn| where the side smoothing starts and is complete
    bool reverseSteer = false;
    // A VESC frame counts for the ticks from this long after it arrived. The SD
    // sample is taken the moment both new frames are in, but the control tick
    // that produced the logged command ran up to one period (5 ms) earlier, so
    // usually without them. Not a setting: fitted to the logs (see lean_replay.py).
    float frameLagMs = 0.0f;
};

void die(const std::string &why)
{
    std::fprintf(stderr, "lean_replay: %s\n", why.c_str());
    std::exit(2);
}

bool parsePair(const std::string &v, float &a, float &b)
{
    return std::sscanf(v.c_str(), "%f,%f", &a, &b) == 2 || std::sscanf(v.c_str(), "%f:%f", &a, &b) == 2;
}

void setKnee(config::ProfileField<2> &field, float in, float out, const std::string &name)
{
    uint8_t bytes[1 + 2 * sizeof(float)];
    bytes[0] = static_cast<uint8_t>(config::Editor::SignedPower);
    const float pair[2] = {in, out};
    std::memcpy(bytes + 1, pair, sizeof(pair));
    if (!field.update(bytes, sizeof(bytes)))
        die("the firmware refused " + name + "=" + std::to_string(in) + "," + std::to_string(out));
}

// Applies one name=value. Returns false for an unknown name.
bool applySetting(const std::string &name, const std::string &value, Options &opt)
{
    static const auto fields = floatFields();
    const auto it = fields.find(name);
    if (it != fields.end())
    {
        const float v = std::strtof(value.c_str(), nullptr);
        if (!it->second->update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)))
            die("the firmware refused " + name + "=" + value + " (outside its limits)");
        return true;
    }
    if (name == "emptyPlate")
    {
        int e[4];
        if (std::sscanf(value.c_str(), "%d,%d,%d,%d", &e[0], &e[1], &e[2], &e[3]) != 4)
            die("emptyPlate needs F,B,L,R");
        config::ConfigField<uint16_t> *f[] = {&settings::emptyPlateF, &settings::emptyPlateB, &settings::emptyPlateL,
                                              &settings::emptyPlateR};
        for (int i = 0; i < 4; ++i)
        {
            const uint16_t u = static_cast<uint16_t>(e[i]);
            f[i]->update(reinterpret_cast<const uint8_t *>(&u), sizeof(u));
        }
        return true;
    }
    float a, b;
    if (name == "fwdKnee" || name == "turnKnee")
    {
        if (!parsePair(value, a, b))
            die(name + " needs in,out");
        setKnee(name == "fwdKnee" ? settings::leanForewardBackResponse : settings::leanSideToSideResponse, a, b, name);
        return true;
    }
    if (name == "revKnee")
    {
        if (value == "off" || value == "none")
        {
            opt.revCurve = false;
            return true;
        }
        if (!parsePair(value, a, b) || !(a > 0 && a < 1 && b > 0 && b < 1))
            die("revKnee needs in,out, each between 0 and 1 (or off)");
        opt.revCurve = true;
        opt.revExponent = lean::responseExponent(a, b);
        return true;
    }
    if (name == "revExponent")
    {
        opt.revCurve = true;
        opt.revExponent = std::strtof(value.c_str(), nullptr);
        return true;
    }
    if (name == "revMax")
        return opt.revMax = std::strtof(value.c_str(), nullptr), true;
    if (name == "sideTau")
        return opt.sideTau = std::strtof(value.c_str(), nullptr), true;
    if (name == "sideStart")
        return opt.sideStart = std::strtof(value.c_str(), nullptr), true;
    if (name == "sideFull")
        return opt.sideFull = std::strtof(value.c_str(), nullptr), true;
    if (name == "speedLimit")
        return opt.speedLimitMS = std::strtof(value.c_str(), nullptr), true;
    if (name == "frameLag")
        return opt.frameLagMs = std::strtof(value.c_str(), nullptr), true;
    if (name == "reverseSteer")
        return opt.reverseSteer = value == "1" || value == "on", true;
    return false;
}

// ------------------------------------------------------------ the chair
// Wheel status as the VESC frames arrived: a new frame whenever (t - age) moves.
struct WheelFeed
{
    uint32_t frames = 0, atMs = 0;
    float rpm = 0;
    bool have = false;
};

struct Replay
{
    Options opt;
    LeanDriveMode leanMode;
    brakecomp::Compensator brakeComp;
    RPMSetpointPID pid[2] = {RPMSetpointPID(RPMSetpointPID::defaultTuning()), RPMSetpointPID(RPMSetpointPID::defaultTuning())};
    leantargets::TurnSmoother turnSmoother;
    stopguard::Wheel stopGuard[2];
    float lastSent[2] = {0, 0};
    // standstillHold (main.cpp copy) state
    uint32_t movedAt = 0;
    bool held = false;
    // replay-only side smoothing state
    float sideSpeed = 0.0f;
    bool sideSeeded = false;
    bool calActive = false;
    int mode = DISARM;
    float yaw[2] = {NAN, NAN};
    WheelFeed wheel[2];

    // Outputs of the last tick
    struct Out
    {
        float speed = 0, turn = 0, speedFirmware = 0;
        float cmdL = 0, cmdR = 0;
        float targetL = 0, targetR = 0, sentL = 0, sentR = 0, smoothed = 0;
        float brakeShift = 0, launchShift = 0, lateralShift = 0, pivot = 0;
        int held = 0, stopped = 1;
    } out;

    void applyRuntime()
    {
        LINEAR_TO_RPM = 60.0f / settings::wheelCircumference.get();
        leanMode.updateResponseCurve();
        leanMode.settingsChanged();
        const auto t = settings::normalPid.tuning();
        pid[0].setTuning(t);
        pid[1].setTuning(t);
    }

    float measured(int side) const { return wheel[side].have ? wheel[side].rpm : 0.0f; }
    bool fresh(int side, uint32_t now, uint32_t ms) const
    {
        return wheel[side].frames != 0 && now - wheel[side].atMs <= ms;
    }

    void idleRpmDrive()
    {
        turnSmoother = {};
        for (auto &g : stopGuard)
            g.reset();
        out.targetL = out.targetR = out.sentL = out.sentR = out.smoothed = out.pivot = 0.0f;
    }

    // main.cpp copy: standstillHold()
    MotorTargets standstillHold(MotorTargets t, uint32_t now)
    {
        const float need = settings::standstillBreakaway.get();
        out.held = 0;
        if (!(need > 0.0f))
        {
            held = false;
            return t;
        }
        const float l = std::fabs(measured(0)), r = std::fabs(measured(1));
        if (l > STANDSTILL_STILL_RPM || r > STANDSTILL_STILL_RPM)
        {
            movedAt = now;
            held = false;
        }
        else if (now - movedAt >= STANDSTILL_HOLD_MS)
            held = true;
        if (!held)
            return t;
        if (std::fmax(std::fabs(t.left), std::fabs(t.right)) >= need)
        {
            held = false;
            movedAt = now;
            return t;
        }
        out.held = 1;
        return {0.0f, 0.0f};
    }

    // main.cpp copy: setMotorPower() up to what is sent (no CAN, no brake currents).
    void setMotorPower(MotorTargets targets, float dt, float leanForwardInches, float pivotDriftGain, uint32_t now)
    {
        const float fullRPM = MAX_SPEED * LINEAR_TO_RPM;
        const float maxRPM = opt.speedLimitMS * LINEAR_TO_RPM;
        const float lm = measured(0), rm = measured(1);
        const float measuredMean = 0.5f * (lm + rm);
        const leantargets::Wheels wheels = leantargets::shape(
            targets.left * fullRPM, targets.right * fullRPM, measuredMean, std::fmax(maxRPM, 1.0f),
            settings::turnCarrySpeed.get(), settings::crawlPivotSpeed.get(), settings::pivotSpinSpeed.get(),
            leanForwardInches, pivotDriftGain, settings::pivotDriftSetPoint.get());
        const float forwardTarget = 0.5f * (wheels.left + wheels.right);
        const float forward = 0.5f * (pid[0].smoothRPM(forwardTarget, dt, MAX_SPEED, MAX_ACCEL) +
                                      pid[1].smoothRPM(forwardTarget, dt, MAX_SPEED, MAX_ACCEL));
        const float turnRate = settings::turnMaxRate.get() +
                               wheels.pivot * std::fmax(settings::pivotTurnRate.get() - settings::turnMaxRate.get(), 0.0f);
        const float turn = turnSmoother.update(0.5f * (wheels.left - wheels.right), dt, now,
                                               settings::turnResponseTime.get(), turnRate);
        const float leftSmoothed = forward + turn, rightSmoothed = forward - turn;
        const float mean = constrain(0.5f * (leftSmoothed + rightSmoothed), measuredMean - MAX_RPM_COMMAND_DIFF,
                                     measuredMean + MAX_RPM_COMMAND_DIFF);
        const float halfDiff = 0.5f * (leftSmoothed - rightSmoothed);
        const leantargets::Wheels balanced = leantargets::balancePivot(
            constrain(mean + halfDiff, -maxRPM, maxRPM), constrain(mean - halfDiff, -maxRPM, maxRPM), lm, rm,
            settings::pivotLeadLimit.get(), wheels.left, wheels.right);
        float rpms[2] = {balanced.left, balanced.right};
        constexpr float TURN_BRAKE_MIN_DIFF_RPM = 5.0f, NO_PLUG_RPM = 15.0f;
        if (std::fabs(halfDiff) > TURN_BRAKE_MIN_DIFF_RPM)
        {
            const int o = halfDiff > 0.0f ? 0 : 1;
            rpms[o] = turnbrake::holdOutside(rpms[o], o == 0 ? lm : rm, o == 0 ? rm : lm, lastSent[o], NO_PLUG_RPM, maxRPM);
        }
        constexpr uint32_t STOP_GUARD_FRESH_MS = 100;
        rpms[0] = stopGuard[0].apply(rpms[0], lm, fresh(0, now, STOP_GUARD_FRESH_MS));
        rpms[1] = stopGuard[1].apply(rpms[1], rm, fresh(1, now, STOP_GUARD_FRESH_MS));
        lastSent[0] = rpms[0];
        lastSent[1] = rpms[1];
        out.targetL = wheels.left;
        out.targetR = wheels.right;
        out.sentL = rpms[0];
        out.sentR = rpms[1];
        out.smoothed = forward;
        out.pivot = wheels.pivot;
    }

    // The replay-only options, applied to the command the firmware produced.
    // With both off the firmware's targets pass through untouched.
    MotorTargets replayOptions(MotorTargets fw, float rollingMS)
    {
        const auto &tel = leanMode.getTelemetry();
        float speed = tel.speed;
        const float turn = tel.turn;
        out.speedFirmware = speed;
        const bool active = opt.revCurve || opt.sideTau > 0.0f || opt.revMax > 0.0f;
        if (!active || tel.stopped)
        {
            sideSeeded = false;
            return fw;
        }
        if (opt.revCurve && speed < 0.0f)
        {
            // shapeCommand gave -|raw|^e; take the lean back out and apply the reverse curve.
            const float e = settings::leanForewardBackResponse.get()[0] > 0.0f
                                ? lean::responseExponent(settings::leanForewardBackResponse.get()[0],
                                                         settings::leanForewardBackResponse.get()[1])
                                : 1.0f;
            const float rawMag = std::pow(-speed, 1.0f / e);
            speed = -std::pow(rawMag, opt.revExponent);
        }
        if (opt.revMax > 0.0f && speed < -opt.revMax)
            speed = -opt.revMax;
        if (opt.sideTau > 0.0f)
        {
            const float x = (std::fabs(turn) - opt.sideStart) / std::fmax(opt.sideFull - opt.sideStart, 1e-6f);
            const float t = x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
            const float w = t * t * (3.0f - 2.0f * t);
            const float tau = opt.sideTau * w;
            const float dt = settings::controlPeriod.get() / 1000.0f;
            if (!sideSeeded)
                sideSpeed = speed;
            sideSeeded = true;
            sideSpeed += dt / (tau + dt) * (speed - sideSpeed);
            speed = sideSpeed;
        }
        // Turn mixing, corner layout: LeanDriveMode::getTargetsFromSample's, recomputed
        // with the new speed. The same inputs the firmware used this tick.
        const float fade = lean::turnAuthorityFade(rollingMS / MAX_SPEED);
        float mixedTurn = constrain(turn, -1.0f, 1.0f) * lean::turnAuthority(fade) * lean::TurnReferenceKnobFraction;
        const float rs = lean::reverseSteerFor(rollingMS, opt.reverseSteer);
        if (rs != 1.0f)
            mixedTurn *= rs;
        const float bts = brakecomp::turnScaleFor(settings::brakeTurnFade.get(), leanMode.getBrakeLevel());
        if (bts < 1.0f)
            mixedTurn *= bts;
        out.speed = speed;
        return {constrain(speed + mixedTurn, -1.0f, 1.0f), constrain(speed - mixedTurn, -1.0f, 1.0f)};
    }

    // One control tick at `now` with the sensors at `raw`.
    void tick(uint32_t now, const int raw[4])
    {
        sensorInputs[PIN_F] = raw[0];
        sensorInputs[PIN_B] = raw[1];
        sensorInputs[PIN_L] = raw[2];
        sensorInputs[PIN_R] = raw[3];
        const float dt = settings::controlPeriod.get() / 1000.0f;
        // main.cpp: modeState.requiresSeat() -> sampleSensors() in LEAN
        leanMode.sampleSensors();
        if (calActive)
        {
            pid[0].reset();
            pid[1].reset();
            idleRpmDrive();
            out = Out{};
            return;
        }
        // main.cpp copy: the compensation block
        const auto status = [this](int s) { return brakecomp::WheelStatus{wheel[s].rpm, wheel[s].frames, wheel[s].atMs}; };
        leanMode.setBrakeLeanShift(brakeComp.update(status(0), status(1), settings::wheelCircumference.get(), now,
                                                    mode == LEAN, settings::brakeLeanComp.get()));
        leanMode.setBrakeLevel(brakeComp.level());
        const float launchAccel = brakeComp.valid() && brakeComp.speed() > -0.1f ? brakeComp.accel() : 0.0f;
        const float launch = launchAccel > 0.0f ? std::fmin(settings::launchLeanComp.get() * std::fmin(launchAccel, LAUNCH_COMP_MAX_ACCEL),
                                                           LAUNCH_COMP_MAX_SHIFT_IN)
                                                : 0.0f;
        leanMode.setLaunchLeanShift(launch);
        float yawSum = 0.0f;
        int yawCount = 0;
        for (float y : yaw)
            if (!std::isnan(y))
            {
                yawSum += y;
                ++yawCount;
            }
        const float gain = settings::turnLeanComp.get();
        const float lateral = yawCount ? brakeComp.lateralShiftFromYaw(gain, yawSum / yawCount) : brakeComp.lateralShift(gain);
        leanMode.setLateralLeanShift(lateral);
        const float filterTau = settings::leanFilterTime.get();
        leanMode.setLeanFilterAlpha(filterTau > 0.0f ? dt / (filterTau + dt) : 1.0f);
        if (mode != LEAN)
            leanMode.clearLeanFilter();
        out.brakeShift = leanMode.getBrakeLeanShift();
        out.launchShift = launch;
        out.lateralShift = lateral;

        const bool leanDriving = mode == LEAN;
        const float leanForwardInches = leanDriving ? leanMode.getForwardLeanInches() : 0.0f;
        const float rollingMS = 0.5f * (measured(0) + measured(1)) / LINEAR_TO_RPM;
        if (!leanDriving)
        {
            out.speed = out.turn = out.speedFirmware = out.cmdL = out.cmdR = 0.0f;
            out.held = 0;
            out.stopped = 1;
            sideSeeded = false;
            idleRpmDrive();
            return;
        }
        leanMode.setTurnKnobScale(lean::TurnReferenceKnobFraction);
        leanMode.setReverseSteer(lean::reverseSteerFor(rollingMS, opt.reverseSteer));
        leanMode.setRollingFraction(rollingMS / MAX_SPEED);
        MotorTargets targets = leanMode.getTargetsFromSample();
        const auto &tel = leanMode.getTelemetry();
        out.speed = tel.speed;
        out.turn = tel.turn;
        out.stopped = tel.stopped ? 1 : 0;
        targets = replayOptions(targets, rollingMS);
        out.cmdL = targets.left;
        out.cmdR = targets.right;
        targets = standstillHold(targets, now);
        setMotorPower(targets, dt, leanForwardInches, settings::pivotDriftGain.get(), now);
    }

    void setMode(int m)
    {
        if (m == mode)
            return;
        // ModeStateMachine: entering DISARM clears the smoothers; entering LEAN
        // from anywhere resets the lean calibration (transition.resetLean).
        if (m == DISARM)
        {
            pid[0].reset();
            pid[1].reset();
        }
        if (m == LEAN)
            leanMode.reset();
        mode = m;
    }
};

std::vector<std::string> split(const std::string &line)
{
    std::vector<std::string> f;
    std::stringstream ss(line);
    std::string x;
    while (std::getline(ss, x, ','))
        f.push_back(x);
    return f;
}

float num(const std::string &s)
{
    if (s == "nan" || s.empty())
        return NAN;
    return std::strtof(s.c_str(), nullptr);
}
} // namespace

int main(int argc, char **argv)
{
    if (argc < 3)
    {
        std::fprintf(stderr, "usage: lean_replay INPUT OUTPUT [name=value ...]\n");
        return 2;
    }
    {
        const uint8_t corner = static_cast<uint8_t>(lean::SensorLayout::Corner);
        settings::sensorLayout.update(&corner, 1);
    }
    std::ifstream in(argv[1]);
    if (!in)
        die(std::string("cannot read ") + argv[1]);
    std::vector<Sample> samples;
    std::vector<Event> events;
    std::vector<std::pair<std::string, std::string>> rideSettings;
    std::string line;
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty() || line[0] == '#')
            continue;
        const auto f = split(line);
        if (f[0] == "S" && f.size() >= 13)
        {
            Sample s;
            s.t = static_cast<uint32_t>(std::strtoul(f[1].c_str(), nullptr, 10));
            s.mode = std::atoi(f[2].c_str());
            for (int i = 0; i < 4; ++i)
                s.raw[i] = std::atoi(f[3 + i].c_str());
            s.rpm[0] = num(f[7]);
            s.rpm[1] = num(f[8]);
            s.age[0] = std::atoi(f[9].c_str());
            s.age[1] = std::atoi(f[10].c_str());
            s.yaw[0] = num(f[11]);
            s.yaw[1] = num(f[12]);
            samples.push_back(s);
        }
        else if (f[0] == "K" && f.size() >= 3)
            events.push_back({'K', static_cast<uint32_t>(std::strtoul(f[1].c_str(), nullptr, 10)), {num(f[2]), 0, 0, 0}});
        else if ((f[0] == "C" || f[0] == "R") && f.size() >= 6)
            events.push_back({f[0][0], static_cast<uint32_t>(std::strtoul(f[1].c_str(), nullptr, 10)),
                              {num(f[2]), num(f[3]), num(f[4]), num(f[5])}});
        else if (f[0] == "E" && f.size() >= 2)
            events.push_back({'E', static_cast<uint32_t>(std::strtoul(f[1].c_str(), nullptr, 10)), {}});
        else if (f[0] == "P" && f.size() >= 3)
            rideSettings.push_back({f[1], line.substr(2 + f[1].size() + 1)}); // the value may hold commas
    }

    Replay r;
    std::map<std::string, std::string> overrides;
    for (int i = 3; i < argc; ++i)
    {
        const std::string a = argv[i];
        const auto eq = a.find('=');
        if (eq == std::string::npos)
            die("expected name=value, got " + a);
        overrides[a.substr(0, eq)] = a.substr(eq + 1);
    }
    for (const auto &p : rideSettings)
        if (!applySetting(p.first, p.second, r.opt))
            die("unknown setting " + p.first);
    for (const auto &p : overrides)
        if (!applySetting(p.first, p.second, r.opt))
            die("unknown setting " + p.first);
    r.applyRuntime();
    r.leanMode.resetDynamicGains();

    std::FILE *out = std::fopen(argv[2], "w");
    if (!out)
        die(std::string("cannot write ") + argv[2]);
    std::fprintf(out, "time_ms,speed,turn,speedFw,cmdL,cmdR,targetL,targetR,sentL,sentR,smoothed,brakeShift,"
                      "launchShift,lateralShift,pivot,held,stopped\n");

    const uint32_t period = settings::controlPeriod.get();
    size_t ev = 0;
    const auto reachOverridden = overrides.count("reachForward") || overrides.count("reachBack") ||
                                 overrides.count("reachLeft") || overrides.count("reachRight");
    for (size_t k = 0; k < samples.size(); ++k)
    {
        const Sample &s = samples[k];
        const Sample &p = k ? samples[k - 1] : s;
        // Ticks between the previous sample and this one, the last one at s.t. Across a
        // gap in the log (records the card dropped) only the one tick at s.t: nothing
        // is known in between, and lean_replay.py leaves the second after a gap unscored.
        constexpr uint32_t MaxGapMs = 100;
        std::vector<uint32_t> ticks;
        for (uint32_t t = s.t;; t -= period)
        {
            ticks.insert(ticks.begin(), t);
            if (!k || s.t - p.t > MaxGapMs || t < p.t + period + 1)
                break;
        }
        for (uint32_t now : ticks)
        {
            r.setMode(s.mode); // first: entering LEAN clears the calibration, events below may set one
            while (ev < events.size() && events[ev].t <= now)
            {
                const Event &e = events[ev++];
                if (e.kind == 'C')
                {
                    // calibrate() averages analogRead: feed it the averages it logged.
                    sensorInputs[PIN_F] = static_cast<int>(e.v[0]);
                    sensorInputs[PIN_B] = static_cast<int>(e.v[1]);
                    sensorInputs[PIN_L] = static_cast<int>(e.v[2]);
                    sensorInputs[PIN_R] = static_cast<int>(e.v[3]);
                    r.leanMode.calibrate();
                    r.calActive = true;
                }
                else if (e.kind == 'E')
                    r.calActive = false;
                else if (e.kind == 'K' && !overrides.count("speedLimit"))
                    r.opt.speedLimitMS = e.v[0]; // main.cpp slews a lower cap down at MAX_ACCEL; here it steps
                else if (e.kind == 'R' && !reachOverridden)
                {
                    const char *names[] = {"reachForward", "reachBack", "reachLeft", "reachRight"};
                    for (int i = 0; i < 4; ++i)
                        applySetting(names[i], std::to_string(e.v[i]), r.opt);
                    r.applyRuntime();
                }
            }
            // Wheel status: sample k's frame once it has arrived (t - age), else the previous one.
            for (int side = 0; side < 2; ++side)
            {
                const Sample &src =
                    (s.age[side] < 255 && static_cast<float>(now) >= s.t - s.age[side] + r.opt.frameLagMs) ? s : p;
                if (src.age[side] >= 255 || std::isnan(src.rpm[side]))
                    continue;
                const uint32_t at = src.t - src.age[side];
                if (!r.wheel[side].have || at != r.wheel[side].atMs)
                {
                    r.wheel[side].frames++;
                    r.wheel[side].atMs = at;
                }
                r.wheel[side].rpm = src.rpm[side];
                r.wheel[side].have = true;
            }
            r.yaw[0] = s.yaw[0];
            r.yaw[1] = s.yaw[1];
            // Seat readings between samples are not logged: interpolate.
            int raw[4];
            const float w = (s.t == p.t) ? 1.0f : static_cast<float>(now - p.t) / static_cast<float>(s.t - p.t);
            for (int i = 0; i < 4; ++i)
                raw[i] = static_cast<int>(std::lround(p.raw[i] + w * (s.raw[i] - p.raw[i])));
            if (now == s.t)
                std::memcpy(raw, s.raw, sizeof(raw));
            r.tick(now, raw);
        }
        const auto &o = r.out;
        std::fprintf(out, "%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%d,%d\n", s.t, o.speed,
                     o.turn, o.speedFirmware, o.cmdL, o.cmdR, o.targetL, o.targetR, o.sentL, o.sentR, o.smoothed,
                     o.brakeShift, o.launchShift, o.lateralShift, o.pivot, o.held, o.stopped);
    }
    std::fclose(out);
    return 0;
}
