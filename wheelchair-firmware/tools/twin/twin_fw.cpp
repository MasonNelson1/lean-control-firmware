// The firmware in the loop: src/main.cpp compiled UNCHANGED on the laptop.
//
// This file #includes main.cpp, so every static in it (updateDrive,
// setMotorPower, standstillHold, the stop-band guard, the reverse brake, the
// lean code it calls) is the real one from whatever src/ tree the build points
// at. A firmware change is a twin change; nothing here copies control logic.
// The hardware is replaced by the stand-ins in stubs/ (Arduino.h: millis and
// the ADC; FlexCAN_T4.h: records the CAN frames; EEPROM.h: blank, like a new
// Teensy; sd_store_stub.cpp: the card thread does nothing).
//
// What the twin does by hand instead of through main.cpp's loop() (all glue,
// none of it decides a wheel command):
//   - VESC STATUS_1 frames: written straight into measuredMotors[] (what
//     vescHandleFrame would store), at the rate the plant says.
//   - VESC IMU yaw: fed to gyroYaw[] (what updateGyroYaw does), at 20 Hz.
//   - Mode changes: modeState.begin(mode) plus the resets applySeatedLatch()
//     does on a change (lean reset on LEAN entry, smoother resets on DISARM).
//   - The calibrate button: leanMode.beginCalibration() then
//     updateCalibration(button released), what updateDrive does for a short press.
//   - The speed knob: userMaxSpeedMS set directly (applyKnobs).
// loop()'s other work (Bluetooth, buttons, regen controller, SD, telemetry,
// LEDs) is not run: none of it changes a wheel command in LEAN.
#define setup twin_firmware_setup
#define loop twin_firmware_loop
#include "main.cpp"
#undef setup
#undef loop

#include "twin_fw.h"

#include <cctype>
#include <cstdlib>
#include <string>

namespace twinfw
{
namespace
{
uint32_t lastImuMs = 0;

std::string squash(const char *s)
{
    std::string out;
    for (; *s; ++s)
        if (std::isalnum(static_cast<unsigned char>(*s)))
            out += static_cast<char>(std::tolower(static_cast<unsigned char>(*s)));
    return out;
}

// Short names (the same as tools/lean_replay uses) for the settings people tune.
struct Alias
{
    const char *name;
    const config::Field *field;
};
const Alias aliases[] = {
    {"reachForward", &settings::reachForward}, {"reachBack", &settings::reachBack},
    {"reachLeft", &settings::reachLeft}, {"reachRight", &settings::reachRight},
    {"deadzone", &settings::cornerDeadzone}, {"passiveMargin", &settings::passiveMargin},
    {"brakeComp", &settings::brakeLeanComp}, {"brakeTurnFade", &settings::brakeTurnFade},
    {"launchComp", &settings::launchLeanComp}, {"turnComp", &settings::turnLeanComp},
    {"leanFilter", &settings::leanFilterTime},
    {"lowTau", &settings::normalPid.lowTau}, {"highTau", &settings::normalPid.highTau},
    {"kd", &settings::normalPid.kd}, {"maxJerk", &settings::normalPid.maxJerk},
    {"turnResponseTime", &settings::turnResponseTime}, {"turnMaxRate", &settings::turnMaxRate},
    {"turnCarrySpeed", &settings::turnCarrySpeed}, {"crawlPivotSpeed", &settings::crawlPivotSpeed},
    {"pivotSpinSpeed", &settings::pivotSpinSpeed}, {"pivotTurnRate", &settings::pivotTurnRate},
    {"pivotLeadLimit", &settings::pivotLeadLimit}, {"pivotDriftGain", &settings::pivotDriftGain},
    {"pivotDriftSetPoint", &settings::pivotDriftSetPoint}, {"wheelHoldBrake", &settings::wheelHoldBrake},
    {"wheelHoldBrakeGain", &settings::wheelHoldBrakeGain},
    {"fwdKnee", &settings::leanForewardBackResponse}, {"turnKnee", &settings::leanSideToSideResponse},
    {"controlPeriod", &settings::controlPeriod},
};

// By registry id: settings that older builds (the game build, 8512b7dc) do not have.
struct IdAlias
{
    const char *name;
    uint16_t id;
};
// Option D's body model (135-139, 2026-12-09): by id too, so builds from before
// them still compile; on those, and on any build without D, they do nothing.
const IdAlias idAliases[] = {{"breakaway", 134},      {"reverseBrake", 133},   {"intentFwdGain", 135},
                             {"intentSideGain", 136}, {"intentYawGain", 137},  {"intentBodyHz", 138},
                             {"intentBodyDamping", 139}};

config::Field *findField(const std::string &name)
{
    for (const IdAlias &a : idAliases)
        if (name == a.name)
            return settings::registry().find(a.id);
    for (const Alias &a : aliases)
        if (name == a.name)
            return settings::registry().find(a.field->id);
    char *end = nullptr;
    const long id = std::strtol(name.c_str(), &end, 10);
    if (end && *end == 0 && !name.empty())
        return settings::registry().find(static_cast<uint16_t>(id));
    const std::string want = squash(name.c_str());
    for (const config::Field *f = settings::registry().fields(); f; f = f->next())
        if (squash(f->info.name) == want)
            return settings::registry().find(f->id);
    return nullptr;
}

template <class T> bool put(config::Field &f, T v) { return f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); }

void applyRuntime()
{
    // main.cpp's own applyRuntimeSettings(): circumference, response curves,
    // smoother tuning, everything a settings write refreshes on the chair.
    applyRuntimeSettings();
}
} // namespace

void boot(float knobMS)
{
    twinMillis = 0;
    can1.sent.clear();
    motors = {settings::leftVesc.get(), settings::rightVesc.get()};
    twin_firmware_setup();
    motors = {settings::leftVesc.get(), settings::rightVesc.get()};
    userMaxSpeedMS = knobMS;
    speedLimitMS = knobMS; // main.cpp's own cap starts there (the knob was set long before)
    modeState.begin(DISARM);
}

std::string set(const std::string &name, const std::string &value)
{
    if (name == "emptyPlate")
    {
        int e[4];
        if (std::sscanf(value.c_str(), "%d,%d,%d,%d", &e[0], &e[1], &e[2], &e[3]) != 4)
            return "emptyPlate needs F,B,L,R";
        config::Field *fs[] = {&settings::emptyPlateF, &settings::emptyPlateB, &settings::emptyPlateL, &settings::emptyPlateR};
        for (int i = 0; i < 4; ++i)
            if (!put(*fs[i], static_cast<uint16_t>(e[i])))
                return "the firmware refused emptyPlate=" + value;
        applyRuntime();
        return "";
    }
    config::Field *f = findField(name);
    if (!f)
        return "no setting called '" + name + "'";
    bool ok = false;
    switch (f->type)
    {
    case config::Type::F32:
        ok = put(*f, std::strtof(value.c_str(), nullptr));
        break;
    case config::Type::U8:
        ok = put(*f, static_cast<uint8_t>(std::strtoul(value.c_str(), nullptr, 10)));
        break;
    case config::Type::U16:
        ok = put(*f, static_cast<uint16_t>(std::strtoul(value.c_str(), nullptr, 10)));
        break;
    case config::Type::U32:
        ok = put(*f, static_cast<uint32_t>(std::strtoul(value.c_str(), nullptr, 10)));
        break;
    case config::Type::I32:
        ok = put(*f, static_cast<int32_t>(std::strtol(value.c_str(), nullptr, 10)));
        break;
    case config::Type::Boolean:
        ok = put(*f, static_cast<uint8_t>(value == "1" || value == "on" || value == "true"));
        break;
    case config::Type::Profile:
    {
        // A response curve as its knee "in,out" (the SignedPower editor).
        float pair[2];
        if (std::sscanf(value.c_str(), "%f,%f", &pair[0], &pair[1]) != 2 &&
            std::sscanf(value.c_str(), "%f:%f", &pair[0], &pair[1]) != 2)
            return name + " needs in,out";
        uint8_t bytes[1 + sizeof(pair)];
        bytes[0] = static_cast<uint8_t>(config::Editor::SignedPower);
        std::memcpy(bytes + 1, pair, sizeof(pair));
        ok = f->update(bytes, sizeof(bytes));
        break;
    }
    default:
        return name + ": this type of setting cannot be set from the twin";
    }
    if (!ok)
        return "the firmware refused " + name + "=" + value + " (outside its limits?)";
    applyRuntime();
    return "";
}

bool get(const std::string &name, float &out)
{
    config::Field *f = findField(name);
    if (!f || f->type != config::Type::F32)
        return false;
    uint8_t buf[8];
    config::Writer w(buf, sizeof(buf));
    f->value(w);
    std::memcpy(&out, buf, sizeof(float));
    return true;
}

void setMode(int mode, uint32_t now)
{
    twinMillis = now;
    const common::mode before = modeState.current();
    const common::mode m = mode == 0 ? LEAN : mode == 1 ? REMOTE : mode == 3 ? ASSIST : DISARM;
    if (m == before)
        return;
    modeState.begin(m);
    // applySeatedLatch()'s resets on a change.
    if (m == DISARM)
    {
        leanMode.cancelCalibration();
        leftRPMSetpointPID.reset();
        rightRPMSetpointPID.reset();
        assistMode.reset();
    }
    if (m == LEAN)
        leanMode.reset();
}

void calibrate(uint32_t now, const int raw[4])
{
    twinMillis = now;
    twinAnalog[common::PIN_F] = raw[0];
    twinAnalog[common::PIN_B] = raw[1];
    twinAnalog[common::PIN_L] = raw[2];
    twinAnalog[common::PIN_R] = raw[3];
    // updateDrive's short CAL press: beginCalibration, then the release.
    leftRPMSetpointPID.reset();
    rightRPMSetpointPID.reset();
    leanMode.beginCalibration(now);
    leanMode.sampleSensors();
    leanMode.updateCalibration(now, false);
}

void vescStatus(int side, float wheelRpm, float current, float duty, uint32_t now)
{
    VescStatus &m = measuredMotors[side];
    m.erpm = static_cast<int32_t>(lroundf(wheelRpm * VESC_ERPM_PER_WHEEL_RPM));
    m.current = current;
    m.duty = duty;
    ++m.rpmFrames;
    ++m.frames;
    m.lastRpmMs = now;
}

void imuYaw(float leftTurnRadS, uint32_t now)
{
    // The VESC IMU at 20 Hz (CONTROL-SYSTEM.md: "IMU at 50 Hz (20 Hz)"), mounted
    // level: gravity on z, the turn rate on z in deg/s. gyro_yaw.h learns the
    // vertical and the offset at standstill, as on the chair.
    if (now - lastImuMs < 50)
        return;
    lastImuMs = now;
    const VescStatus &l = measuredMotors[0], &r = measuredMotors[1];
    const auto fresh = [now](const VescStatus &m) { return m.rpmFrames != 0 && now - m.lastRpmMs <= brakecomp::StaleMs; };
    const bool still = gyroyaw::wheelsStill(l.erpm / VESC_ERPM_PER_WHEEL_RPM, r.erpm / VESC_ERPM_PER_WHEEL_RPM,
                                            fresh(l) && fresh(r));
    const float acc[3] = {0.0f, 0.0f, 1.0f};
    const float gyro[3] = {0.0f, 0.0f, leftTurnRadS * 57.29578f};
    for (auto &g : gyroYaw)
        g.take(acc, gyro, now, still);
}

void tick(uint32_t now, const int raw[4], Command out[2], Internals *in)
{
    twinMillis = now;
    twinAnalog[common::PIN_F] = raw[0];
    twinAnalog[common::PIN_B] = raw[1];
    twinAnalog[common::PIN_L] = raw[2];
    twinAnalog[common::PIN_R] = raw[3];
    can1.sent.clear();
    updateDrive();
    for (const CAN_message_t &m : can1.sent)
    {
        if (!m.flags.extended)
            continue;
        const uint8_t id = m.id & 0xFF, type = (m.id >> 8) & 0xFF;
        const int side = id == motors.leftId ? 0 : id == motors.rightId ? 1 : -1;
        if (side < 0)
            continue;
        const int32_t v = static_cast<int32_t>((uint32_t(m.buf[0]) << 24) | (uint32_t(m.buf[1]) << 16) |
                                               (uint32_t(m.buf[2]) << 8) | uint32_t(m.buf[3]));
        Command &c = out[side];
        c.fresh = true;
        if (type == VESC_SET_ERPM)
        {
            c.kind = Command::Rpm;
            c.value = v / VESC_ERPM_PER_WHEEL_RPM;
            c.erpm = v;
        }
        else if (type == VESC_SET_CURRENT_BRAKE)
        {
            c.kind = Command::Brake;
            c.value = v / 1000.0f;
        }
        else if (type == VESC_SET_CURRENT)
        {
            c.kind = Command::Current;
            c.value = v / 1000.0f;
        }
        else if (type == VESC_SET_DUTY)
        {
            c.kind = Command::Duty;
            c.value = v / 100000.0f;
        }
    }
    if (in)
    {
        const auto &tel = leanMode.getTelemetry();
        in->speed = tel.speed;
        in->turn = tel.turn;
        in->stopped = tel.stopped;
        in->targetL = motorTelemetry.leftTargetRPM;
        in->targetR = motorTelemetry.rightTargetRPM;
        in->sentL = motorTelemetry.leftSmoothedRPM;
        in->sentR = motorTelemetry.rightSmoothedRPM;
        in->pivot = sdLogPivotWeight;
        in->brakeLevel = leanMode.getBrakeLevel();
        in->guardL = stopGuard[0].engaged();
        in->guardR = stopGuard[1].engaged();
        const auto &c = leanMode.getCentreOfPressure();
        const auto &n = leanMode.getNeutral();
        in->copX = c.at.x;
        in->copY = c.at.y;
        in->copDx = c.valid && n.valid ? c.at.x - n.at.x : NAN;
        in->copDy = c.valid && n.valid ? c.at.y - n.at.y : NAN;
        in->seated = leanMode.isSeated();
        in->mode = modeState.current() == LEAN ? 0 : modeState.current() == REMOTE ? 1 : modeState.current() == DISARM ? 2 : 3;
    }
}

float erpmPerWheelRpm() { return VESC_ERPM_PER_WHEEL_RPM; }
float wheelCircumference() { return settings::wheelCircumference.get(); }
uint32_t controlPeriodMs() { return settings::controlPeriod.get(); }

// Lean geometry for the rider model: the raw counts whose CoP (as the firmware
// computes it, with this empty plate and these gains) is the given point. The
// firmware's own cornerForces/centreOfPressure, inverted by Newton steps.
bool rawForCop(float x, float y, float load, int raw[4])
{
    // Forces f on the four corners (lean_layout.h CornerPositions) with CoP
    // sum(f p) / sum(f) = (x, y): bilinear weights, solved by Newton on
    // continuous values, kept inside the plate (0..1). Then counts = empty plate
    // + force / gain, so the firmware's cornerForces gives these forces back.
    const lean::Counts empty = leanMode.emptyPlateInUse();
    const float gains[4] = {settings::cornerGainF.get(), settings::cornerGainB.get(), settings::cornerGainL.get(),
                            settings::cornerGainR.get()};
    const auto &P = lean::CornerPositions;
    float w[4];
    const auto weights = [&](double u, double v) {
        w[0] = static_cast<float>((1 - u) * v);       // F front-left
        w[1] = static_cast<float>((1 - u) * (1 - v)); // B back-left
        w[2] = static_cast<float>(u * (1 - v));       // L back-right
        w[3] = static_cast<float>(u * v);             // R front-right
    };
    const auto cop = [&](double u, double v, double &cx, double &cy) {
        weights(u, v);
        double sx = 0, sy = 0, sw = 0;
        for (int i = 0; i < 4; ++i)
        {
            sx += w[i] * P[i].x;
            sy += w[i] * P[i].y;
            sw += w[i];
        }
        cx = sx / sw;
        cy = sy / sw;
    };
    double u = 0.5, v = 0.5;
    for (int it = 0; it < 40; ++it)
    {
        double cx, cy, xu, yu, xv, yv;
        const double h = 1e-5;
        cop(u, v, cx, cy);
        const double ex = x - cx, ey = y - cy;
        if (std::fabs(ex) < 1e-5 && std::fabs(ey) < 1e-5)
            break;
        cop(u + h, v, xu, yu);
        cop(u, v + h, xv, yv);
        const double a = (xu - cx) / h, b = (xv - cx) / h, c = (yu - cy) / h, d = (yv - cy) / h;
        const double det = a * d - b * c;
        if (std::fabs(det) < 1e-12)
            break;
        u = std::fmin(std::fmax(u + (d * ex - b * ey) / det, 0.0), 1.0);
        v = std::fmin(std::fmax(v + (-c * ex + a * ey) / det, 0.0), 1.0);
    }
    weights(u, v);
    for (int i = 0; i < 4; ++i)
        raw[i] = static_cast<int>(lroundf(empty[i] + load * w[i] / (gains[i] > 0 ? gains[i] : 1.0f)));
    return true;
}
} // namespace twinfw
