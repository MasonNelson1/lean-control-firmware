// Braking lean compensation: the acceleration estimate and CoP shift
// (src/brake_lean_comp.h), its setting, and the shift applied through the real
// LeanDriveMode on the corner layout. Does not command hardware.
#include "brake_lean_comp.h"
#include "driveModes/LeanDriveMode.h"
#include "driveModes/lean_layout.h"
#include "config/DriveSettings.h"
#include "telemetry/Telemetry.h"
#include <Arduino.h>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>

static std::string messages;
void telemetry::Telemetry::logf(const char *format, ...)
{
    char line[256];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    assert(length > 0 && length < 256); // the firmware drops longer lines entirely
    messages += line;
}

namespace
{
    using brakecomp::Compensator;
    using brakecomp::shiftFor;
    using brakecomp::WheelStatus;

    bool near(float a, float b, float tolerance) { return std::fabs(a - b) <= tolerance; }

    constexpr float Circumference = common::WHEEL_CIRCUMFERENCE_M;
    constexpr uint32_t TickMs = 5;    // control period
    constexpr int TicksPerStatus = 4; // STATUS_1 every 20 ms

    // The chair as the firmware sees it: a 5 ms control tick, each VESC reporting
    // its wheel speed every 20 ms, the right one 10 ms after the left.
    struct Chair
    {
        Compensator comp;
        uint32_t now = 1000;
        int ticks = 0;
        float speed; // true speed, m/s, forward positive
        float reverseGain = 0.0f; // Compensator::update's reverse gain (0 = off, as before 2026-12-09)
        WheelStatus left{}, right{};

        explicit Chair(float startSpeed) : speed(startSpeed) {}

        // One control tick at acceleration `accel` (m/s²). feed = false: the
        // VESCs have gone silent. Returns the shift.
        float tick(float accel, float gain, bool lean = true, bool feed = true)
        {
            now += TickMs;
            speed += accel * TickMs / 1000.0f;
            const float rpm = speed * 60.0f / Circumference;
            if (feed && ticks % TicksPerStatus == 0)
                left = {rpm, left.frames + 1, now};
            if (feed && ticks % TicksPerStatus == 2)
                right = {rpm, right.frames + 1, now};
            ++ticks;
            return comp.update(left, right, Circumference, now, lean, gain, reverseGain);
        }

        float run(int count, float accel, float gain)
        {
            float shift = 0;
            for (int i = 0; i < count; ++i)
                shift = tick(accel, gain);
            return shift;
        }
    };

    // Each wheel's own acceleration (wheelAccel, for DBG SLIP): the two are
    // filtered separately, and accel() is their mean.
    void perWheelAcceleration()
    {
        Compensator comp;
        WheelStatus left{}, right{};
        const float rpmPerMS = 60.0f / Circumference;
        // The left wheel holds 2 m/s; the right speeds up at 3 m/s² (it has broken loose).
        float rightSpeed = 2.0f;
        uint32_t now = 1000;
        for (int i = 0; i < 100; ++i)
        {
            now += 20;
            rightSpeed += 3.0f * 0.02f;
            left = {2.0f * rpmPerMS, left.frames + 1, now};
            right = {rightSpeed * rpmPerMS, right.frames + 1, now};
            comp.update(left, right, Circumference, now, true, 0.0f);
        }
        assert(near(comp.wheelAccel(0), 0.0f, 0.01f) && near(comp.wheelAccel(1), 3.0f, 0.05f));
        assert(near(comp.accel(), 0.5f * (comp.wheelAccel(0) + comp.wheelAccel(1)), 1e-6f));
        // Outside LEAN it starts over, like the rest of the estimate.
        comp.update(left, right, Circumference, now + 5, false, 0.0f);
        assert(comp.wheelAccel(0) == 0.0f && comp.wheelAccel(1) == 0.0f);
    }

    void shiftMath()
    {
        // gain x deceleration at speed; nothing when speeding up, reversing or slow.
        assert(near(shiftFor(0.5f, -2.0f, 2.0f), 1.0f, 1e-6f));
        assert(shiftFor(0.5f, 2.0f, 2.0f) == 0.0f);   // accelerating
        assert(shiftFor(0.5f, 0.0f, 2.0f) == 0.0f);
        assert(shiftFor(0.5f, -2.0f, -2.0f) == 0.0f); // rolling backwards
        assert(shiftFor(0.5f, -2.0f, 0.0f) == 0.0f);  // standstill
        assert(shiftFor(0.5f, -2.0f, brakecomp::FadeStartMS) == 0.0f);
        // The fade is a straight ramp from FadeStartMS to FadeFullMS, no step at either end.
        const float mid = 0.5f * (brakecomp::FadeStartMS + brakecomp::FadeFullMS);
        assert(near(shiftFor(0.5f, -2.0f, mid), 0.5f, 1e-5f));
        assert(shiftFor(0.5f, -2.0f, brakecomp::FadeStartMS + 0.001f) < 0.01f);
        assert(near(shiftFor(0.5f, -2.0f, brakecomp::FadeFullMS), 1.0f, 1e-5f));
        assert(near(shiftFor(0.5f, -2.0f, brakecomp::FadeFullMS - 0.001f), 1.0f, 0.01f));
        // Capped, however hard the stop or high the gain.
        assert(shiftFor(3.0f, -2.0f, 2.0f) == brakecomp::MaxShiftIn);
        assert(shiftFor(1.0f, -50.0f, 2.0f) == brakecomp::MaxShiftIn);
        // A skidding wheel's deceleration is believed only up to MaxBelievedDecel.
        assert(near(shiftFor(0.5f, -50.0f, 2.0f), 0.5f * brakecomp::MaxBelievedDecel, 1e-6f));
        assert(near(shiftFor(0.5f, -brakecomp::MaxBelievedDecel, 2.0f), shiftFor(0.5f, -9.0f, 2.0f), 1e-6f));
        // Gain 0 (off), negative or nan: exactly zero.
        assert(shiftFor(0.0f, -2.0f, 2.0f) == 0.0f);
        assert(shiftFor(-1.0f, -2.0f, 2.0f) == 0.0f);
        assert(shiftFor(std::nanf(""), -2.0f, 2.0f) == 0.0f);
        assert(shiftFor(0.5f, std::nanf(""), 2.0f) == 0.0f);
    }

    void accelerationFromARamp()
    {
        // Slowing at 2 m/s² from 3 m/s: the estimate settles on -2 and stays
        // there. Differencing on every 5 ms tick instead of on each new 20 ms
        // status would swing between 0 and -8.
        Chair chair(3.0f);
        chair.run(100, -2.0f, 0.0f); // 0.5 s = 5.5 time constants
        float low = 0, high = -100;
        for (int i = 0; i < 40; ++i)
        {
            chair.tick(-2.0f, 0.0f);
            low = std::fmin(low, chair.comp.accel());
            high = std::fmax(high, chair.comp.accel());
        }
        assert(chair.comp.valid());
        assert(near(low, -2.0f, 0.03f) && near(high, -2.0f, 0.03f));
        assert(near(chair.comp.speed(), chair.speed, 0.05f)); // at most one status behind

        // The filter is a low-pass of about FilterTauS: one time constant after a
        // step from steady speed the estimate is near 63% of the way.
        Chair step(3.0f);
        step.run(60, 0.0f, 0.0f);
        assert(near(step.comp.accel(), 0.0f, 0.001f));
        step.run(static_cast<int>(brakecomp::FilterTauS * 1000 / TickMs), -2.0f, 0.0f);
        assert(step.comp.accel() < -0.9f && step.comp.accel() > -1.5f);

        // Speeding up reads positive.
        Chair faster(1.0f);
        faster.run(120, 1.5f, 0.0f);
        assert(near(faster.comp.accel(), 1.5f, 0.03f));
    }

    void shiftWhileBraking()
    {
        // Gain 0.5 in per m/s² at 2 m/s²: 1 inch.
        Chair chair(3.0f);
        assert(near(chair.run(120, -2.0f, 0.5f), 1.0f, 0.02f));
        const float returned = chair.tick(-2.0f, 0.5f);
        assert(chair.comp.shift() == returned);
        // Capped at MaxShiftIn.
        Chair capped(3.0f);
        assert(capped.run(120, -2.0f, 3.0f) == brakecomp::MaxShiftIn);

        // Gain 0 (the default): exactly zero on every tick, and the estimate
        // still runs so DBG BLC can log it.
        Chair off(3.0f);
        for (int i = 0; i < 120; ++i)
            assert(off.tick(-2.0f, 0.0f) == 0.0f);
        assert(near(off.comp.accel(), -2.0f, 0.03f) && off.comp.moving());

        // Speeding up, forward: nothing.
        Chair faster(1.0f);
        for (int i = 0; i < 120; ++i)
            assert(faster.tick(2.0f, 1.0f) == 0.0f);
        // Rolling backwards, speeding up or slowing: nothing.
        Chair reversing(-1.0f);
        for (int i = 0; i < 120; ++i)
            assert(reversing.tick(-1.0f, 1.0f) == 0.0f);
        assert(reversing.comp.accel() < -0.9f && reversing.comp.moving());
        Chair reverseStop(-2.0f);
        for (int i = 0; i < 120; ++i)
            assert(reverseStop.tick(1.0f, 1.0f) == 0.0f);
        // Creeping under the threshold: nothing, and no DBG BLC line.
        Chair creeping(0.19f);
        for (int i = 0; i < 20; ++i)
            assert(creeping.tick(-0.5f, 3.0f) == 0.0f);
        assert(!creeping.comp.moving());
    }

    void fadesOutAtTheEndOfAStop()
    {
        // 1 m/s² from 1 m/s down to standstill with gain 1: about 1 inch at
        // speed, then down to zero without a step, and zero from 0.2 m/s.
        Chair chair(1.0f);
        float previous = 0, peak = 0, biggestStep = 0;
        bool reachedZero = false;
        for (int i = 0; i < 300; ++i)
        {
            const float accel = chair.speed > 0.0f ? -1.0f : 0.0f;
            const float shift = chair.tick(accel, 1.0f);
            if (i > 0)
                biggestStep = std::fmax(biggestStep, std::fabs(shift - previous));
            peak = std::fmax(peak, shift);
            if (chair.comp.speed() <= brakecomp::FadeStartMS)
            {
                assert(shift == 0.0f);
                reachedZero = true;
            }
            previous = shift;
        }
        assert(reachedZero && previous == 0.0f);
        assert(near(peak, 1.0f, 0.03f));
        // The filter's rise at the start is the fastest change: 20 ms of a 90 ms
        // low-pass on 1 inch. Nothing jumps at the threshold.
        assert(biggestStep < 0.2f);
    }

    void staleAndNotLean()
    {
        // The VESCs go silent mid-stop: the shift holds while the last status is
        // under StaleMs old, then drops to zero and the estimate starts over.
        Chair chair(3.0f);
        assert(chair.run(120, -2.0f, 0.5f) > 0.9f);
        const uint32_t lastStatus = std::min(chair.left.atMs, chair.right.atMs);
        while (chair.now + TickMs - lastStatus <= brakecomp::StaleMs)
            assert(chair.tick(-2.0f, 0.5f, true, false) > 0.9f);
        assert(chair.tick(-2.0f, 0.5f, true, false) == 0.0f);
        assert(!chair.comp.valid() && chair.comp.accel() == 0.0f && !chair.comp.moving());
        // Reporting again: it starts from zero, with no spike from the gap
        // (the speed fell 0.2+ m/s while nothing was heard).
        float low = 0;
        for (int i = 0; i < 120; ++i)
        {
            chair.tick(-2.0f, 0.5f);
            low = std::fmin(low, chair.comp.accel());
        }
        assert(low > -2.05f && near(chair.comp.accel(), -2.0f, 0.03f));

        // Only one wheel silent is stale too.
        Chair oneSided(3.0f);
        oneSided.run(120, -2.0f, 0.5f);
        for (int i = 0; i < 30; ++i)
        {
            oneSided.now += TickMs;
            oneSided.left.atMs = oneSided.now;
            ++oneSided.left.frames;
            oneSided.comp.update(oneSided.left, oneSided.right, Circumference, oneSided.now, true, 0.5f);
        }
        assert(!oneSided.comp.valid() && oneSided.comp.shift() == 0.0f);

        // A VESC that never reported (frames 0) is not fresh, whatever its time says.
        Compensator never;
        assert(never.update({50.0f, 0, 1000}, {50.0f, 5, 1000}, Circumference, 1000, true, 1.0f) == 0.0f);
        assert(!never.valid());

        // Outside LEAN: zero, and nothing carried into the next LEAN entry.
        Chair remote(3.0f);
        assert(remote.run(120, -2.0f, 0.5f) > 0.9f);
        assert(remote.tick(-2.0f, 0.5f, /*lean=*/false) == 0.0f);
        assert(!remote.comp.valid() && remote.comp.accel() == 0.0f);
        assert(remote.tick(-2.0f, 0.5f) == 0.0f); // first tick back: no estimate yet
    }

    void oddStatusTiming()
    {
        // Two frames read in the same millisecond, then a normal one: finite, and
        // still about -2.
        Chair chair(3.0f);
        chair.run(120, -2.0f, 0.5f);
        chair.left.frames += 1;
        chair.left.rpm -= 1.0f;
        chair.comp.update(chair.left, chair.right, Circumference, chair.now, true, 0.5f);
        chair.run(40, -2.0f, 0.5f);
        assert(std::isfinite(chair.comp.accel()) && near(chair.comp.accel(), -2.0f, 0.2f));

        // One garbled speed (a wheel "stopping" within one status frame, about
        // -150 m/s²) counts as MaxSampleAccel at most.
        Chair garbled(3.0f);
        garbled.run(120, 0.0f, 0.5f);
        const float gap = (garbled.now + 20 - garbled.left.atMs) / 1000.0f; // since the left wheel's last status
        garbled.left = {0.0f, garbled.left.frames + 1, garbled.now + 20};
        garbled.now += 20;
        garbled.right.atMs = garbled.now;
        garbled.comp.update(garbled.left, garbled.right, Circumference, garbled.now, true, 0.5f);
        const float alpha = gap / (brakecomp::FilterTauS + gap);
        assert(near(garbled.comp.accel(), 0.5f * alpha * -brakecomp::MaxSampleAccel, 0.02f));
    }

    // Reverse braking (2026-12-09): rolling backward and slowing, the shift is the
    // forward one mirrored, negative (the CoP moves forward).
    void reverseShiftMath()
    {
        using brakecomp::reverseShiftFor;
        // Slowing backward = accel > 0 at speed < 0.
        assert(near(reverseShiftFor(0.5f, 2.0f, -2.0f), -1.0f, 1e-6f));
        for (const float speed : {-3.0f, -0.45f, -0.3f, -0.21f, -0.2f, 0.0f, 0.3f, 2.0f})
            for (const float accel : {-50.0f, -2.0f, 0.0f, 0.7f, 2.0f, 50.0f})
                assert(reverseShiftFor(0.5f, accel, speed) == -shiftFor(0.5f, -accel, -speed));
        assert(reverseShiftFor(0.5f, -2.0f, -2.0f) == 0.0f); // speeding up backward
        assert(reverseShiftFor(0.5f, 2.0f, 2.0f) == 0.0f);   // speeding up forward
        assert(reverseShiftFor(0.5f, -2.0f, 2.0f) == 0.0f);  // braking forward is the other one's
        assert(reverseShiftFor(0.5f, 2.0f, -brakecomp::FadeStartMS) == 0.0f);
        assert(reverseShiftFor(3.0f, 2.0f, -2.0f) == -brakecomp::MaxShiftIn);
        assert(near(reverseShiftFor(0.5f, 50.0f, -2.0f), -0.5f * brakecomp::MaxBelievedDecel, 1e-6f));
        assert(reverseShiftFor(0.0f, 2.0f, -2.0f) == 0.0f && reverseShiftFor(std::nanf(""), 2.0f, -2.0f) == 0.0f);
    }

    void shiftWhileBrakingInReverse()
    {
        // Rolling back at 3 m/s and slowing at 2 m/s², reverse gain 0.5: -1 inch.
        Chair chair(-3.0f);
        chair.reverseGain = 0.5f;
        assert(near(chair.run(120, 2.0f, 0.5f), -1.0f, 0.02f));
        const float returned = chair.tick(2.0f, 0.5f);
        assert(chair.comp.shift() == returned);
        // Reverse gain 0 (the default argument): exactly zero, as before.
        Chair off(-3.0f);
        for (int i = 0; i < 120; ++i)
            assert(off.tick(2.0f, 0.5f) == 0.0f);
        // Speeding up backward: nothing.
        Chair launching(-0.5f);
        launching.reverseGain = 1.0f;
        for (int i = 0; i < 120; ++i)
            assert(launching.tick(-1.0f, 1.0f) == 0.0f);
        // The reverse gain does not touch the forward stop.
        Chair forward(3.0f), forwardBoth(3.0f);
        forwardBoth.reverseGain = 3.0f;
        for (int i = 0; i < 120; ++i)
            assert(forward.tick(-2.0f, 0.5f) == forwardBoth.tick(-2.0f, 0.5f));
        // A whole reverse stop from 1 m/s: never positive (never asks for more
        // reverse), no step, exactly 0 from 0.2 m/s and after it.
        Chair stop(-1.0f);
        stop.reverseGain = 1.0f;
        float previous = 0, peak = 0, biggestStep = 0;
        for (int i = 0; i < 300; ++i)
        {
            const float shift = stop.tick(stop.speed < 0.0f ? 1.0f : 0.0f, 1.0f);
            assert(shift <= 0.0f);
            if (stop.comp.speed() >= -brakecomp::FadeStartMS)
                assert(shift == 0.0f);
            if (i > 0)
                biggestStep = std::fmax(biggestStep, std::fabs(shift - previous));
            peak = std::fmin(peak, shift);
            previous = shift;
        }
        assert(previous == 0.0f && near(peak, -1.0f, 0.03f) && biggestStep < 0.2f);
    }

    void theSetting()
    {
        const auto &field = settings::brakeLeanComp;
        assert(field.id == 97 && std::string(field.info.name) == "Braking lean compensation");
        assert(std::string(field.info.group.name) == "Corner layout reach" && field.info.persistent);
        assert(field.get() == common::BRAKE_LEAN_COMP_DEFAULT); // 0.1 since 2026-12-03 (drive_constants.h)
        const auto set = [](float v) {
            return settings::brakeLeanComp.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v));
        };
        assert(set(3.0f) && settings::brakeLeanComp.get() == 3.0f && brakecomp::MaxGain == 3.0f);
        assert(!set(3.01f) && !set(-0.01f) && settings::brakeLeanComp.get() == 3.0f);
        assert(set(0.0f));
        // left at 0 (off) for the tests that follow
    }

    // Corner readings in today's channel order (F = front-left, B = back-left,
    // L = back-right, R = front-right): the E9 (2026-11-22) hold averages that
    // corner_layout_test.cpp uses, moved onto the 2026-12-01 channel map.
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

    // Moves the readings from `from` to `to` over 40 control ticks, the way a
    // body does (never further than lean::MaxCopStep in one tick).
    MotorTargets drive(LeanDriveMode &mode, const lean::Counts &from, const lean::Counts &to)
    {
        MotorTargets out{};
        for (int step = 1; step <= 40; ++step)
        {
            sensors(blend(from, to, step / 40.0f));
            out = mode.getTargets();
            assert(!mode.centreOfPressureJumped());
        }
        return out;
    }

    LeanDriveMode calibratedMode()
    {
        LeanDriveMode mode;
        mode.updateResponseCurve();
        mode.resetDynamicGains();
        sensors(ActiveNeutral);
        mode.calibrate();
        return mode;
    }

    void throughLeanDriveMode()
    {
        assert(settings::sensorLayout.get() == lean::SensorLayout::Corner);
        auto mode = calibratedMode();
        assert(mode.getNeutral().valid);

        // The rider leans back to brake: most of the way to the backrest.
        const lean::Counts leanBack = blend(ActiveNeutral, BackTouch, 0.8f);
        const MotorTargets wanted = drive(mode, ActiveNeutral, leanBack);
        const float wantedSpeed = mode.getTelemetry().speed;
        const float backY = mode.getCentreOfPressure().at.y;
        assert(wantedSpeed < -0.2f);

        // The chair slows and throws their upper body forward: the CoP ends up
        // about an inch ahead of where they are holding it, and the command
        // lets go of the brake entirely (the 2026-12-01 log).
        const lean::Counts thrown = blend(leanBack, Forward, 0.3f);
        drive(mode, leanBack, thrown);
        const float thrownSpeed = mode.getTelemetry().speed;
        const lean::CentreOfPressure thrownCop = mode.getCentreOfPressure();
        const float lurch = thrownCop.at.y - backY;
        assert(lurch > 0.8f && lurch < 2.0f); // forward = y up, so the shift is subtracted
        assert(thrownSpeed > wantedSpeed + 0.2f);

        // Taking exactly that lurch off restores the lean-back speed command.
        // (The two postures differ a little in x, so compare speed, not wheels.)
        mode.setBrakeLeanShift(lurch);
        MotorTargets comped = mode.getTargets();
        assert(near(mode.getTelemetry().speed, wantedSpeed, 0.001f));
        assert(comped.left < 0 && comped.right < 0 && wanted.left < 0);
        // Only the command moved: the CoP the jump check and telemetry use did not.
        assert(mode.getCentreOfPressure().at.y == thrownCop.at.y && mode.getCentreOfPressure().at.x == thrownCop.at.x);
        assert(!mode.centreOfPressureJumped());
        messages.clear();
        mode.publishCentreOfPressure(5000);
        const std::string copLine = messages;
        mode.setBrakeLeanShift(0.0f);
        messages.clear();
        mode.publishCentreOfPressure(5000);
        assert(messages == copLine && copLine.rfind("DBG COP 5000 ", 0) == 0);
        // A shift appearing in one tick (it can't, the estimate is filtered) is
        // still not a CoP jump: the check never sees it.
        mode.setBrakeLeanShift(brakecomp::MaxShiftIn);
        mode.getTargets();
        assert(!mode.centreOfPressureJumped());
        // Zero shift is the uncompensated command again, bit for bit.
        mode.setBrakeLeanShift(0.0f);
        comped = mode.getTargets();
        assert(mode.getTelemetry().speed == thrownSpeed);

        // End to end: the wheels slow at 2 m/s², the setting holds the gain that
        // matches this lurch, and the compensator's shift brings the command back
        // toward the lean-back one.
        const float gain = lurch / 2.0f;
        assert(settings::brakeLeanComp.update(reinterpret_cast<const uint8_t *>(&gain), sizeof(gain)));
        Chair chair(3.0f);
        for (int i = 0; i < 120; ++i)
        {
            mode.setBrakeLeanShift(chair.tick(-2.0f, settings::brakeLeanComp.get()));
            comped = mode.getTargets();
        }
        assert(near(mode.getBrakeLeanShift(), lurch, 0.03f));
        assert(near(mode.getTelemetry().speed, wantedSpeed, 0.03f));
        assert(mode.getTelemetry().speed < thrownSpeed - 0.2f);

        // DBG BLC: ms, acceleration, shift, y as measured, y as the command saw
        // it, then lateral acceleration, x as measured and the brake level.
        messages.clear();
        mode.setBrakeLevel(chair.comp.level());
        mode.publishBrakeLeanComp(6000, chair.comp.accel(), -0.37f);
        char expected[100];
        snprintf(expected, sizeof(expected), "DBG BLC 6000 %.2f %.2f %.2f %.2f -0.37 %.2f 1.00\n", chair.comp.accel(),
                 mode.getBrakeLeanShift(), thrownCop.at.y, thrownCop.at.y - mode.getBrakeLeanShift(), thrownCop.at.x);
        assert(messages == expected);
        assert(messages.rfind("DBG BLC 6000 -", 0) == 0 && messages.size() < 60); // slowing reads negative; a short line
        mode.setBrakeLevel(0.0f);

        // With the setting back at 0 the same stop changes nothing at all.
        { const float none = 0.0f; assert(settings::brakeLeanComp.update(reinterpret_cast<const uint8_t *>(&none), sizeof(none))); }
        Chair off(3.0f);
        for (int i = 0; i < 120; ++i)
        {
            mode.setBrakeLeanShift(off.tick(-2.0f, settings::brakeLeanComp.get()));
            comped = mode.getTargets();
            assert(mode.getBrakeLeanShift() == 0.0f && mode.getTelemetry().speed == thrownSpeed);
        }
        messages.clear();
        mode.publishBrakeLeanComp(7000, off.comp.accel(), 0.0f);
        snprintf(expected, sizeof(expected), "DBG BLC 7000 %.2f 0.00 %.2f %.2f 0.00 %.2f 0.00\n", off.comp.accel(),
                 thrownCop.at.y, thrownCop.at.y, thrownCop.at.x);
        assert(messages == expected); // logged with the feature off: shift 0, y == yc

        // No load to locate: nan, like DBG COP.
        sensors({{427, 391, 406, 400}});
        mode.sampleSensors();
        messages.clear();
        mode.publishBrakeLeanComp(8000, -1.0f, 0.25f);
        assert(messages == "DBG BLC 8000 -1.00 0.00 nan nan 0.25 nan 0.00\n");
    }

    // Reverse braking through the real LeanDriveMode (2026-12-09): backing up with
    // a back lean, the stop throws the body further back, which reads as "reverse
    // harder"; a negative shift of exactly that throw restores the held command.
    void reverseThroughLeanDriveMode()
    {
        auto mode = calibratedMode();
        const lean::Counts held = blend(ActiveNeutral, BackTouch, 0.4f);
        drive(mode, ActiveNeutral, held);
        const float wantedSpeed = mode.getTelemetry().speed;
        const float heldY = mode.getCentreOfPressure().at.y;
        assert(wantedSpeed < 0.0f);
        const lean::Counts thrown = blend(ActiveNeutral, BackTouch, 0.8f);
        drive(mode, held, thrown);
        const float thrownSpeed = mode.getTelemetry().speed;
        const float throw_ = mode.getCentreOfPressure().at.y - heldY;
        assert(throw_ < -0.3f);                          // back = y down
        assert(thrownSpeed < wantedSpeed - 0.05f);       // reads as more reverse
        mode.setBrakeLeanShift(throw_);                  // negative: y goes back up
        mode.getTargets();
        assert(near(mode.getTelemetry().speed, wantedSpeed, 0.01f));
        assert(mode.getCentreOfPressure().at.y == heldY + throw_ && !mode.centreOfPressureJumped());
        // DBG BLC shows the negative shift, and y as the command saw it is ahead.
        messages.clear();
        mode.publishBrakeLeanComp(9000, 2.0f, 0.0f);
        char expected[100];
        snprintf(expected, sizeof(expected), "DBG BLC 9000 2.00 %.2f %.2f %.2f 0.00 %.2f 0.00\n", throw_,
                 heldY + throw_, heldY, mode.getCentreOfPressure().at.x);
        assert(messages == expected);
        mode.setBrakeLeanShift(0.0f);
        mode.getTargets();
        assert(mode.getTelemetry().speed == thrownSpeed);
    }

    // ---- Braking turn fade -------------------------------------------------

    using brakecomp::brakeLevelFor;
    using brakecomp::turnScaleFor;

    void levelCurve()
    {
        const float start = brakecomp::TurnFadeStartDecel, full = brakecomp::TurnFadeFullDecel;
        assert(start == 0.5f && full == 2.0f);
        // Nothing at or below the start, everything at or above full.
        assert(brakeLevelFor(-start, 2.0f) == 0.0f);
        assert(brakeLevelFor(-0.3f, 2.0f) == 0.0f);
        assert(brakeLevelFor(-full, 2.0f) == 1.0f);
        assert(brakeLevelFor(-3.0f, 2.0f) == 1.0f && brakeLevelFor(-50.0f, 2.0f) == 1.0f);
        // Halfway is half; a quarter of the way is well under a quarter (it eases in).
        assert(near(brakeLevelFor(-0.5f * (start + full), 2.0f), 0.5f, 1e-5f));
        assert(near(brakeLevelFor(-(start + 0.25f * (full - start)), 2.0f), 0.15625f, 1e-5f));
        // Smooth: rising all the way, no kink at either end (the slope there is
        // near zero) and no step anywhere.
        float previous = 0, biggestStep = 0;
        for (float decel = 0.0f; decel <= 3.0f; decel += 0.01f)
        {
            const float level = brakeLevelFor(-decel, 2.0f);
            assert(level >= previous && level >= 0.0f && level <= 1.0f);
            biggestStep = std::fmax(biggestStep, level - previous);
            previous = level;
        }
        assert(biggestStep < 0.011f); // steepest in the middle: 1.5 / 1.5 per m/s² x 0.01
        assert(brakeLevelFor(-(start + 0.01f), 2.0f) < 0.0002f);
        assert(brakeLevelFor(-(full - 0.01f), 2.0f) > 0.9998f);
        // Not braking: speeding up, steady, rolling backwards (either way), standstill.
        assert(brakeLevelFor(2.0f, 2.0f) == 0.0f && brakeLevelFor(0.0f, 2.0f) == 0.0f);
        assert(brakeLevelFor(-2.0f, -2.0f) == 0.0f && brakeLevelFor(2.0f, -2.0f) == 0.0f);
        assert(brakeLevelFor(-2.0f, 0.0f) == 0.0f && brakeLevelFor(-2.0f, brakecomp::FadeStartMS) == 0.0f);
        assert(brakeLevelFor(std::nanf(""), 2.0f) == 0.0f && brakeLevelFor(-2.0f, std::nanf("")) == 0.0f);
        // The same speed fade as the shift: a straight ramp from FadeStartMS to FadeFullMS.
        const float mid = 0.5f * (brakecomp::FadeStartMS + brakecomp::FadeFullMS);
        assert(near(brakeLevelFor(-2.0f, mid), 0.5f, 1e-5f));
        assert(brakeLevelFor(-2.0f, brakecomp::FadeStartMS + 0.001f) < 0.01f);
        assert(near(brakeLevelFor(-2.0f, brakecomp::FadeFullMS), 1.0f, 1e-5f));

        // The turn's multiplier: exactly 1 with the setting or the level at 0.
        assert(turnScaleFor(0.0f, 1.0f) == 1.0f && turnScaleFor(0.9f, 0.0f) == 1.0f);
        assert(turnScaleFor(-0.5f, 1.0f) == 1.0f && turnScaleFor(std::nanf(""), 1.0f) == 1.0f);
        assert(turnScaleFor(0.5f, std::nanf("")) == 1.0f && turnScaleFor(0.5f, -1.0f) == 1.0f);
        assert(near(turnScaleFor(0.6f, 1.0f), 0.4f, 1e-6f) && near(turnScaleFor(0.6f, 0.5f), 0.7f, 1e-6f));
        // Never below 10% of the turn, whatever comes in.
        assert(near(turnScaleFor(0.9f, 1.0f), 0.1f, 1e-6f));
        assert(near(turnScaleFor(5.0f, 7.0f), 1.0f - brakecomp::MaxTurnFade, 1e-6f));
    }

    void levelRisesFastAndFallsSlowly()
    {
        // Cruising, then a hard stop at 2.5 m/s²: the level comes up with the
        // deceleration estimate (90 ms low-pass), smoothly, and reaches 1.
        Chair chair(3.0f);
        chair.run(60, 0.0f, 0.0f);
        assert(chair.comp.level() == 0.0f);
        float previous = 0, biggestRise = 0;
        int ticksToHalf = -1, ticksToFull = -1;
        for (int i = 0; i < 100; ++i) // 0.5 s; the chair is still at 1.75 m/s
        {
            chair.tick(-2.5f, 0.0f);
            const float level = chair.comp.level();
            assert(level >= previous && level <= 1.0f); // never dips on the way up
            // Rising, it is exactly the curve of the current estimate: no extra lag.
            assert(level == brakeLevelFor(chair.comp.accel(), chair.comp.speed()));
            biggestRise = std::fmax(biggestRise, level - previous);
            if (ticksToHalf < 0 && level >= 0.5f)
                ticksToHalf = i + 1;
            if (ticksToFull < 0 && level == 1.0f)
                ticksToFull = i + 1;
            previous = level;
        }
        assert(previous == 1.0f);
        assert(ticksToHalf * TickMs >= 40 && ticksToHalf * TickMs <= 120); // about as fast as the estimate
        assert(ticksToFull * TickMs <= 250);
        assert(biggestRise < 0.2f); // one 20 ms status frame's worth, not a switch

        // The rider lets go of the brake and rolls on at 1.75 m/s: the estimate is
        // back near zero within 0.2 s, but the level falls with TurnFadeReleaseTauS.
        const int tauTicks = static_cast<int>(brakecomp::TurnFadeReleaseTauS * 1000 / TickMs);
        int ticksBelowStart = -1;
        float biggestFall = 0;
        for (int i = 0; i < tauTicks; ++i)
        {
            chair.tick(0.0f, 0.0f);
            const float level = chair.comp.level();
            assert(level <= previous);
            biggestFall = std::fmax(biggestFall, previous - level);
            if (ticksBelowStart < 0 && chair.comp.accel() > -brakecomp::TurnFadeStartDecel)
                ticksBelowStart = i + 1;
            previous = level;
        }
        assert(ticksBelowStart > 0 && ticksBelowStart * TickMs < 250);
        assert(std::fabs(chair.comp.accel()) < 0.1f); // the deceleration itself is long gone
        // One time constant after the release it has fallen about 63% of the way
        // (a little less: it only starts falling as the estimate drops).
        assert(chair.comp.level() > 0.33f && chair.comp.level() < 0.60f);
        assert(biggestFall < 0.02f); // 5 ms of a 0.4 s decay: gradual
        // Three more time constants: nearly gone. Then exactly zero, not a tail.
        chair.run(3 * tauTicks, 0.0f, 0.0f);
        assert(chair.comp.level() > 0.0f && chair.comp.level() < 0.05f);
        chair.run(5 * tauTicks, 0.0f, 0.0f);
        assert(chair.comp.level() == 0.0f);

        // Braking again part-way through the fall takes it straight back up.
        Chair again(3.0f);
        again.run(80, -2.5f, 0.0f);
        again.run(60, 0.0f, 0.0f);
        const float partWay = again.comp.level();
        assert(partWay > 0.3f && partWay < 0.9f);
        again.run(40, -2.5f, 0.0f);
        assert(again.comp.level() == 1.0f);

        // A gentle slow-down (0.4 m/s²) never raises it at all.
        Chair gentle(3.0f);
        for (int i = 0; i < 200; ++i)
        {
            gentle.tick(-0.4f, 0.0f);
            assert(gentle.comp.level() == 0.0f);
        }
        // A medium one (1.25 m/s², halfway) settles at half.
        Chair medium(3.0f);
        medium.run(200, -1.25f, 0.0f);
        assert(near(medium.comp.level(), 0.5f, 0.03f));
    }

    void levelThroughAWholeStop()
    {
        // 2.5 m/s² from 2.5 m/s down to standstill, then sitting still: full
        // level during the stop, and afterwards it comes down gradually (no step
        // when the speed fade and the stop itself take the target away).
        Chair chair(2.5f);
        float previous = 0, peak = 0, biggestFall = 0, levelWhenStopped = -1;
        int ticksAfterStop = 0;
        for (int i = 0; i < 1000; ++i) // a 1 s stop, then 4 s at rest (10 time constants)
        {
            const float accel = chair.speed > 0.0f ? -2.5f : 0.0f;
            chair.tick(accel, 0.0f);
            const float level = chair.comp.level();
            peak = std::fmax(peak, level);
            biggestFall = std::fmax(biggestFall, previous - level);
            if (chair.speed <= 0.0f)
            {
                if (levelWhenStopped < 0)
                    levelWhenStopped = level;
                ++ticksAfterStop;
                // 0.4 s after the wheels stopped the steering is only partly back.
                if (ticksAfterStop * TickMs == 400)
                    assert(level > 0.2f && level < 0.6f);
            }
            previous = level;
        }
        assert(peak == 1.0f);
        assert(levelWhenStopped > 0.6f); // still mostly faded as the wheels stop
        assert(biggestFall < 0.02f);     // nothing snaps back
        assert(previous == 0.0f);        // and it does get back to nothing
    }

    void levelZeroWhenNotBraking()
    {
        // Speeding up hard, forward.
        Chair faster(0.5f);
        for (int i = 0; i < 200; ++i)
        {
            faster.tick(2.5f, 0.0f);
            assert(faster.comp.level() == 0.0f);
        }
        // Rolling backwards and speeding up (the acceleration reads negative).
        Chair reversing(-0.5f);
        for (int i = 0; i < 200; ++i)
        {
            reversing.tick(-2.5f, 0.0f);
            assert(reversing.comp.level() == 0.0f);
        }
        assert(reversing.comp.accel() < -2.0f);
        // Stopping from reverse.
        Chair reverseStop(-3.0f);
        for (int i = 0; i < 200; ++i)
        {
            reverseStop.tick(2.5f, 0.0f);
            assert(reverseStop.comp.level() == 0.0f);
        }
        // Creeping under the speed threshold, and standing still.
        Chair creeping(0.19f);
        for (int i = 0; i < 20; ++i)
        {
            creeping.tick(-0.5f, 0.0f);
            assert(creeping.comp.level() == 0.0f);
        }
        Chair still(0.0f);
        for (int i = 0; i < 100; ++i)
        {
            still.tick(0.0f, 0.0f);
            assert(still.comp.level() == 0.0f);
        }
        // It does not depend on the lean-compensation gain either way.
        Chair withGain(3.0f), without(3.0f);
        for (int i = 0; i < 120; ++i)
        {
            withGain.tick(-2.5f, 1.0f);
            without.tick(-2.5f, 0.0f);
            assert(withGain.comp.level() == without.comp.level());
        }
        assert(without.comp.level() == 1.0f);
    }

    void levelResets()
    {
        // The VESCs go silent mid-stop: the level holds while the last status is
        // under StaleMs old, then is 0 at once, like the shift.
        Chair chair(3.0f);
        chair.run(120, -2.5f, 0.5f);
        assert(chair.comp.level() == 1.0f);
        const uint32_t lastStatus = std::min(chair.left.atMs, chair.right.atMs);
        while (chair.now + TickMs - lastStatus <= brakecomp::StaleMs)
        {
            chair.tick(-2.5f, 0.5f, true, false);
            assert(chair.comp.level() == 1.0f);
        }
        chair.tick(-2.5f, 0.5f, true, false);
        assert(chair.comp.level() == 0.0f && !chair.comp.valid() && chair.comp.lateralAccel() == 0.0f);
        // Reporting again: it builds up from nothing, it does not jump back.
        chair.tick(-2.5f, 0.5f);
        chair.tick(-2.5f, 0.5f);
        assert(chair.comp.level() < 0.2f);

        // Leaving LEAN: 0, and nothing carried into the next LEAN entry.
        Chair remote(3.0f);
        remote.run(120, -2.5f, 0.0f);
        assert(remote.comp.level() == 1.0f);
        remote.tick(-2.5f, 0.0f, /*lean=*/false);
        assert(remote.comp.level() == 0.0f);
        remote.tick(-2.5f, 0.0f);
        assert(remote.comp.level() == 0.0f); // first tick back: no estimate yet
        // reset() by hand too.
        Chair manual(3.0f);
        manual.run(120, -2.5f, 0.0f);
        manual.comp.reset();
        assert(manual.comp.level() == 0.0f);
    }

    void lateralAcceleration()
    {
        using brakecomp::lateralAccelFor;
        // Straight: none. 2 m/s with the right wheel 0.3 m/s faster (turning left):
        // yaw rate 0.3 / 0.6 = 0.5 rad/s, so 1 m/s² toward the left = positive.
        assert(lateralAccelFor(2.0f, 2.0f, 0.6f) == 0.0f);
        assert(near(lateralAccelFor(1.85f, 2.15f, 0.6f), 1.0f, 1e-5f));
        // Turning right: negative.
        assert(near(lateralAccelFor(2.15f, 1.85f, 0.6f), -1.0f, 1e-5f));
        // Reversing with the same wheel difference: the other side.
        assert(near(lateralAccelFor(-2.15f, -1.85f, 0.6f), -1.0f, 1e-5f));
        // Spinning on the spot: the centre goes nowhere.
        assert(lateralAccelFor(-1.0f, 1.0f, 0.6f) == 0.0f);
        // A narrower track turns faster for the same wheel difference.
        assert(near(lateralAccelFor(1.85f, 2.15f, 0.5f), 1.2f, 1e-5f));

        // Through the compensator, from wheel RPM, with the estimated track width.
        assert(brakecomp::TrackWidthEstimateM == 0.94f);
        Compensator comp;
        const float rpmPerMS = 60.0f / Circumference;
        comp.update({1.85f * rpmPerMS, 1, 1000}, {2.15f * rpmPerMS, 1, 1000}, Circumference, 1000, true, 0.0f);
        assert(comp.valid() && near(comp.lateralAccel(), 0.60f / 0.94f, 1e-4f));
        comp.update({2.15f * rpmPerMS, 2, 1020}, {1.85f * rpmPerMS, 2, 1020}, Circumference, 1020, true, 0.0f);
        assert(near(comp.lateralAccel(), -0.60f / 0.94f, 1e-4f));
        comp.update({2.15f * rpmPerMS, 3, 1040}, {1.85f * rpmPerMS, 3, 1040}, Circumference, 1040, false, 0.0f);
        assert(comp.lateralAccel() == 0.0f);
    }

    void theTurnFadeSetting()
    {
        const auto &field = settings::brakeTurnFade;
        assert(field.id == 98 && std::string(field.info.name) == "Braking turn fade");
        assert(std::string(field.info.group.name) == "Corner layout reach" && field.info.persistent);
        assert(field.get() == 0.0f); // off unless someone turns it on
        const auto set = [](float v) {
            return settings::brakeTurnFade.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v));
        };
        assert(set(0.9f) && settings::brakeTurnFade.get() == 0.9f && brakecomp::MaxTurnFade == 0.9f);
        assert(!set(0.91f) && !set(1.0f) && !set(-0.01f) && settings::brakeTurnFade.get() == 0.9f);
        assert(set(0.0f));
        settings::brakeTurnFade.reset();
    }

    void turnFadeThroughLeanDriveMode()
    {
        assert(settings::sensorLayout.get() == lean::SensorLayout::Corner);
        const auto setFade = [](float v) {
            assert(settings::brakeTurnFade.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)));
        };
        auto mode = calibratedMode();
        mode.setTurnKnobScale(1.0f);
        // Leaning back to brake with the weight a little to the right: more load
        // on the right-hand corners (L = back-right, R = front-right), less on
        // the left. A turn command comes with the brake.
        lean::Counts wobble = blend(ActiveNeutral, BackTouch, 0.8f);
        wobble[lean::L] += 120;
        wobble[lean::R] += 120;
        wobble[lean::F] -= 120;
        wobble[lean::B] -= 120;
        const MotorTargets plain = drive(mode, ActiveNeutral, wobble);
        const float speed = mode.getTelemetry().speed, turn = mode.getTelemetry().turn;
        const float plainTurn = 0.5f * (plain.left - plain.right);
        assert(speed < -0.2f && std::fabs(turn) > 0.1f && std::fabs(plainTurn) > 0.02f);
        assert(std::fabs(plain.left) < 1.0f && std::fabs(plain.right) < 1.0f); // neither wheel clamped
        assert(near(0.5f * (plain.left + plain.right), speed, 1e-6f));

        // Setting at 0 (the default): the hardest stop changes nothing, bit for bit.
        assert(settings::brakeTurnFade.get() == 0.0f);
        Chair off(3.0f);
        for (int i = 0; i < 120; ++i)
        {
            off.tick(-2.5f, 0.0f);
            mode.setBrakeLevel(off.comp.level());
            const MotorTargets targets = mode.getTargets();
            assert(targets.left == plain.left && targets.right == plain.right);
        }
        assert(off.comp.level() == 1.0f && mode.getBrakeLevel() == 1.0f);

        // Setting at 0.6: the same hard stop takes the turn down smoothly to 40%
        // of what it was. The speed command is not touched.
        setFade(0.6f);
        mode.setBrakeLevel(0.0f);
        MotorTargets targets = mode.getTargets();
        assert(targets.left == plain.left && targets.right == plain.right); // on, but not braking
        Chair chair(3.0f);
        chair.run(60, 0.0f, 0.0f);
        float previousTurn = plainTurn, biggestStep = 0;
        for (int i = 0; i < 120; ++i)
        {
            chair.tick(-2.5f, 0.0f);
            mode.setBrakeLevel(chair.comp.level());
            targets = mode.getTargets();
            const float nowTurn = 0.5f * (targets.left - targets.right);
            assert(std::fabs(nowTurn) <= std::fabs(previousTurn) + 1e-6f && nowTurn * plainTurn > 0.0f);
            assert(near(0.5f * (targets.left + targets.right), speed, 1e-6f));
            assert(mode.getTelemetry().speed == speed && mode.getTelemetry().turn == turn);
            biggestStep = std::fmax(biggestStep, std::fabs(nowTurn - previousTurn));
            previousTurn = nowTurn;
        }
        assert(near(previousTurn, 0.4f * plainTurn, 1e-5f));
        assert(biggestStep < 0.2f * std::fabs(plainTurn)); // faded in, not switched
        // Half level: 70% of the turn. The limit of the setting: 10% is left.
        mode.setBrakeLevel(0.5f);
        targets = mode.getTargets();
        assert(near(0.5f * (targets.left - targets.right), 0.7f * plainTurn, 1e-5f));
        setFade(0.9f);
        mode.setBrakeLevel(1.0f);
        targets = mode.getTargets();
        assert(near(0.5f * (targets.left - targets.right), 0.1f * plainTurn, 1e-5f));
        // After the stop the turn comes back gradually, and all the way.
        setFade(0.6f);
        for (int i = 0; i < 80; ++i) // 0.4 s after letting go
        {
            chair.tick(0.0f, 0.0f);
            mode.setBrakeLevel(chair.comp.level());
            targets = mode.getTargets();
        }
        const float returning = 0.5f * (targets.left - targets.right);
        assert(std::fabs(returning) > 0.5f * std::fabs(plainTurn) && std::fabs(returning) < 0.9f * std::fabs(plainTurn));
        chair.run(800, 0.0f, 0.0f);
        mode.setBrakeLevel(chair.comp.level());
        targets = mode.getTargets();
        assert(targets.left == plain.left && targets.right == plain.right);

        // The plus layout has no turn fade.
        settings::brakeTurnFade.reset();
        const auto setLayout = [](lean::SensorLayout layout) {
            const auto value = static_cast<uint8_t>(layout);
            assert(settings::sensorLayout.update(&value, 1));
        };
        setLayout(lean::SensorLayout::Plus);
        auto plus = calibratedMode();
        lean::Counts right = ActiveNeutral;
        right[lean::R] += 100;
        const MotorTargets plusPlain = drive(plus, ActiveNeutral, right);
        assert(plusPlain.left != plusPlain.right);
        setFade(0.9f);
        plus.setBrakeLevel(1.0f);
        const MotorTargets plusFaded = plus.getTargets();
        assert(plusFaded.left == plusPlain.left && plusFaded.right == plusPlain.right);
        settings::brakeTurnFade.reset();
        setLayout(lean::SensorLayout::Corner);
    }

    void plusLayoutIgnoresIt()
    {
        const auto setLayout = [](lean::SensorLayout layout) {
            const auto value = static_cast<uint8_t>(layout);
            assert(settings::sensorLayout.update(&value, 1));
        };
        setLayout(lean::SensorLayout::Plus);
        auto mode = calibratedMode();
        lean::Counts forward = ActiveNeutral;
        forward[lean::F] += 100;
        const MotorTargets plain = drive(mode, ActiveNeutral, forward);
        assert(plain.left > 0);
        mode.setBrakeLeanShift(brakecomp::MaxShiftIn);
        const MotorTargets shifted = mode.getTargets();
        assert(shifted.left == plain.left && shifted.right == plain.right);
        messages.clear();
        mode.publishBrakeLeanComp(9000, -2.0f, 0.5f);
        assert(messages.empty()); // no DBG BLC on the plus layout
        setLayout(lean::SensorLayout::Corner);
    }
    // Turn lean compensation (2026-12-05): signs, caps, and "only while leaning in".
    void turnLeanCompensation()
    {
        using namespace brakecomp;
        const auto near = [](float a, float b) { return std::fabs(a - b) < 1e-4f; };
        // Off, standing still, rolling backwards: nothing.
        assert(lateralShiftFor(0.0f, -4.0f, 3.0f) == 0.0f);
        assert(lateralShiftFor(0.1f, -4.0f, 0.1f) == 0.0f);
        assert(lateralShiftFor(0.1f, -4.0f, -2.0f) == 0.0f);
        // Turning right (lateral negative, body thrown left): x is moved right.
        assert(near(lateralShiftFor(0.1f, -3.0f, 3.0f), 0.3f));
        // Turning left: x is moved left.
        assert(near(lateralShiftFor(0.1f, 3.0f, 3.0f), -0.3f));
        // A braked inside wheel can read 10 m/s^2: believed as 3.8, and the shift is capped.
        assert(near(lateralShiftFor(0.1f, -10.0f, 3.0f), 0.5f));
        assert(near(lateralShiftFor(0.3f, -10.0f, 3.0f), MaxLateralShiftIn));
        assert(near(lateralShiftFor(5.0f, 10.0f, 3.0f), -MaxLateralShiftIn)); // gain capped too
        // Same speed fade as the braking shift.
        assert(near(lateralShiftFor(0.1f, -3.0f, 0.35f), 0.15f));
        // Applied only on the side the rider leans, growing over the first half inch.
        assert(near(lateralShiftApplied(0.4f, 1.5f), 0.4f));
        assert(near(lateralShiftApplied(0.4f, 0.25f), 0.4f));
        assert(near(lateralShiftApplied(0.4f, 0.0f), 0.4f)); // thrown out to neutral: still applied
        assert(near(lateralShiftApplied(0.4f, -0.25f), 0.2f)); // fading as the lean goes outside
        assert(lateralShiftApplied(0.4f, -0.5f) == 0.0f);   // clearly leaning out: the turn ends
        assert(lateralShiftApplied(0.4f, -0.8f) == 0.0f);
        assert(near(lateralShiftApplied(-0.4f, -1.0f), -0.4f));
        assert(lateralShiftApplied(0.0f, 1.0f) == 0.0f);
        // Through the compensator: a steady right-hand circle (left 110, right 70 RPM).
        Compensator comp;
        uint32_t frames = 1;
        for (uint32_t t = 1000; t <= 2000; t += 5)
        {
            if (t % 20 == 0)
                ++frames;
            comp.update({110.0f, frames, t - (t % 20)}, {70.0f, frames, t - (t % 20)}, 1.89865f, t, true, 0.0f);
        }
        const float expected = lateralAccelFor(110.0f * 1.89865f / 60.0f, 70.0f * 1.89865f / 60.0f, TrackWidthEstimateM);
        assert(expected < -3.0f && near(comp.lateralAccelFiltered(), expected));
        assert(comp.lateralShift(0.0f) == 0.0f);
        assert(near(comp.lateralShift(0.1f), 0.1f * std::fmin(-expected, MaxBelievedLateral)));
        comp.update({110.0f, frames, 2000}, {70.0f, frames, 2000}, 1.89865f, 2005, false, 0.0f); // left LEAN
        assert(comp.lateralShift(0.1f) == 0.0f);
    }
} // namespace

int main()
{
    turnLeanCompensation();
    shiftMath();
    accelerationFromARamp();
    shiftWhileBraking();
    fadesOutAtTheEndOfAStop();
    staleAndNotLean();
    oddStatusTiming();
    theSetting();
    throughLeanDriveMode();
    reverseShiftMath();
    shiftWhileBrakingInReverse();
    reverseThroughLeanDriveMode();
    plusLayoutIgnoresIt();
    perWheelAcceleration();
    puts("Braking lean compensation: estimate, shift, fade, stale, setting and LeanDriveMode tests passed");
    levelCurve();
    levelRisesFastAndFallsSlowly();
    levelThroughAWholeStop();
    levelZeroWhenNotBraking();
    levelResets();
    lateralAcceleration();
    theTurnFadeSetting();
    turnFadeThroughLeanDriveMode();
    puts("Braking turn fade: level curve, rise and fall, reset, lateral acceleration, setting and LeanDriveMode tests passed");
}
