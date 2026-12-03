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
#include <vector>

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
        float threshold = 0.0f; // m/s², 0 = none (what every test before the threshold used)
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
            return comp.update(left, right, Circumference, now, lean, gain, threshold);
        }

        float run(int count, float accel, float gain)
        {
            float shift = 0;
            for (int i = 0; i < count; ++i)
                shift = tick(accel, gain);
            return shift;
        }
    };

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

    void theSetting()
    {
        const auto &field = settings::brakeLeanComp;
        assert(field.id == 97 && std::string(field.info.name) == "Braking lean compensation");
        assert(std::string(field.info.group.name) == "Corner layout reach" && field.info.persistent);
        assert(field.get() == 0.0f); // off unless someone turns it on
        const auto set = [](float v) {
            return settings::brakeLeanComp.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v));
        };
        assert(set(3.0f) && settings::brakeLeanComp.get() == 3.0f && brakecomp::MaxGain == 3.0f);
        assert(!set(3.01f) && !set(-0.01f) && settings::brakeLeanComp.get() == 3.0f);
        assert(set(0.0f));
        settings::brakeLeanComp.reset();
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
        // it, then lateral acceleration, x as measured and the brake level, then
        // the threshold in force (none here) and the deceleration the shift was
        // computed from (with no threshold: all of it).
        messages.clear();
        mode.setBrakeLevel(chair.comp.level());
        assert(chair.comp.threshold() == 0.0f && near(chair.comp.decelOver(), 2.0f, 0.03f));
        mode.publishBrakeLeanComp(6000, chair.comp.accel(), -0.37f, chair.comp.threshold(), chair.comp.decelOver());
        char expected[100];
        snprintf(expected, sizeof(expected), "DBG BLC 6000 %.2f %.2f %.2f %.2f -0.37 %.2f 1.00 0.0 %.2f\n",
                 chair.comp.accel(), mode.getBrakeLeanShift(), thrownCop.at.y,
                 thrownCop.at.y - mode.getBrakeLeanShift(), thrownCop.at.x, chair.comp.decelOver());
        assert(messages == expected);
        assert(messages.rfind("DBG BLC 6000 -", 0) == 0 && messages.size() < 72); // slowing reads negative; a short line
        mode.setBrakeLevel(0.0f);

        // With the setting back at 0 the same stop changes nothing at all.
        settings::brakeLeanComp.reset();
        Chair off(3.0f);
        for (int i = 0; i < 120; ++i)
        {
            mode.setBrakeLeanShift(off.tick(-2.0f, settings::brakeLeanComp.get()));
            comped = mode.getTargets();
            assert(mode.getBrakeLeanShift() == 0.0f && mode.getTelemetry().speed == thrownSpeed);
        }
        messages.clear();
        mode.publishBrakeLeanComp(7000, off.comp.accel(), 0.0f, off.comp.threshold(), off.comp.decelOver());
        snprintf(expected, sizeof(expected), "DBG BLC 7000 %.2f 0.00 %.2f %.2f 0.00 %.2f 0.00 0.0 %.2f\n",
                 off.comp.accel(), thrownCop.at.y, thrownCop.at.y, thrownCop.at.x, off.comp.decelOver());
        assert(messages == expected); // logged with the feature off: shift 0, y == yc
        assert(near(off.comp.decelOver(), 2.0f, 0.03f)); // the gate does not depend on the gain

        // With a threshold of 1.0 m/s² the log alone says whether the gate was
        // open. A gentle 0.8 m/s²: closed, the last number is 0.00 and so is the
        // shift, whatever the gain. A 2 m/s² stop: open, 1.00 above the threshold.
        const float thresholdGain = 0.5f;
        assert(settings::brakeLeanComp.update(reinterpret_cast<const uint8_t *>(&thresholdGain), sizeof(thresholdGain)));
        Chair gentle(3.0f);
        gentle.threshold = 1.0f;
        for (int i = 0; i < 120; ++i)
            mode.setBrakeLeanShift(gentle.tick(-0.8f, settings::brakeLeanComp.get()));
        mode.getTargets();
        assert(mode.getBrakeLeanShift() == 0.0f && mode.getTelemetry().speed == thrownSpeed);
        messages.clear();
        mode.publishBrakeLeanComp(7100, gentle.comp.accel(), 0.0f, gentle.comp.threshold(), gentle.comp.decelOver());
        snprintf(expected, sizeof(expected), "DBG BLC 7100 %.2f 0.00 %.2f %.2f 0.00 %.2f 0.00 1.0 0.00\n",
                 gentle.comp.accel(), thrownCop.at.y, thrownCop.at.y, thrownCop.at.x);
        assert(messages == expected);
        Chair hard(3.0f);
        hard.threshold = 1.0f;
        for (int i = 0; i < 120; ++i)
            mode.setBrakeLeanShift(hard.tick(-2.0f, settings::brakeLeanComp.get()));
        mode.getTargets();
        assert(near(mode.getBrakeLeanShift(), 0.5f, 0.02f) && mode.getTelemetry().speed < thrownSpeed);
        messages.clear();
        mode.publishBrakeLeanComp(7200, hard.comp.accel(), 0.0f, hard.comp.threshold(), hard.comp.decelOver());
        snprintf(expected, sizeof(expected), "DBG BLC 7200 %.2f %.2f %.2f %.2f 0.00 %.2f 0.00 1.0 %.2f\n",
                 hard.comp.accel(), mode.getBrakeLeanShift(), thrownCop.at.y,
                 thrownCop.at.y - mode.getBrakeLeanShift(), thrownCop.at.x, hard.comp.decelOver());
        assert(messages == expected && near(hard.comp.decelOver(), 1.0f, 0.03f));
        assert(messages.size() < 72);
        settings::brakeLeanComp.reset();
        mode.setBrakeLeanShift(0.0f);
        mode.getTargets();

        // No load to locate: nan, like DBG COP.
        sensors({{427, 391, 406, 400}});
        mode.sampleSensors();
        messages.clear();
        mode.publishBrakeLeanComp(8000, -1.0f, 0.25f, 1.5f, 0.0f);
        assert(messages == "DBG BLC 8000 -1.00 0.00 nan nan 0.25 nan 0.00 1.5 0.00\n");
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
        assert(brakecomp::TrackWidthEstimateM == 0.60f);
        Compensator comp;
        const float rpmPerMS = 60.0f / Circumference;
        comp.update({1.85f * rpmPerMS, 1, 1000}, {2.15f * rpmPerMS, 1, 1000}, Circumference, 1000, true, 0.0f);
        assert(comp.valid() && near(comp.lateralAccel(), 1.0f, 1e-4f));
        comp.update({2.15f * rpmPerMS, 2, 1020}, {1.85f * rpmPerMS, 2, 1020}, Circumference, 1020, true, 0.0f);
        assert(near(comp.lateralAccel(), -1.0f, 1e-4f));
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

    // ---- Hard-braking threshold --------------------------------------------

    using brakecomp::decelOverFor;
    using brakecomp::thresholdFor;

    // The shift exactly as it was before the threshold existed (commit 0c4c63f),
    // copied here so the default can be checked against it bit for bit.
    float shiftBeforeThreshold(float gain, float accel, float speed)
    {
        if (!(gain > 0.0f) || !(accel < 0.0f) || !(speed > brakecomp::FadeStartMS))
            return 0.0f;
        const float fade =
            std::fmin((speed - brakecomp::FadeStartMS) / (brakecomp::FadeFullMS - brakecomp::FadeStartMS), 1.0f);
        return std::fmin(gain * std::fmin(-accel, brakecomp::MaxBelievedDecel) * fade, brakecomp::MaxShiftIn);
    }

    bool sameBits(float a, float b) { return std::memcmp(&a, &b, sizeof(a)) == 0; }

    void noThresholdIsUnchanged()
    {
        // The setting's default is 0, and 0 is exactly "no threshold".
        assert(settings::brakeLeanThreshold.get() == 0);
        const float none = thresholdFor(settings::brakeLeanThreshold.get());
        assert(sameBits(none, 0.0f));

        // Every gain, acceleration and speed, odd ones included: the same bits
        // as the old function, with the threshold left out and with it given as 0.
        const float gains[] = {0.0f, 0.05f, 0.3f, 0.5f, 0.73f, 1.0f, 3.0f, -1.0f, std::nanf("")};
        const float speeds[] = {-2.0f, 0.0f, 0.2f, 0.2001f, 0.31f, 0.4999f, 0.5f, 1.7f, 4.95f, 6.0f, std::nanf("")};
        size_t compared = 0, nonZero = 0;
        for (float gain : gains)
            for (float speed : speeds)
            {
                const auto check = [&](float accel) {
                    const float before = shiftBeforeThreshold(gain, accel, speed);
                    assert(sameBits(shiftFor(gain, accel, speed), before));
                    assert(sameBits(shiftFor(gain, accel, speed, none), before));
                    assert(sameBits(shiftFor(gain, accel, speed, 0.0f), before));
                    ++compared;
                    nonZero += before > 0.0f;
                };
                for (float accel = -12.0f; accel <= 3.0f; accel += 0.0137f)
                    check(accel);
                check(0.0f);
                check(-0.0f);
                check(std::nanf(""));
                check(-1e-30f);
            }
        assert(compared > 100000 && nonZero > 20000);
        // A negative or nan threshold is no threshold either.
        assert(sameBits(shiftFor(0.5f, -2.0f, 2.0f, -1.0f), shiftBeforeThreshold(0.5f, -2.0f, 2.0f)));
        assert(sameBits(shiftFor(0.5f, -2.0f, 2.0f, std::nanf("")), shiftBeforeThreshold(0.5f, -2.0f, 2.0f)));

        // Through the compensator, over a ride with everything in it (cruise,
        // gentle slowing, a hard stop to standstill, away again, a medium stop):
        // called the old way, called with the default setting, and the old
        // function on the same estimate give the same bits on every tick, and
        // the brake level does not move either.
        struct Leg
        {
            int ticks;
            float accel;
        };
        const Leg ride[] = {{100, 0.0f}, {160, -0.6f}, {60, 0.3f}, {400, -3.0f}, {200, 0.0f},
                            {300, 1.5f}, {100, -0.9f}, {200, -1.6f}, {100, 0.0f}};
        for (float gain : {0.0f, 0.3f, 0.5f, 1.0f})
        {
            Chair oldWay(4.0f);
            Compensator defaultSetting;
            size_t shifted = 0;
            for (const Leg &leg : ride)
                for (int i = 0; i < leg.ticks; ++i)
                {
                    const float accel = oldWay.speed > 0.0f || leg.accel > 0.0f ? leg.accel : 0.0f;
                    const float expected = oldWay.tick(accel, gain); // Chair's threshold is 0 unless a test sets it
                    const float got = defaultSetting.update(oldWay.left, oldWay.right, Circumference, oldWay.now, true,
                                                            gain, none);
                    assert(sameBits(got, expected));
                    assert(sameBits(got, shiftBeforeThreshold(gain, oldWay.comp.accel(), oldWay.comp.speed())));
                    assert(sameBits(defaultSetting.level(), oldWay.comp.level()));
                    assert(defaultSetting.threshold() == 0.0f);
                    shifted += got > 0.0f;
                }
            assert(gain == 0.0f ? shifted == 0 : shifted > 600);
        }
    }

    void thresholdCurve()
    {
        const float thr = 1.0f;
        // Nothing at or below the threshold, whatever the gain or the speed.
        for (float gain : {0.3f, 0.5f, 3.0f})
            for (float decel = 0.0f; decel <= thr; decel += 0.001f)
                assert(shiftFor(gain, -decel, 4.0f, thr) == 0.0f);
        assert(shiftFor(3.0f, -thr, 4.0f, thr) == 0.0f && decelOverFor(-thr, 4.0f, thr) == 0.0f);
        // Above it: the gain times what is above. The logged drag bursts peaked
        // at 1.0-1.6 m/s²: at most 0.3" now, where the plain gain 0.5 gave 0.8".
        assert(near(shiftFor(0.5f, -1.6f, 4.0f, thr), 0.3f, 1e-6f) && near(shiftFor(0.5f, -1.6f, 4.0f), 0.8f, 1e-6f));
        assert(near(shiftFor(0.5f, -2.0f, 4.0f, thr), 0.5f, 1e-6f));
        // A full-speed stop at 3 m/s²: gain 0.5 gives 1.0" (the old gain 0.33,
        // about the 0.3 that felt good), gain 0.75 the old 0.5's 1.5".
        assert(near(shiftFor(0.5f, -3.0f, 4.0f, thr), 1.0f, 1e-6f));
        assert(near(shiftFor(0.75f, -3.0f, 4.0f, thr), shiftFor(0.5f, -3.0f, 4.0f), 1e-6f));
        // Continuous and never steeper than the gain: no step at the threshold,
        // none where the believed deceleration stops at MaxBelievedDecel, and no
        // stretch where a little more deceleration buys more than gain x that.
        for (float gain : {0.3f, 0.5f, 1.0f})
        {
            float previous = 0.0f, biggestStep = 0.0f;
            for (int i = 0; i <= 6000; ++i)
            {
                const float shift = shiftFor(gain, -0.001f * i, 4.0f, thr);
                assert(shift >= previous);
                biggestStep = std::fmax(biggestStep, shift - previous);
                previous = shift;
            }
            assert(biggestStep <= gain * 0.001f + 1e-5f);
            assert(shiftFor(gain, -(thr + 0.001f), 4.0f, thr) < gain * 0.0011f);
            // Believed up to 4 m/s² only: a skidding wheel gets gain x (4 - threshold).
            assert(near(previous, gain * (brakecomp::MaxBelievedDecel - thr), 1e-5f));
            assert(sameBits(shiftFor(gain, -50.0f, 4.0f, thr), previous));
        }
        // Still capped at MaxShiftIn, and still zero for gain 0, speeding up,
        // reverse and standstill.
        assert(shiftFor(3.0f, -4.0f, 4.0f, thr) == brakecomp::MaxShiftIn);
        assert(shiftFor(0.0f, -3.0f, 4.0f, thr) == 0.0f && shiftFor(0.5f, 3.0f, 4.0f, thr) == 0.0f);
        assert(shiftFor(0.5f, -3.0f, -4.0f, thr) == 0.0f && shiftFor(0.5f, -3.0f, 0.2f, thr) == 0.0f);
        // The speed fade at the end of a stop is the same straight ramp.
        const float mid = 0.5f * (brakecomp::FadeStartMS + brakecomp::FadeFullMS);
        assert(near(shiftFor(0.5f, -3.0f, mid, thr), 0.5f, 1e-5f));
        // A threshold at or above what is believed switches the shift off.
        assert(shiftFor(3.0f, -50.0f, 4.0f, brakecomp::MaxBelievedDecel) == 0.0f);

        // What the gate reports: the deceleration above the threshold, whatever
        // the gain, and all of the believed deceleration with no threshold.
        assert(near(decelOverFor(-2.5f, 4.0f, thr), 1.5f, 1e-6f) && decelOverFor(-0.99f, 4.0f, thr) == 0.0f);
        assert(decelOverFor(-2.5f, 4.0f, 0.0f) == 2.5f && decelOverFor(-9.0f, 4.0f, 0.0f) == brakecomp::MaxBelievedDecel);
        assert(decelOverFor(2.5f, 4.0f, thr) == 0.0f && decelOverFor(-2.5f, -4.0f, thr) == 0.0f);
        assert(decelOverFor(-2.5f, 0.1f, thr) == 0.0f && decelOverFor(std::nanf(""), 4.0f, thr) == 0.0f);
        // Not faded by speed (the shift is): open or shut, nothing in between.
        assert(near(decelOverFor(-2.5f, mid, thr), 1.5f, 1e-6f));
    }

    void thresholdThroughTheCompensator()
    {
        // Gentle slowing (0.9 m/s², under a 1.0 threshold) for 2 s at the limit
        // of the gain: never any shift, the gate never opens. The estimate and
        // the turn fade's brake level run as always.
        Chair gentle(4.0f);
        gentle.threshold = 1.0f;
        Chair plain(4.0f);
        for (int i = 0; i < 400; ++i)
        {
            assert(gentle.tick(-0.9f, brakecomp::MaxGain) == 0.0f);
            assert(gentle.comp.decelOver() == 0.0f);
            assert(gentle.comp.threshold() == (gentle.comp.valid() ? 1.0f : 0.0f)); // not valid until both wheels report
            plain.tick(-0.9f, brakecomp::MaxGain);
            assert(sameBits(gentle.comp.accel(), plain.comp.accel()) && sameBits(gentle.comp.level(), plain.comp.level()));
        }
        assert(near(gentle.comp.accel(), -0.9f, 0.03f) && gentle.comp.level() > 0.1f);
        assert(near(plain.comp.shift(), 0.9f * brakecomp::MaxGain, 0.1f)); // what it would have done

        // A hard stop: cruising at 5 m/s, then 3 m/s². The gate opens once the
        // 90 ms estimate passes 1.0 (well inside 0.15 s), the shift comes up
        // without a step and settles at gain x (3 - 1).
        Chair chair(5.0f);
        chair.threshold = 1.0f;
        chair.run(60, 0.0f, 0.5f);
        assert(chair.comp.shift() == 0.0f && chair.comp.decelOver() == 0.0f);
        float previous = 0.0f, biggestStep = 0.0f;
        int opensAfterMs = -1;
        for (int i = 0; i < 160; ++i) // 0.8 s; still at 2.6 m/s
        {
            const float shift = chair.tick(-3.0f, 0.5f);
            assert(shift >= previous - 0.01f);
            assert((shift > 0.0f) == (chair.comp.decelOver() > 0.0f)); // the logged gate is the gate
            assert(near(shift, 0.5f * chair.comp.decelOver(), 1e-6f));
            if (opensAfterMs < 0 && shift > 0.0f)
                opensAfterMs = (i + 1) * TickMs;
            biggestStep = std::fmax(biggestStep, std::fabs(shift - previous));
            previous = shift;
        }
        assert(opensAfterMs > 20 && opensAfterMs <= 150);
        assert(near(previous, 1.0f, 0.03f));
        assert(biggestStep < 0.3f); // one status frame of the 90 ms filter on 1.5", like the ungated shift
        // The rider lets go and rolls on: the shift is gone as soon as the
        // estimate is back under the threshold (no slow release), and stays gone.
        int goneAfterMs = -1;
        for (int i = 0; i < 200; ++i)
        {
            const float shift = chair.tick(0.0f, 0.5f);
            if (goneAfterMs < 0 && shift == 0.0f)
                goneAfterMs = (i + 1) * TickMs;
            assert(goneAfterMs < 0 || shift == 0.0f);
        }
        assert(goneAfterMs > 0 && goneAfterMs <= 200);

        // A whole stop to standstill with the threshold on: the shift fades out
        // with the speed as before, no step, and ends at exactly zero.
        Chair whole(3.0f);
        whole.threshold = 1.0f;
        float last = 0.0f, peak = 0.0f, step = 0.0f;
        for (int i = 0; i < 500; ++i)
        {
            const float shift = whole.tick(whole.speed > 0.0f ? -2.5f : 0.0f, 0.5f);
            step = std::fmax(step, std::fabs(shift - last));
            peak = std::fmax(peak, shift);
            if (whole.comp.speed() <= brakecomp::FadeStartMS)
                assert(shift == 0.0f);
            last = shift;
        }
        assert(near(peak, 0.75f, 0.03f) && last == 0.0f && step < 0.2f);

        // Outside LEAN and with stale wheel speeds the gate reads shut.
        Chair remote(4.0f);
        remote.threshold = 1.0f;
        remote.run(120, -3.0f, 0.5f);
        assert(remote.comp.decelOver() > 1.9f);
        remote.tick(-3.0f, 0.5f, /*lean=*/false);
        assert(remote.comp.decelOver() == 0.0f && remote.comp.threshold() == 0.0f && remote.comp.shift() == 0.0f);
    }

    void theThresholdSetting()
    {
        const auto &field = settings::brakeLeanThreshold;
        assert(field.id == 99 && std::string(field.info.name) == "Hard braking threshold");
        assert(std::string(field.info.group.name) == "Corner layout reach" && field.info.persistent);
        assert(std::string(field.info.units) == "0.1 m/s²");
        assert(field.width() == 1); // one byte: a float no longer fits a saved profile
        assert(field.get() == 0);   // no threshold unless someone sets one
        const auto set = [](uint8_t v) { return settings::brakeLeanThreshold.update(&v, 1); };
        assert(brakecomp::MaxThresholdSetting == 25);
        assert(set(25) && settings::brakeLeanThreshold.get() == 25 && !set(26) && !set(255));
        assert(settings::brakeLeanThreshold.get() == 25);
        // Tenths of a m/s², exactly.
        assert(thresholdFor(25) == 2.5f && thresholdFor(10) == 1.0f && thresholdFor(15) == 1.5f && thresholdFor(0) == 0.0f);
        assert(set(10) && thresholdFor(settings::brakeLeanThreshold.get()) == 1.0f);
        settings::brakeLeanThreshold.reset();
        assert(settings::brakeLeanThreshold.get() == 0);
    }

    // ---- The drag case, closed loop ----------------------------------------
    //
    // A deliberately simple model of rider + chair, to show the mechanism and
    // that the threshold breaks it. It is NOT the chair: every number below is a
    // rough reading of the 2026-12-01 court log, and the real loop also has the
    // VESC's speed controller and a body that swings back.
    //  - The rider holds a lean; the speed target is LeanSlope m/s per inch of
    //    (compensated) CoP ahead of the 0.25" dead zone, up to full speed.
    //  - The chair closes the gap to the target with time constant ChairTauS,
    //    through a drive that takes DriveLagS to respond, braking at most
    //    MaxBrake.
    //  - Slowing throws the rider forward: the CoP moves Lurch inches per m/s²,
    //    BodyLagS late (speeding up moves it back the same way).
    //  - The real Compensator sees the wheel speeds through the Chair harness.
    struct DragModel
    {
        // m/s of speed target per inch of lean: the logged command rose 0.69 of
        // full speed per inch around mid-lean, and full speed was 4.95 m/s.
        static constexpr float LeanSlope = 3.4f;
        static constexpr float FullSpeed = 4.95f;
        static constexpr float DeadZoneIn = 0.25f; // lean::DefaultDeadzone, per side of neutral
        // Seconds. Logged pulling away at 22:53:26-28: a gap of 0.8-1.4 m/s to
        // the target gave 1.7 m/s². The quick end of the 0.6-1 s range, which
        // is the end that feeds back hardest.
        static constexpr float ChairTauS = 0.6f;
        // Seconds from a change in the target to the wheels answering (the
        // command smoother plus the VESC's speed loop; -16 A took 0.3 s, E15).
        static constexpr float DriveLagS = 0.15f;
        // m/s². What the -24 A motor limit gave on the court (2.6-3.2).
        static constexpr float MaxBrake = 3.0f;
        static constexpr float MaxDrive = 2.0f; // m/s², pulling away (logged 1.7-1.8)
        // Inches of CoP per m/s²: the low end of E15's 0.2-0.6. The lurch works
        // AGAINST the feedback (it reads as "go"), so the least lurch is the
        // worst case.
        static constexpr float Lurch = 0.2f;
        // Seconds for the body to get there: the logged rebound built over 0.3-0.5 s.
        static constexpr float BodyLagS = 0.25f;

        static float targetFor(float leanIn)
        {
            return std::fmax(0.0f, std::fmin(LeanSlope * (leanIn - DeadZoneIn), FullSpeed));
        }

        struct Result
        {
            float lowestSpeed = 1e9f, hardestBraking = 0.0f, biggestShift = 0.0f;
            int shiftedMs = 0;          // time with any shift at all
            int brakingAfterBackMs = 0; // how long the chair kept slowing once the rider was back at their lean
            float endSpeed = 0.0f;
            std::vector<float> speeds;  // every tick
        };

        // The rider cruises at `leanIn`, eases off by `easeIn` for 0.3 s (one
        // second in), then holds the original lean for the rest of 8 s.
        static Result ride(float gain, float threshold, float leanIn, float easeIn)
        {
            Chair chair(targetFor(leanIn));
            chair.threshold = threshold;
            Result r;
            float accel = 0.0f, lurch = 0.0f, shift = 0.0f;
            const float dt = TickMs / 1000.0f;
            const int easeFrom = 1000 / TickMs, easeTo = 1300 / TickMs;
            bool stillBraking = true;
            for (int i = 0; i < 8000 / static_cast<int>(TickMs); ++i)
            {
                const float held = leanIn - (i >= easeFrom && i < easeTo ? easeIn : 0.0f);
                const float wanted = (targetFor(held + lurch - shift) - chair.speed) / ChairTauS;
                accel += dt / DriveLagS * (std::fmax(-MaxBrake, std::fmin(wanted, MaxDrive)) - accel);
                lurch += dt / BodyLagS * (Lurch * -accel - lurch);
                shift = chair.tick(accel, gain);
                r.lowestSpeed = std::fmin(r.lowestSpeed, chair.speed);
                r.hardestBraking = std::fmax(r.hardestBraking, -accel);
                r.biggestShift = std::fmax(r.biggestShift, shift);
                r.shiftedMs += shift > 0.0f ? TickMs : 0;
                if (i >= easeTo)
                {
                    stillBraking = stillBraking && accel < 0.0f;
                    r.brakingAfterBackMs += stillBraking ? TickMs : 0;
                }
                r.speeds.push_back(chair.speed);
            }
            r.endSpeed = chair.speed;
            return r;
        }
    };

    void dragCaseClosedLoop()
    {
        const float lean = 1.6f; // inches ahead of neutral: cruising at 4.6 m/s
        const float cruise = DragModel::targetFor(lean);
        assert(near(cruise, 4.59f, 0.01f));

        // 1. A small ease-off (0.25" for 0.3 s), the kind that happens all the
        // time. No compensation: the chair loses a quarter of a m/s, never slows
        // harder than 1 m/s², and is pulling away again 0.2 s after the rider is back.
        const auto small = DragModel::ride(0.0f, 0.0f, lean, 0.25f);
        assert(small.hardestBraking > 0.5f && small.hardestBraking < 1.0f);
        assert(cruise - small.lowestSpeed < 0.3f && small.brakingAfterBackMs < 300);
        // Gain 0.5 and no threshold (the court's 22:52 set): the same ease-off
        // now feeds itself. The slowing reads as a back lean, which slows the
        // chair more: it brakes more than twice as hard as it was asked to, goes
        // on slowing for half a second and more after the rider is back at full
        // lean, and loses several times the speed.
        const auto smallUngated = DragModel::ride(0.5f, 0.0f, lean, 0.25f);
        assert(smallUngated.hardestBraking > 2.0f * small.hardestBraking);
        assert(smallUngated.brakingAfterBackMs >= small.brakingAfterBackMs + 300);
        assert(cruise - smallUngated.lowestSpeed > 3.0f * (cruise - small.lowestSpeed));
        assert(smallUngated.shiftedMs > 500 && smallUngated.biggestShift > 0.5f);
        // The same gain with the threshold at 1.0: the gate never opens, there
        // is no shift on any tick, and the ride is the uncompensated one,
        // tick for tick. So is gain 1.0: below the threshold the gain cannot matter.
        for (float gain : {0.5f, 1.0f, brakecomp::MaxGain})
        {
            const auto gated = DragModel::ride(gain, 1.0f, lean, 0.25f);
            assert(gated.shiftedMs == 0 && gated.biggestShift == 0.0f);
            assert(gated.speeds.size() == small.speeds.size());
            for (size_t i = 0; i < gated.speeds.size(); ++i)
                assert(sameBits(gated.speeds[i], small.speeds[i]));
        }

        // 2. A sharper ease-off (0.5"), enough that even uncompensated the
        // chair slows at more than the 1.0 threshold for a moment, so the gate
        // does open.
        const auto sharp = DragModel::ride(0.0f, 0.0f, lean, 0.5f);
        assert(sharp.hardestBraking > 1.2f && sharp.hardestBraking < 2.0f);
        // No threshold: it runs away into a full brake (the model's 3 m/s²
        // limit) and takes half the chair's speed before it lets go.
        const auto sharpUngated = DragModel::ride(0.5f, 0.0f, lean, 0.5f);
        assert(sharpUngated.hardestBraking > 2.8f);
        assert(cruise - sharpUngated.lowestSpeed > 2.0f && sharpUngated.shiftedMs > 1000);
        assert(sharpUngated.brakingAfterBackMs >= 700);
        // Threshold 1.0: the gate opens for a few tenths of a second, the shift
        // stays small, and it dies out by itself: within a fifth of a m/s of
        // the uncompensated dip, pulling away again nearly as soon.
        const auto sharpGated = DragModel::ride(0.5f, 1.0f, lean, 0.5f);
        assert(sharpGated.shiftedMs > 0 && sharpGated.shiftedMs <= 400);
        assert(sharpGated.biggestShift < 0.5f && sharpGated.biggestShift < 0.4f * sharpUngated.biggestShift);
        assert(sharp.lowestSpeed - sharpGated.lowestSpeed < 0.2f);
        assert(sharpGated.hardestBraking < 2.3f);
        assert(sharpGated.brakingAfterBackMs <= sharp.brakingAfterBackMs + 150);
        // Every one of them is back at the rider's speed at the end: this model
        // has no way to stay braked for ever, only to brake when nobody asked.
        for (const auto *r : {&small, &smallUngated, &sharp, &sharpUngated, &sharpGated})
            assert(near(r->endSpeed, cruise, 0.05f));

        // 3. The threshold does not make a high gain safe ABOVE it. Gain 1.0
        // with the threshold on runs away on the sharper ease-off just as gain
        // 0.5 did without one. (brake_lean_comp.h: the slope above the
        // threshold is the gain.)
        const auto tooMuch = DragModel::ride(1.0f, 1.0f, lean, 0.5f);
        assert(tooMuch.hardestBraking > 2.8f && cruise - tooMuch.lowestSpeed > 2.0f);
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
        mode.publishBrakeLeanComp(9000, -2.0f, 0.5f, 1.0f, 1.0f);
        assert(messages.empty()); // no DBG BLC on the plus layout
        setLayout(lean::SensorLayout::Corner);
    }
} // namespace

int main()
{
    shiftMath();
    accelerationFromARamp();
    shiftWhileBraking();
    fadesOutAtTheEndOfAStop();
    staleAndNotLean();
    oddStatusTiming();
    theSetting();
    throughLeanDriveMode();
    plusLayoutIgnoresIt();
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
    noThresholdIsUnchanged();
    thresholdCurve();
    thresholdThroughTheCompensator();
    theThresholdSetting();
    dragCaseClosedLoop();
    puts("Hard-braking threshold: default unchanged, curve, compensator, setting and closed-loop drag tests passed");
}
