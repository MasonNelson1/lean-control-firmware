// Braking lean compensation: the acceleration estimate and CoP shift
// (src/brake_lean_comp.h), its setting, and the shift applied through the real
// LeanDriveMode on the corner layout. Does not command hardware.
#include "brake_lean_comp.h"
#include "driveModes/LeanDriveMode.h"
#include "driveModes/lean_layout.h"
#include "config/DriveSettings.h"
#include "telemetry/Telemetry.h"
#include <Arduino.h>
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
            return comp.update(left, right, Circumference, now, lean, gain);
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

        // DBG BLC: ms, acceleration, shift, y as measured, y as the command saw it.
        messages.clear();
        mode.publishBrakeLeanComp(6000, chair.comp.accel());
        char expected[80];
        snprintf(expected, sizeof(expected), "DBG BLC 6000 %.2f %.2f %.2f %.2f\n", chair.comp.accel(),
                 mode.getBrakeLeanShift(), thrownCop.at.y, thrownCop.at.y - mode.getBrakeLeanShift());
        assert(messages == expected);
        assert(messages.rfind("DBG BLC 6000 -", 0) == 0 && messages.size() < 45); // slowing reads negative; a short line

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
        mode.publishBrakeLeanComp(7000, off.comp.accel());
        snprintf(expected, sizeof(expected), "DBG BLC 7000 %.2f 0.00 %.2f %.2f\n", off.comp.accel(), thrownCop.at.y,
                 thrownCop.at.y);
        assert(messages == expected); // logged with the feature off: shift 0, y == yc

        // No load to locate: nan, like DBG COP.
        sensors({{427, 391, 406, 400}});
        mode.sampleSensors();
        messages.clear();
        mode.publishBrakeLeanComp(8000, -1.0f);
        assert(messages == "DBG BLC 8000 -1.00 0.00 nan nan\n");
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
        mode.publishBrakeLeanComp(9000, -2.0f);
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
}
