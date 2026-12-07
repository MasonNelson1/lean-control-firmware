#pragma once

// Turn rate from a VESC's IMU, for the wheel-slip log (Charles on the court,
// 2026-12-05). LOG ONLY: nothing here reaches a motor command.
//
// In fast turns the rider feels the outside wheel slip, then the inside wheel go
// jerky. The telemetry could not show it: every speed in it comes from the
// motors, and a slipping wheel reports its own speed, not the chair's. A gyro
// measures how fast the chair really turns. Logged next to the turn rate the two
// wheel speeds imply (DBG SLIP, main.cpp), the difference is the slip, and each
// wheel's own acceleration and current say which wheel.
//
// Nobody knows how the VESCs are mounted, so no gyro axis can be called "yaw".
// Instead: while the chair stands still its accelerometer reads gravity, which
// gives the vertical in that IMU's own axes, whatever they are. The turn rate
// about the vertical is then the gyro vector projected onto that direction. The
// gyro's reading at standstill (its offset) is measured in the same moments and
// taken off.
//
// SIGN: POSITIVE = the chair turns toward the rider's LEFT (counter-clockwise
// seen from above), the same way round as yawFromWheels() below and
// brakecomp::lateralAccelFor(). That holds when the accelerometer reads +1 g
// along the axis that points up (the usual convention: it feels the ground
// pushing up, not gravity pulling down) and the gyro follows the right-hand rule
// in the same axes. How the board is turned, or a swapped or mirrored set of
// axes, changes nothing as long as accel and gyro share it. A VESC whose firmware
// negates only one of the two would read the other way round, and its mounting
// is unknown, so THE SIGN OF EACH VESC MUST BE CONFIRMED ON THE CHAIR (spin left
// on the spot: both should read positive, like yawWheels). Until then the two
// VESCs are logged separately, never averaged.
//
// The vertical is kept from the last standstill, so on a slope, or while the
// chair leans in a turn, a little pitch or roll rate leaks in (the sine of the
// tilt: 9% at 5 degrees). The court is level.
//
// Pure logic, no Arduino. Tests: tests/native/gyro_yaw_test.cpp.

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace gyroyaw
{
constexpr float DegToRad = 0.017453292519943295f;

// "Standing still" for the wheels: both under this, wheel RPM. The same 2 RPM as
// the calibration hold uses (drive_constants.h CAL_STILL_RPM).
constexpr float StillWheelRpm = 2.0f;
// ...and for this long before a sample counts, so the last of a stop, and the
// chair rocking back on its casters, is not taken for stillness.
constexpr uint32_t SettleMs = 500;
// At standstill the accelerometer must read gravity and nothing else: 1 g within
// this much. An IMU that is switched off reads 0 and never passes.
constexpr float GravityToleranceG = 0.2f;
// ...and the gyro close to nothing, deg/s. Two wheels creeping opposite ways
// just under StillWheelRpm turn the chair at about 12 deg/s, which would
// otherwise be learned as "offset". A MEMS gyro's real offset is a few deg/s. A
// gyro that reads more than this at rest never becomes ready (yaw stays nan):
// look at that VESC's IMU calibration then.
constexpr float StillGyroDps = 10.0f;
// Low-pass on the vertical and on the gyro offset while still, seconds. The
// rider shifting in the seat rocks the chair for a fraction of a second; this
// averages across it.
constexpr float StillTauS = 1.0f;
// This much accepted standstill before a turn rate is reported at all. After
// that the estimates keep refining at every stop.
constexpr uint32_t ReadyMs = 1000;
// Two accepted samples further apart than this are not one stretch of
// standstill; the time between them is not counted toward ReadyMs.
constexpr uint32_t StretchGapMs = 500;
// A sample older than this is not reported (nan): five missed polls at 50 Hz,
// the same age as the wheel speeds are trusted to (brakecomp::StaleMs).
constexpr uint32_t StaleMs = 100;

// The turn rate the two wheel speeds imply, rad/s: (right - left) / track width,
// wheel speeds in m/s, forward positive. Positive = turning left (right wheel
// faster). True only while neither wheel slips, which is the point.
inline float yawFromWheels(float leftMS, float rightMS, float trackM)
{
    return (rightMS - leftMS) / trackM;
}

// Both wheels reported recently and neither is turning.
inline bool wheelsStill(float leftRpm, float rightRpm, bool bothFresh)
{
    return bothFresh && std::fabs(leftRpm) < StillWheelRpm && std::fabs(rightRpm) < StillWheelRpm;
}

// The DBG SLIP line, 20 Hz in LEAN while rolling (main.cpp publishSlipLine):
//   DBG SLIP <ms> yawWheels yawGyroL yawGyroR ageL ageR accL accR curL curR
// yaw* in rad/s, positive = turning left; yawGyro* is nan when that VESC has no
// usable sample. age* = ms since each VESC's IMU sample (-1 = never, stops at
// 9999). acc* = each wheel's own acceleration, m/s^2 (brakecomp::Compensator::
// wheelAccel). cur* = each motor's current, A (STATUS_1). Bare numbers and few
// decimals: it is one more 20 Hz line on a Bluetooth link that already clips
// 3-6% of lines. Returns the length, like snprintf.
inline int formatSlipLine(char *out, size_t size, uint32_t nowMs, float yawWheels, float yawLeft, float yawRight,
                          long ageLeft, long ageRight, float accelLeft, float accelRight, float currentLeft,
                          float currentRight)
{
    const auto capped = [](long age) { return age > 9999L ? 9999L : age; };
    return snprintf(out, size, "DBG SLIP %lu %.2f %.2f %.2f %ld %ld %.2f %.2f %.1f %.1f\n",
                    static_cast<unsigned long>(nowMs), yawWheels, yawLeft, yawRight, capped(ageLeft), capped(ageRight),
                    accelLeft, accelRight, currentLeft, currentRight);
}

// One IMU. Feed it every new sample; ask it for the turn rate.
class Estimator
{
public:
    // acc in g, gyro in deg/s, both in the IMU's own axes (VescImu). atMs = when
    // the sample arrived. wheelsStill = wheelsStill() at that moment.
    void take(const float acc[3], const float gyro[3], uint32_t atMs, bool wheelsStill)
    {
        if (!wheelsStill)
            stillSince_ = false;
        else if (!stillSince_)
        {
            stillSince_ = true;
            stillSinceMs_ = atMs;
        }
        const float g = std::sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        const float rate = std::sqrt(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
        // A nan anywhere fails these comparisons and the sample is not learned from.
        const bool still = stillSince_ && atMs - stillSinceMs_ >= SettleMs && std::fabs(g - 1.0f) <= GravityToleranceG &&
                           rate <= StillGyroDps;
        if (still)
        {
            if (!seeded_)
            {
                for (int i = 0; i < 3; ++i)
                {
                    up_[i] = acc[i];
                    offset_[i] = gyro[i];
                }
                seeded_ = true;
            }
            else
            {
                const uint32_t gapMs = atMs - learnedMs_;
                // Weighted by the real gap, like the wheel acceleration filter
                // (brake_lean_comp.h): the poll rate differs between modes.
                const float dt = gapMs / 1000.0f;
                const float k = dt / (StillTauS + dt);
                for (int i = 0; i < 3; ++i)
                {
                    up_[i] += k * (acc[i] - up_[i]);
                    offset_[i] += k * (gyro[i] - offset_[i]);
                }
                if (gapMs <= StretchGapMs && learnedForMs_ < ReadyMs)
                    learnedForMs_ += gapMs;
            }
            learnedMs_ = atMs;
        }
        have_ = true;
        atMs_ = atMs;
        yaw_ = NAN;
        if (ready())
        {
            const float n = std::sqrt(up_[0] * up_[0] + up_[1] * up_[1] + up_[2] * up_[2]);
            float dot = 0.0f;
            for (int i = 0; i < 3; ++i)
                dot += (gyro[i] - offset_[i]) * up_[i];
            yaw_ = dot / n * DegToRad;
        }
    }

    // The vertical and the gyro offset have been measured at a standstill.
    bool ready() const { return seeded_ && learnedForMs_ >= ReadyMs; }
    // Turn rate about the vertical, rad/s, positive = turning left (see the top
    // of this file). nan before ready(), with no sample, or with one over StaleMs old.
    float yaw(uint32_t nowMs) const { return have_ && nowMs - atMs_ <= StaleMs ? yaw_ : NAN; }
    // ms since the latest sample; -1 = none yet.
    long ageMs(uint32_t nowMs) const { return have_ ? static_cast<long>(nowMs - atMs_) : -1L; }

    // For tests: the unit vertical and the gyro offset (deg/s), in the IMU's axes.
    float up(int i) const
    {
        const float n = std::sqrt(up_[0] * up_[0] + up_[1] * up_[1] + up_[2] * up_[2]);
        return n > 0.0f ? up_[i] / n : 0.0f;
    }
    float offset(int i) const { return offset_[i]; }

private:
    bool stillSince_ = false;  // the wheels have been still since stillSinceMs_
    uint32_t stillSinceMs_ = 0;
    bool seeded_ = false;      // up_ and offset_ hold at least one sample
    float up_[3] = {0.0f, 0.0f, 0.0f};     // low-passed accel at standstill, g (not normalised)
    float offset_[3] = {0.0f, 0.0f, 0.0f}; // low-passed gyro at standstill, deg/s
    uint32_t learnedMs_ = 0;    // the latest sample learned from
    uint32_t learnedForMs_ = 0; // standstill learned from so far, capped at ReadyMs
    bool have_ = false;
    uint32_t atMs_ = 0;
    float yaw_ = NAN;
};
} // namespace gyroyaw
