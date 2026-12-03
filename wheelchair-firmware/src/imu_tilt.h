#pragma once

// Orientation-agnostic tilt from one VESC's IMU (Charles 2026-12-01).
//
// The VESCs are mounted at unknown angles, so tilt isn't the VESC's roll or pitch.
// Instead each side captures its gravity vector as "level" while the chair is still,
// and tilt is the angle between the current gravity vector and that reference, in the
// VESC's own frame. Any mounting rotation cancels out.
//
// "Current gravity" is the VESC's own AHRS (Madgwick, 200 Hz, gyro-led), rebuilt from
// the roll and pitch it reports, not the raw accelerometer: braking at 0.38 g tilts a
// bare accelerometer by ~21 deg and a bump spikes it, while the AHRS barely moves. The
// accelerometer is still used to check the AHRS (it must agree when the IMU is still).
//
// Pure logic, no Arduino. Tests: tests/native/imu_flip_test.cpp. Constants and their
// reasons: drive_constants.h (FLIP_*, IMU_*).

#include <cmath>
#include <cstdint>

#include "drive_constants.h"

namespace imutilt
{
// Config-protocol extension command (Protocol.h ExtensionBase range; 0x40-0x4F is
// vesc_patch.h): ask both sides for a new level reference at the next still second.
// Empty body, DISARM only. Laptop: `python -X utf8 tools\chair_config.py imu-level`.
constexpr uint8_t CmdImuLevel = 0x50;

// The "VESC IMU log" setting (DriveSettings.cpp, id 114): how often each VESC's raw
// IMU reading goes out as a DBG IMU line. Off also stops the polling over CAN, and
// with it the (log-only) flip detector. drive_constants.h has the byte budget.
enum class Log : uint8_t
{
    Off = 0,
    Hz5 = 1,
    Hz10 = 2,
};

// One raw reading as it is printed in DBG IMU, whole numbers to keep the line short:
// acceleration in thousandths of a g, turn rate in tenths of a degree per second, roll
// and pitch in tenths of a degree. The VESC's own axes, exactly as it reports them:
// nothing here knows how either VESC is mounted on the chair.
struct RawLine
{
    long acc[3], gyro[3], roll, pitch;
};
inline RawLine rawLine(const float acc[3], const float gyro[3], float rollRad, float pitchRad)
{
    RawLine r;
    for (int i = 0; i < 3; ++i)
    {
        r.acc[i] = std::lround(acc[i] * 1000.0f);
        r.gyro[i] = std::lround(gyro[i] * 10.0f);
    }
    r.roll = std::lround(rollRad * 572.9578f);
    r.pitch = std::lround(pitchRad * 572.9578f);
    return r;
}

struct Vec3
{
    float x = 0.0f, y = 0.0f, z = 0.0f;
};

inline float dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3 &a, const Vec3 &b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float norm(const Vec3 &a) { return std::sqrt(dot(a, a)); }
inline Vec3 scaled(const Vec3 &a, float k) { return {a.x * k, a.y * k, a.z * k}; }
inline Vec3 normalized(const Vec3 &a)
{
    const float n = norm(a);
    return n > 1e-6f ? scaled(a, 1.0f / n) : Vec3{};
}

// Angle between two vectors in degrees (0..180). atan2 of |a x b| and a.b stays exact
// near 0 and 180, where acos loses precision. 0 if either is zero.
inline float angleDeg(const Vec3 &a, const Vec3 &b)
{
    if (norm(a) < 1e-6f || norm(b) < 1e-6f)
        return 0.0f;
    return std::atan2(norm(cross(a, b)), dot(a, b)) * 57.29578f;
}

// Gravity ("up" as an accelerometer at rest reads it: +1 g on z when flat) in the VESC's
// frame, from its AHRS roll and pitch (radians). VESC 6.06 imu/ahrs.c: Madgwick's
// estimated gravity is g = (2(q1q3 - q0q2), 2(q0q1 + q2q3), q0^2 - q1^2 - q2^2 + q3^2)
// (its corrective step, ahrs.c:235-238), and ahrs_get_roll_pitch_yaw (ahrs.c:299-306)
// reports roll = -atan2(gy, gz), pitch = asin(-gx). Inverted here; exact for any
// orientation (at pitch +-90 deg roll is undefined but g isn't).
inline Vec3 gravityFromRollPitch(float roll, float pitch)
{
    const float cp = std::cos(pitch);
    return {-std::sin(pitch), -std::sin(roll) * cp, std::cos(roll) * cp};
}

// How fast the chair is tilting, deg/s: the gyro component across gravity. Rotation
// about the vertical (turning, spinning in place) tilts nothing and is removed.
inline float tiltRateDps(const Vec3 &gyroDps, const Vec3 &up)
{
    const Vec3 u = normalized(up);
    const Vec3 across = {gyroDps.x - u.x * dot(gyroDps, u), gyroDps.y - u.y * dot(gyroDps, u),
                         gyroDps.z - u.z * dot(gyroDps, u)};
    return norm(across);
}

// One decoded COMM_GET_IMU_DATA reply.
struct Sample
{
    float roll = 0.0f, pitch = 0.0f; // rad (AHRS)
    Vec3 acc;                        // g
    Vec3 gyro;                       // deg/s
};

// Per VESC: latest sample, level reference, and the still-window capture.
class Side
{
public:
    enum class Capture : uint8_t
    {
        None,
        Boot,    // first reference since power-on
        Request, // asked for (CmdImuLevel, chair_config.py imu-level)
    };

    // Ask for a fresh reference at the next still second (keeps the old one until then).
    void requestCapture()
    {
        requested_ = true;
        stillSince_ = 0;
        haveStill_ = false;
    }
    bool captureRequested() const { return requested_; }

    // Every IMU reply. chairStill: both wheels and commands under CAL_STILL_RPM (fresh
    // STATUS_1). Returns what was captured with this sample (None almost always).
    Capture onSample(const Sample &s, uint32_t nowMs, bool chairStill)
    {
        up_ = gravityFromRollPitch(s.roll, s.pitch);
        acc_ = s.acc;
        gyro_ = s.gyro;
        lastMs_ = nowMs;
        have_ = true;
        ++samples_;
        const float accN = norm(acc_);
        const float gyroN = norm(gyro_);
        // Every reading exactly zero: the IMU is switched off in the VESC's app config
        // (imu type OFF; the VESC still answers, with the zeros its buffers start with).
        // A working accelerometer always reads gravity, never 0/0/0. Nothing to measure.
        off_ = accN == 0.0f && gyroN == 0.0f && s.roll == 0.0f && s.pitch == 0.0f;
        if (off_)
        {
            suspect_ = false;
            haveStill_ = false;
            tiltDeg_ = -1.0f;
            rateDps_ = 0.0f;
            ahrsErrDeg_ = 0.0f;
            return Capture::None;
        }
        ahrsErrDeg_ = angleDeg(up_, acc_);
        // An IMU at rest whose AHRS points somewhere its accelerometer doesn't: the
        // AHRS hasn't settled (VESC reboot). Left out of flip detection until it has.
        suspect_ = gyroN < common::IMU_SUSPECT_DPS && std::fabs(accN - 1.0f) < common::IMU_SUSPECT_G &&
                   ahrsErrDeg_ > common::IMU_SUSPECT_DEG;
        tiltDeg_ = reference_ ? angleDeg(up_, ref_) : -1.0f;
        rateDps_ = tiltRateDps(gyro_, up_);

        const bool still = chairStill && gyroN < common::IMU_STILL_DPS &&
                           std::fabs(accN - 1.0f) < common::IMU_STILL_G && ahrsErrDeg_ < common::IMU_CONVERGED_DEG;
        if (!(requested_ || !reference_) || !still)
        {
            haveStill_ = false;
            return Capture::None;
        }
        if (!haveStill_)
        {
            haveStill_ = true;
            stillSince_ = nowMs;
            sum_ = Vec3{};
        }
        sum_ = {sum_.x + up_.x, sum_.y + up_.y, sum_.z + up_.z};
        if (nowMs - stillSince_ < common::IMU_LEVEL_MS)
            return Capture::None;
        const Capture kind = reference_ ? Capture::Request : Capture::Boot;
        tiltBeforeCapture_ = tiltDeg_;
        ref_ = normalized(sum_);
        reference_ = true;
        requested_ = false;
        haveStill_ = false;
        tiltDeg_ = angleDeg(up_, ref_);
        return kind;
    }

    // Fresh: an IMU reply within IMU_STALE_MS.
    bool fresh(uint32_t nowMs) const { return have_ && nowMs - lastMs_ <= common::IMU_STALE_MS; }
    // Usable for flip detection: fresh, switched on, has a level reference, AHRS not suspect.
    bool usable(uint32_t nowMs) const { return fresh(nowMs) && !off_ && reference_ && !suspect_; }
    // One letter (DBG IMUREF st=, DBG EVT imu-state): o usable, n no reference yet,
    // s stale (or never heard), x suspect AHRS, z switched off (reads all zeros).
    char state(uint32_t nowMs) const
    {
        if (!fresh(nowMs))
            return 's';
        if (off_)
            return 'z';
        if (suspect_)
            return 'x';
        return reference_ ? 'o' : 'n';
    }
    bool off() const { return have_ && off_; } // the last reply was all zeros

    bool have() const { return have_; }
    bool hasReference() const { return reference_; }
    const Vec3 &reference() const { return ref_; }
    const Vec3 &up() const { return up_; }
    const Vec3 &acc() const { return acc_; }
    const Vec3 &gyro() const { return gyro_; }
    float tiltDeg() const { return tiltDeg_; }   // -1 before the first reference
    float rateDps() const { return rateDps_; }   // tilt rate (gyro across gravity)
    float ahrsErrDeg() const { return ahrsErrDeg_; } // AHRS gravity vs accelerometer direction
    bool suspect() const { return suspect_; }
    float tiltBeforeCapture() const { return tiltBeforeCapture_; }
    uint32_t lastMs() const { return lastMs_; }
    uint32_t samples() const { return samples_; }

private:
    Vec3 up_, acc_, gyro_, ref_, sum_;
    bool have_ = false, reference_ = false, suspect_ = false, off_ = false;
    bool requested_ = false, haveStill_ = false;
    uint32_t lastMs_ = 0, stillSince_ = 0, samples_ = 0;
    float tiltDeg_ = -1.0f, rateDps_ = 0.0f, ahrsErrDeg_ = 0.0f, tiltBeforeCapture_ = -1.0f;
};
} // namespace imutilt
