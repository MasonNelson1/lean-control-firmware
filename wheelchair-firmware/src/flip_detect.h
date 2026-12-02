#pragma once

// Flip (tip-over) detector (Charles 2026-12-01). Fed every control tick with each
// VESC IMU's tilt (imu_tilt.h); says when to stop the motors, and holds a latch that
// only a LEAN press near level clears. main.cpp does the stopping (zero current to
// both VESCs, DISARM, safety-brake latch "flip"). Thresholds and reasons:
// drive_constants.h FLIP_*.
//
// Agreement: with both IMUs usable, both must see the flip (src=both); one IMU
// reading a flip while the other reads upright is a disagreement, logged, never a
// stop. With one usable (the other stale, without a reference, or its AHRS suspect)
// that one decides alone (src=L or R). With none, nothing is detected.
//
// Triggers (per side; combined as above):
//   tilt >= FLIP_TILT_DEG, held FLIP_DWELL_MS;
//   tilt rate >= FLIP_RATE_DPS with tilt >= FLIP_RATE_TILT_DEG: at once.
//
// Pure logic, no Arduino. Tests: tests/native/imu_flip_test.cpp.

#include <cstdint>

#include "drive_constants.h"

namespace flip
{
struct SideView
{
    bool usable = false;
    float tiltDeg = 0.0f;
    float rateDps = 0.0f;
};

struct Inputs
{
    uint32_t nowMs = 0;
    SideView side[2]; // 0 = left, 1 = right
};

enum class Source : uint8_t
{
    None,
    Left,
    Right,
    Both,
};
inline const char *sourceName(Source s)
{
    switch (s)
    {
    case Source::Left: return "L";
    case Source::Right: return "R";
    case Source::Both: return "both";
    default: return "none";
    }
}

struct Output
{
    bool trip = false;        // a new flip this tick: stop now
    bool rateTrigger = false; // ... by the rate rule (else tilt + dwell)
    Source src = Source::None;
    float tiltDeg = 0.0f;     // the smaller tilt of the deciding sides (the agreed amount)
    float rateDps = 0.0f;     // the smaller rate of the deciding sides
    bool disagree = false;    // both usable, exactly one flip-like
};

class Detector
{
public:
    Output update(const Inputs &in)
    {
        Output out;
        const bool u0 = in.side[0].usable, u1 = in.side[1].usable;
        if (!u0 && !u1)
        {
            tilting_ = false;
            return out;
        }
        out.src = u0 && u1 ? Source::Both : u0 ? Source::Left : Source::Right;
        bool tilt = true, rate = true;
        out.tiltDeg = 1e9f;
        out.rateDps = 1e9f;
        bool any = false;
        for (int i = 0; i < 2; ++i)
        {
            const SideView &s = in.side[i];
            if (!s.usable)
                continue;
            const bool t = s.tiltDeg >= common::FLIP_TILT_DEG;
            const bool r = s.rateDps >= common::FLIP_RATE_DPS && s.tiltDeg >= common::FLIP_RATE_TILT_DEG;
            tilt = tilt && t;
            rate = rate && r;
            any = any || t || r;
            out.tiltDeg = s.tiltDeg < out.tiltDeg ? s.tiltDeg : out.tiltDeg;
            out.rateDps = s.rateDps < out.rateDps ? s.rateDps : out.rateDps;
        }
        out.disagree = u0 && u1 && any && !tilt && !rate;

        if (!tilt)
            tilting_ = false;
        else if (!tilting_)
        {
            tilting_ = true;
            tiltSince_ = in.nowMs;
        }
        const bool dwelt = tilting_ && in.nowMs - tiltSince_ >= common::FLIP_DWELL_MS;
        if (!latched_ && (rate || dwelt))
        {
            latched_ = true;
            ++trips_;
            out.trip = true;
            out.rateTrigger = rate;
        }
        return out;
    }

    bool latched() const { return latched_; }
    uint32_t trips() const { return trips_; }

    // Back near level: at least one IMU usable and every usable one under FLIP_REARM_DEG.
    // No usable IMU = can't tell = not level.
    static bool nearLevel(const Inputs &in)
    {
        bool any = false;
        for (const SideView &s : in.side)
        {
            if (!s.usable)
                continue;
            if (s.tiltDeg >= common::FLIP_REARM_DEG)
                return false;
            any = true;
        }
        return any;
    }

    // Drop the latch unconditionally (log-only builds: FLIP_STOP_ENABLED false).
    void clear()
    {
        latched_ = false;
        tilting_ = false;
    }

    // A LEAN press while latched: clears the latch (true) only near level.
    bool tryClear(const Inputs &in)
    {
        if (!latched_ || !nearLevel(in))
            return false;
        latched_ = false;
        tilting_ = false;
        return true;
    }

private:
    bool latched_ = false;
    bool tilting_ = false;
    uint32_t tiltSince_ = 0;
    uint32_t trips_ = 0;
};
} // namespace flip
