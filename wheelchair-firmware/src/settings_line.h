#pragma once

// LOG ONLY (2026-12-09). The compensation values in force, as one short line:
//
//   DBG SET <ms> why=<boot|lean|change|periodic> b= bf= l= t= rf= rb= rl= rr= ifg= isg= iyg= ihz= iz= d=<0|1>
//
//   b   97  Braking lean compensation, in per m/s^2
//   bf  98  Braking turn fade
//   l   123 Launch lean compensation, in per m/s^2
//   t   125 Turn lean compensation, in per m/s^2
//   rf rb rl rr  92-95 reach forward, back, left, right, in
//   ifg isg iyg  135-137 Option D's forward, side (in per m/s^2) and yaw (in per rad/s) gains
//   ihz iz       138-139 Option D's body frequency (Hz) and damping
//   d   1 when this build has Option D (options::D_INTENT); with 0 the five i* values are unused
//
// Printed at boot, on every entry to LEAN, and after any of those values changes
// (a Bluetooth write, a reach calibration, a profile selection), once the values
// have been still for QuietMs, so a burst of writes gives one line; a value that
// keeps changing still gets a line every MaxWaitMs. And again PeriodicMs after
// the last line whatever happened (why=periodic, 2026-12-09): Bluetooth loses
// about a fifth of the lines and connects about 15 s after power-on, so the
// boot line never reached the laptop and the LEAN-entry one was lost at random;
// on 12/09 two of three builds' settings could not be confirmed. Ride logs never said which
// compensation was in force: past analyses dug it out of chat transcripts. About
// 150 bytes; kept on the SD card (sd_log.h keepLine) and sent over Bluetooth like
// every DBG line. Nothing here changes a wheel command.
//
// Pure logic (no Arduino). Test: tests/native/drive_settings_test.cpp.

#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace setline
{
constexpr int Count = 13; // the values, in the order of the line (d is separate)
constexpr uint32_t QuietMs = 200;
constexpr uint32_t MaxWaitMs = 1000;
constexpr uint32_t PeriodicMs = 10000;

struct Tracker
{
    // Returns why a line is due now ("boot", "lean", "change", "periodic"), or
    // nullptr. enteredLean: the mode became LEAN since the last call. mayRepeat
    // false holds a due periodic line back (main.cpp: another long line just
    // went out); the others are never held.
    const char *update(const float (&now)[Count], uint32_t ms, bool enteredLean, bool mayRepeat = true)
    {
        if (!started_)
        {
            started_ = true;
            take(now, ms);
            return "boot";
        }
        if (!same(now, seen_))
        {
            if (same(seen_, logged_))
                pendingSince_ = ms; // the first change since the last line
            copy(seen_, now);
            changedAt_ = ms;
        }
        if (enteredLean)
        {
            take(now, ms);
            return "lean";
        }
        if (!same(seen_, logged_) && (ms - changedAt_ >= QuietMs || ms - pendingSince_ >= MaxWaitMs))
        {
            take(now, ms);
            return "change";
        }
        if (mayRepeat && ms - lastLineAt_ >= PeriodicMs)
        {
            take(now, ms);
            return "periodic";
        }
        return nullptr;
    }

private:
    static bool same(const float (&a)[Count], const float (&b)[Count])
    {
        for (int i = 0; i < Count; ++i)
            if (a[i] != b[i])
                return false;
        return true;
    }
    static void copy(float (&to)[Count], const float (&from)[Count])
    {
        for (int i = 0; i < Count; ++i)
            to[i] = from[i];
    }
    void take(const float (&now)[Count], uint32_t ms)
    {
        copy(seen_, now);
        copy(logged_, now);
        changedAt_ = pendingSince_ = lastLineAt_ = ms;
    }
    float seen_[Count] = {};
    float logged_[Count] = {};
    uint32_t changedAt_ = 0, pendingSince_ = 0, lastLineAt_ = 0;
    bool started_ = false;
};

// The line, with its newline. Returns snprintf's length.
inline int format(char *out, size_t size, uint32_t ms, const char *why, const float (&v)[Count], bool d)
{
    return snprintf(out, size,
                    "DBG SET %lu why=%s b=%.3f bf=%.2f l=%.3f t=%.3f rf=%.2f rb=%.2f rl=%.2f rr=%.2f "
                    "ifg=%.3f isg=%.3f iyg=%.3f ihz=%.2f iz=%.2f d=%d\n",
                    static_cast<unsigned long>(ms), why, static_cast<double>(v[0]), static_cast<double>(v[1]),
                    static_cast<double>(v[2]), static_cast<double>(v[3]), static_cast<double>(v[4]),
                    static_cast<double>(v[5]), static_cast<double>(v[6]), static_cast<double>(v[7]),
                    static_cast<double>(v[8]), static_cast<double>(v[9]), static_cast<double>(v[10]),
                    static_cast<double>(v[11]), static_cast<double>(v[12]), d ? 1 : 0);
}
} // namespace setline
