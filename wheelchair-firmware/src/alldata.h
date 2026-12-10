#pragma once

// The all-data ride log (Charles, 2026-12-09: "when I say I want all the data
// that we possibly could have, I mean that"). LOG ONLY: nothing here reaches a
// wheel command, a mode or a safety behaviour. What it adds to the ride log
// (sd_log.h records 4-9, the SD card or the Bluetooth RAM log alike):
//   CTRL       every control tick (200 Hz): lean command, wheel targets, smoother,
//              raw seat counts, and the exact CAN command each VESC was sent
//   INTERNALS  with each 50 Hz sample: smoother internals, caps, every compensation
//              shift, side-forward suppression, braking and intent estimators
//   IMU        every VESC IMU reply, all 16 fields (40 Hz per VESC in LEAN, 20 Hz in
//              the other modes, 5 Hz parked)
//   VALUES     every COMM_GET_VALUES (fault poll, 5 Hz per VESC) and the log's own
//              GET_VALUES_SELECTIVE (5 Hz per VESC): 10 Hz of every value per VESC
//   VSTATUS    10 Hz per VESC: the latest STATUS_1..6 frames, raw
//   TEENSY     10 Hz: loop timing, CPU temperature, CAN and Bluetooth counters,
//              knobs, buttons, profiles, battery
//   and the once-a-second state lines as text (sd_log.h keepLine, rich).
// docs/TELEMETRY-INVENTORY.md lists every signal and where it is logged.
//
// THE SWITCH is PROFILE below. Bytes per second into the log, and what the
// Bluetooth RAM ride log (no card, no PSRAM: 1024 sectors x 496 bytes = 508 kB;
// 960 at Full, sd_store.cpp RecordsWithoutCard) then holds
// (docs/TELEMETRY-INVENTORY.md has the sums):
//   Off   exactly the log before 2026-12-09: 3.9 kB/s, about 130 s
//   Lite  IMU (all 16 fields) at the old poll rates, INTERNALS at 10 Hz, no CTRL,
//         no SELECTIVE poll, 2 Hz VSTATUS / TEENSY, no rich text: 7.5 kB/s riding, 68 s
//   Full  everything above: 23.5 kB/s riding in LEAN (20 s), 14 kB/s pushed by
//         hand in DISARM (34 s), 5.7 kB/s parked in DISARM
// A card (64 MB files: 45 minutes each at Full, rolling) or the 8 MB PSRAM chip
// (5.7 minutes at Full) make the rate a non-issue; the 512 kB RAM log is the
// tight case.
//
// Parked in DISARM (sdlog::quietMoment: the moment the laptop pulls the log) the
// log drops to a trickle whatever the profile, and while a Bluetooth dump runs
// the records 4-9 stop altogether, so the dump (8 kB/s) always outruns the
// newest sectors overwriting the oldest.
//
// Pure, no Arduino. main.cpp logAllData() gathers the values and asks this when.

#include <cstdint>

namespace alldata
{
enum class Profile : uint8_t
{
    Off,
    Lite,
    Full,
};
constexpr Profile PROFILE = Profile::Lite; // 2026-12-09: no card, no PSRAM; Full holds only ~20 s of RAM log. Set Full once a card or PSRAM is in.

struct Rates
{
    bool on = false;
    // CTRL every Nth control tick in a drive mode (LEAN, REMOTE, ASSIST, the bench,
    // the safety brake); 0 = never.
    uint8_t ctrlEvery = 0;
    // ...and in DISARM with the wheels turning (seat sampled at 20 Hz there).
    uint8_t ctrlEveryDisarm = 0;
    // INTERNALS with every Nth SAMPLE (50 Hz); 0 = never.
    uint8_t internalsEvery = 0;
    // The VESC IMU polled at the log rates (vesc_monitor.h LogConfig: 25 ms per
    // VESC in a drive mode, 50 ms in DISARM) instead of the old 50 / 200 ms.
    bool imuFastPolls = false;
    // Every Nth IMU reply into the log.
    uint8_t imuEvery = 0;
    // COMM_GET_VALUES_SELECTIVE poll interval (both VESCs alternating); 0 = none.
    uint16_t selectiveMs = 0;
    // Fault-poll GET_VALUES replies into the log.
    bool values = false;
    // VSTATUS and TEENSY interval, ms; 0 = never.
    uint16_t vescStatusMs = 0, teensyMs = 0;
    // The once-a-second state lines as text (sd_log.h keepLine).
    bool richText = false;
};

constexpr Rates rates(Profile p)
{
    Rates r;
    if (p == Profile::Off)
        return r;
    r.on = true;
    r.values = true;
    if (p == Profile::Full)
    {
        r.ctrlEvery = 1;
        r.ctrlEveryDisarm = 10;
        r.internalsEvery = 1;
        r.imuFastPolls = true;
        r.imuEvery = 1;
        r.selectiveMs = 100;
        r.vescStatusMs = 100;
        r.teensyMs = 100;
        r.richText = true;
    }
    else
    {
        r.internalsEvery = 5;
        r.imuEvery = 1;
        r.vescStatusMs = 500;
        r.teensyMs = 500;
    }
    return r;
}

// Parked (quietMoment): the trickle. The IMU goes back to its old idle poll
// (5 Hz per VESC), no SELECTIVE poll, no CTRL, no rich text.
constexpr Rates quietRates(Profile p)
{
    Rates r;
    if (p == Profile::Off)
        return r;
    r.on = true;
    r.values = true;
    r.internalsEvery = 10;
    r.imuEvery = 1;
    r.vescStatusMs = 1000;
    r.teensyMs = 1000;
    return r;
}

// Every Nth call says yes (N = 0: never). The first call says yes.
class Every
{
public:
    bool due(uint8_t n)
    {
        if (n == 0)
            return false;
        const bool yes = count_ == 0;
        count_ = static_cast<uint8_t>((count_ + 1) % n);
        return yes;
    }

private:
    uint8_t count_ = 0;
};

// At most once per `ms` (0: never).
class Interval
{
public:
    bool due(uint32_t nowMs, uint32_t ms)
    {
        if (ms == 0 || (started_ && nowMs - lastMs_ < ms))
            return false;
        started_ = true;
        lastMs_ = nowMs;
        return true;
    }

private:
    bool started_ = false;
    uint32_t lastMs_ = 0;
};

// ms since `at`, for a u8 age field: 254 = that or older, 255 = never.
inline uint8_t age8(bool ever, uint32_t nowMs, uint32_t at)
{
    if (!ever)
        return 255;
    const uint32_t a = nowMs - at;
    return a > 254 ? 254 : static_cast<uint8_t>(a);
}
} // namespace alldata
