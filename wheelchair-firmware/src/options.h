#pragma once

// ============================================================================
// WHICH BUILD THIS IS. Edit only the four lines in the box, then flash.
// Or let the tool write them: python -X utf8 tools\options_select.py <name>
// (names and build stamps: docs/tuning-options/COMBINATIONS.md).
// ----------------------------------------------------------------------------
namespace options {
constexpr int A_RUNG = -1;       // Option A ladder: -1 off, 0-4 a rung, 3 = A's pick (OPTION-A-refine.md)
constexpr bool B_TORQUE = false; // Option B: Teensy wheel-speed loop sends motor current (OPTION-B-torque.md)
constexpr bool C_YAW = false;    // Option C: yaw-rate turn layer with gyro feedback, LEAN only (OPTION-C-yaw.md)
constexpr bool D_INTENT = false; // Option D: rider-intent estimator, LEAN corner layout (OPTION-D-intent.md)
} // namespace options
// ============================================================================

// What each line does, and what "all off" is (2026-12-09, branch
// charles/options-integrated, which merges the four option branches):
//
// All four off = charles/mason-fixes-6 (fixes 4, 5 and 6: reverse curve 1.2,
// forward smoothing in a far side lean, pivot lead limit 30, drift 25, standstill
// hold 0.10, tuning generation 5, the 12/05 and 12/08 seeds) PLUS the save fix
// (known issue 1, main.cpp saveSettingsToActiveProfile). The save fix is in every
// build: it is not part of Option A's ladder, and without it no value a flash or
// a reach calibration sets survives a power-off. One more difference, only on a
// Teensy that has already run an Option A rung: its seed marker (0xB0-0xB4) is
// taken as "seeded", so going back to all-off does not re-run the 12/05 seed over
// the rider's calibration (main.cpp, the seed block).
//
// A_RUNG: -1 = off (above). 0 = as ridden on 2026-12-08 (build d655fff7: fixes 4-6
//   rolled back, lead 10). 1 = fixes 4 + 5 (lead still 10). 2 = + lead 30, drift 10.
//   3 = + forward smoothing near standstill 0.08 s, seeded and saved (A's pick).
//   4 = + standstill breakaway 0.06. Each rung's first boot puts the RAM-only
//   tuning back to that rung's defaults (tuning generation 10 + rung).
// B_TORQUE: in LEAN and REMOTE the wheels get CAN current commands from
//   torque_loop.h instead of RPM setpoints; no stop guard, hold or reverse brake
//   while on current. Parked at standstill and on stale status frames: today's
//   RPM path. The bench runs a current sign check first. BENCH FIRST, never ride it
//   first (the doc's bring-up). "B0" is NOT this switch: it is VESC and Teensy
//   settings only (kp 0.03, ki 0.03, min ERPM 100; settings 112 and 133 at 0).
// C_YAW: in LEAN the turn smoother and pivot lead limit are replaced by
//   yaw_turn.h (settings 129 and 130 unused). REMOTE keeps the old turn.
// D_INTENT: in LEAN with the corner layout, lean_intent.h replaces the braking,
//   launch and turn compensation (settings 97, 123, 125 ignored), the reverse
//   curve, the far-side-lean forward smoothing and the standstill hold (setting
//   134 ignored; its own gate uses the same 10%).
//
// When two are on (docs/tuning-options/COMBINATIONS.md has the table):
//   A + D  D owns the reverse curve, the side-lean smoothing and the standstill
//          hold. Rungs 0, 1 and 4 change only those (or roll fixes 6 back under
//          D), so they are refused below. Rungs 2 and 3 act where D does not (the
//          pivot lead and drift, the forward smoother) and do apply.
//   A + C  C replaces the turn smoother and the lead limit: rung 2's lead 30 is
//          unused in LEAN; its drift 10 applies (C keeps the drift standing still).
//          Rungs 1, 3 and 4 act upstream of C and apply.
//   A + B  A's settings shape the reference B follows. While B is on current,
//          the stop guard, hold brake and reverse brake A's numbers assume are
//          not used; parked or on stale frames they are.
//   B + C  C's output is B's reference. C's 0.10 s lead was fitted to the VESC
//          speed loop's lag; B's turn axis lags about 0.04 s, so C leads more
//          than it needs. As built: C unchanged on top of B (no torque feed-forward
//          from referenceRate() yet; OPTION-C-yaw.md section 2 proposes one).
//   B + D, C + D  D works on the seat reading, upstream of both; nothing shared.
//          D's turn-rate term reads the measured yaw (gyros, else wheels). It does
//          NOT use C's referenceRate() yet: that would change D's behaviour.

static_assert(options::A_RUNG >= -1 && options::A_RUNG <= 4,
              "options.h A_RUNG: -1 (off) or a rung 0-4 of Option A's ladder");
static_assert(!(options::D_INTENT && options::A_RUNG == 0),
              "options.h: A rung 0 with D. Rung 0 rolls fixes 4-6 back; D replaces fixes 4 and 5 and the "
              "roll-back would leave only the lead limit at 10. Use A_RUNG -1, 2 or 3 with D.");
static_assert(!(options::D_INTENT && options::A_RUNG == 1),
              "options.h: A rung 1 with D. Rung 1 is the reverse curve and the side-lean smoothing, which D "
              "replaces, so the ride would test nothing of A. Use A_RUNG -1, 2 or 3 with D.");
static_assert(!(options::D_INTENT && options::A_RUNG == 4),
              "options.h: A rung 4 with D. Rung 4's change is the standstill hold (setting 134), which D "
              "ignores (its own gate). Use A_RUNG -1, 2 or 3 with D.");

namespace options {
// One word for the SD log and the dashboard: "A3+C", "D+B+C", "off".
// Printed with every DBG BOOT line (main.cpp) as
//   DBG EVT <ms> options A=<rung|-1> B=<0|1> C=<0|1> D=<0|1> name=<word>
constexpr bool A_ON = A_RUNG >= 0;
inline const char *name()
{
    static char text[16] = {};
    if (text[0])
        return text;
    char *p = text;
    const auto add = [&p](const char *s) {
        if (p != text)
            *p++ = '+';
        while (*s)
            *p++ = *s++;
    };
    if (A_ON)
    {
        const char a[3] = {'A', static_cast<char>('0' + A_RUNG), 0};
        add(a);
    }
    if (D_INTENT)
        add("D");
    if (B_TORQUE)
        add("B");
    if (C_YAW)
        add("C");
    if (p == text)
        add("off");
    *p = 0;
    return text;
}
} // namespace options
