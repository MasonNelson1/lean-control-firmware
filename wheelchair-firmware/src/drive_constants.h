#pragma once

#include <cstdint>

namespace common {
constexpr float WHEEL_CIRCUMFERENCE_M = 74.75f * 0.0254f;
// Shared derived value, refreshed when the dashboard changes wheel circumference.
inline float LINEAR_TO_RPM = 60.0f / WHEEL_CIRCUMFERENCE_M;
constexpr float MAX_ACCEL = 2.85f * 1.3f;      // m/s^2
constexpr float MAX_SPEED = 4.91744f;   // m/s (x% of 11 mph for testing).
constexpr float MAX_RPM_COMMAND_DIFF = 50;//the furthest that the rpm setpoint can be from the actual motor setpoint, helps to prevent overcurrent faults.

// Stop-band guard (stop_band_guard.h), court 2026-11-22 ABS_OVER_CURRENT at 17:08 (R)
// and 18:03 (L). In speed mode the VESC forces duty to 0 for any setpoint under
// s_pid_min_erpm (mcpwm_foc.c "Brake when set ERPM is below min ERPM"): it shorts
// the motor, and the current scales with wheel speed (~40 A per m/s here: ~58 A
// at 1.5 m/s, past the 49/52 A trip; ~14 A at 0.35 m/s). So a wheel still rolling
// faster than the release speed is commanded +-FLOOR (in its direction) instead
// of a near-zero or reversed setpoint, and the VESC's speed loop (current- and
// battery-limited) brakes it. 1 wheel RPM = 0.0319 m/s = 58.2 ERPM.
//  - FLOOR 8 RPM = 465 ERPM, 1.55x s_pid_min_erpm = 300 (5.2 RPM). Both VESCs read
//    back 300 from flash in the 11/22 logs (left 18:06, right 21:48). If a VESC were
//    ever reset to the stock 900 (15.5 RPM), 8 would sit inside its stop band again:
//    no worse than before this guard, but re-check after any VESC reconfiguration.
//  - FLOOR must stay well below RELEASE: the speed loop pulls the wheel down to
//    FLOOR, and the guard lets go only once the wheel is under RELEASE. A floor at or
//    above RELEASE would hold the chair rolling at the floor speed and never stop it.
//  - RELEASE 11 RPM (0.35 m/s): below it a 0 setpoint is safe (~14 A short).
//  - ENGAGE 14 RPM (0.45 m/s, ~17 A short): the guard arms above this and disarms
//    below RELEASE, so it doesn't chatter at the threshold.
constexpr float STOP_GUARD_FLOOR_RPM = 8.0f;
// Wheel hold brake (Charles/Mason live, 2026-12-02). While the guard holds a
// wheel, the floor setpoint only asks the VESC's speed loop to bring the wheel
// from its speed down to 8 RPM, and that loop's push is proportional to the gap
// (about 0.57 A per RPM at s_pid_kp 0.006), which shrinks to 3 RPM by the time
// the wheel reaches the 11 RPM release. Logged 19:40-19:48: held wheels braked
// with 2-5 A and slowed at 12-16 RPM/s; 87 holds in 189 s, median 0.6 s, longest
// 1.7 s, a third of the ride. The rider felt it as a delay going from a turn to
// straight, and as a slow turn-in when already rolling (the inside wheel has to
// slow or reverse).
// So a held wheel is braked with a current sized from how far it is from what
// the RIDER asked for (not from the floor): A_PER_RPM x |measured - wanted|,
// up to the "Wheel hold brake" setting. A brake current never shorts the motor,
// which is all the guard is there to prevent.
//  - A_PER_RPM 0.5: about what the speed loop gives per RPM of error today, so a
//    small ask (wheel at 16, rider wants 2) brakes like before at first (7 A) but
//    no longer fades away, and a reversal (wheel at 25, rider wants -35) gets the
//    full limit.
//  - MAX 24 A = the motor current limit stored on the VESCs (l_current_min -24 A,
//    court 2026-12-01). In a straight hard stop both wheels reach the floor at
//    about 58 RPM with a 50 RPM gap, where the speed loop was already at that
//    limit, so full-speed stops should brake as hard as before in their last 2 m/s.
//    UNTESTED on the chair as of this commit.
constexpr float STOP_GUARD_BRAKE_A_PER_RPM = 0.5f;
constexpr float STOP_GUARD_BRAKE_MAX_A = 24.0f;
constexpr float STOP_GUARD_RELEASE_RPM = 11.0f;
constexpr float STOP_GUARD_ENGAGE_RPM = 14.0f;
static_assert(STOP_GUARD_FLOOR_RPM + 2.0f <= STOP_GUARD_RELEASE_RPM, "the speed loop must be able to pull the wheel under RELEASE");
static_assert(STOP_GUARD_RELEASE_RPM < STOP_GUARD_ENGAGE_RPM, "hysteresis");

// Battery regen limit (regen_limit.h): how much charge current each VESC may push
// back into the battery while braking (the VESC's l_in_current_min). The battery
// is a Bioenno BLF-4830A (LiFePO4, 16 cells in series, ~53 V) with a protection
// board that cuts charging above some current nobody has measured yet.
//  - BASELINE 8.5 A per side (17 A into the pack): the most the chair uses, and
//    what it uses whenever the pack has room for it (see the voltage curve below).
//    Settled on the court 2026-12-01 (experiments E15) together with a -24 A motor
//    current limit and s_pid_kp 0.006, both stored on the VESCs. The three belong
//    together: with -24 A and only 3 A of regen the motor current surges to
//    -28..-33 A in a hard stop and the stop takes 9-14 m instead of about 6 m, and
//    one set of stops was ridden that way by accident after a restart.
//    It lives in two places on purpose. (a) Each VESC's flash, so a VESC powers up
//    with it and braking does not wait for the Teensy: stored with
//    "vesc_set.py set l_in_current_min=-8.5", and it is the only regen limit a
//    Bluetooth VESC write can ever store (vesc_patch.h). (b) Here: the Teensy
//    reads both VESCs after power-up and corrects one that holds something else
//    (not stored; DBG EVT regen-correct says so).
//    ONLY TESTED ON A MID-CHARGE PACK: 17.0 A total, 54.5 V peak from 53.3 V at
//    rest, no trip. The protection board's trip current is still unknown.
//  - FALLBACK 3 A per side: what both VESCs held in flash until 2026-12-02 and
//    what the chair rode with for weeks, at every state of charge. The limit
//    drops to it on a suspected battery protection trip and then stays there
//    until a power cycle or someone raises the setting on purpose. It is also the
//    bottom of the voltage curve, and where both VESCs wait when one of them is
//    found holding less than the other in the middle of a stop (both wheels then
//    brake alike).
//  - MAX 10 A per side (20 A into the pack): the top of the manual test range,
//    not a battery rating. Raise it only after the team has looked at the data.
//  - MAX_RAISE 2.5 A per write of the setting: a manual raise lands one small
//    step above the last good value (3 -> 5.5 -> 8 -> 8.5). Lowering is unlimited.
// Charles 2026-12-01 (live testing): sensor-fault checks (sensor at ADC rail,
// centre-of-pressure jump with a dead channel) only LOG while testing; they don't
// disarm. The team rides with a hand on the e-stop. Each would-be disarm logs
// "DBG EVT <ms> would-disarm why=<rail|cop-jump> raw=..." (at most 1 per second
// per reason). Set false to make them disarm again.
constexpr bool SENSOR_FAULTS_LOG_ONLY = true;

constexpr float REGEN_LIMIT_BASELINE_A = 8.5f;
constexpr float REGEN_LIMIT_FALLBACK_A = 3.0f;
constexpr float REGEN_LIMIT_MAX_A = 10.0f;
constexpr float REGEN_LIMIT_MAX_RAISE_A = 2.5f;
static_assert(REGEN_LIMIT_FALLBACK_A <= REGEN_LIMIT_BASELINE_A && REGEN_LIMIT_BASELINE_A <= REGEN_LIMIT_MAX_A,
              "fallback <= baseline <= the top of the test range");

// Voltage curve (Charles 2026-12-02): a full pack has no room for 17 A of charge,
// so the regen limit follows the pack's RESTING voltage: little near full, more
// as the pack is used, up to the setting (8.5 A unless someone changed it).
//     allowed per side = (TOP_V - resting voltage) / V_PER_A
// kept between FALLBACK 3 A and the setting, and rounded down to STEP_A.
//     resting voltage  <= 53.5 V   54.0 V   54.2 V   >= 54.35 V
//     allowed per side    8.5 A    5.0 A    4.0 A    3.0 A
//  - V_PER_A 0.15 V of bus rise per amp per side. MEASURED, 2026-12-01 court
//    session (logs/sessions/2026-12-01-221017.csv.gz): 339 samples with more than
//    10 A going into the pack, median 0.138, 90% of them under 0.155; the hardest
//    stops put 17.0 A in and the bus peaked at 54.5 V from 53.3-53.4 V at rest.
//    One pack, one evening, one resting voltage, room temperature.
//  - TOP_V 54.8 V: the highest the bus may be pushed in a stop. 0.2 V under 55.0 V,
//    where the VESCs start cutting regen themselves (l_battery_regen_cut_start
//    55 V, zero at l_battery_regen_cut_end 57 V, OVER_VOLTAGE fault at l_max_vin
//    57 V; VESC 6.06 mc_interface.c update_override_limits, both VESCs' dumps),
//    and 0.3 V above the highest bus voltage measured so far. The margin is a
//    CHOICE, not a measurement. At the 53.3-53.4 V of 12/01 it gives the full 8.5 A.
//  - A GUESS, and the weakest part: that the same 0.15 V per amp holds near full.
//    It will not. A LiFePO4 cell's voltage climbs steeply over its last few
//    percent (the charger stops at 58.2 V, 3.64 V a cell), so a nearly full pack
//    rises more per amp than this line says. Nothing has been measured above
//    53.4 V at rest. That is why the curve is already at the 3 A fallback from
//    54.35 V (3.40 V a cell, about where a rested full pack sits), and why it never
//    goes below 3 A: 3 A is what the chair rode with on full packs for weeks, and
//    above 55 V the VESCs taper it further by themselves.
//    To check it on a fresh pack: DBG BATT gives vrest, the limit and each
//    second's peak regen current and peak voltage; (vinMax - vrest) / (peak regen
//    per side) should stay near 0.15 and vinMax under 55 V.
//  - WITH A FULL PACK THE CHAIR BRAKES LIKE THE 3 A SETS OF E15 (9-14 m from full
//    speed, motor current surging to about -30 A against the -24 A limit) until
//    the pack has been ridden down to about 54 V at rest. That is the battery,
//    not a fault; this curve only stops the chair asking for what the pack
//    cannot take.
//  - STEP_A 0.5 A and HYST_V 0.1 V (one count of the VESC's voltage reading):
//    the limit moves in half-amp steps, and goes back up only once the resting
//    voltage is 0.1 V past the point where it came down, so it does not flutter.
//    Every change costs two CAN config frames and two read-backs.
constexpr float REGEN_CURVE_TOP_V = 54.8f;
constexpr float REGEN_CURVE_V_PER_A = 0.15f;
constexpr float REGEN_CURVE_STEP_A = 0.5f;
constexpr float REGEN_CURVE_HYST_V = 0.1f;
// Resting voltage: the bus voltage with the pack neither driving nor being
// charged, which is the only time it says how full the pack is.
//  - REST_A 1 A (both VESCs summed, either direction): above idle draw and sensor
//    noise (about +/-0.1 A), and 1 A moves this pack's voltage by under 0.1 V.
//  - SETTLE 2 s after the last current above that, then a 5 s low-pass. GUESSES:
//    the 12/01 log has one clean rest after a hard stop, and there the voltage
//    was within 0.06 V of its final value from 0.3 s on (the reading's resolution
//    is 0.1 V). Nothing is known about how long this pack takes to settle after
//    a long hard discharge. While riding without a 2 s rest the last value is
//    kept; a pack being ridden only gets emptier, so a stale value errs toward
//    less regen.
constexpr float REGEN_REST_A = 1.0f;
constexpr uint32_t REGEN_REST_SETTLE_MS = 2000;
constexpr float REGEN_REST_TAU_S = 5.0f;
// Raising the limit (lowering is always immediate): only while the chair is
// not braking on the motors, so no stop ever gets stronger half way through.
//  - CALM_A -1 A summed and CALM_MS 1 s: no battery current below -1 A for a
//    full second (coasting and rest noise sit above it), with fresh readings.
//  - RAISE_GAP 10 s between raises the Teensy makes by itself: a VESC that will
//    not take a raise is retried a few times, not hammered, and the limit cannot
//    hunt up and down faster than that.
constexpr float REGEN_RAISE_CALM_A = -1.0f;
constexpr uint32_t REGEN_RAISE_CALM_MS = 1000;
constexpr uint32_t REGEN_RAISE_GAP_MS = 10000;

// Protection-board trip detection. When the board blocks charging, regen current
// has nowhere to go: the bus capacitors charge up, the VESCs taper regen from
// l_battery_regen_cut_start 55 V to zero at l_battery_regen_cut_end 57 V and fault
// OVER_VOLTAGE at l_max_vin 57 V (both VESCs, 11/22 dumps), and the chair coasts.
//  - RISE 2.0 V above the REFERENCE (below), with meaningful regen. A pack
//    accepting charge rises by I*R; a pack refusing it jumps to the VESC cut-off
//    (55-57 V). It was 1.5 V until 2026-12-02, set when I*R was only an estimate
//    (0.5-1 V at 10-20 A). Measured 2026-12-01: 1.2-1.3 V at 17 A (the 8.5 A
//    baseline), so ordinary hard stops came within 0.2 V of a false trip, and a
//    false trip takes most of the braking away in the middle of a stop and keeps
//    it away. 2.0 V leaves 0.7 V at the baseline (0.5 V at the 10 A test maximum,
//    where I*R is 1.5 V). A pack that really stops taking charge still passes it
//    on its way to 55-57 V, where MAX_VIN and the VESC fault catch it too.
//  - REFERENCE = the bus minimum over the last WINDOW 2 s, taken only from
//    samples at REST_MAX_A +1 A or less (summed; rest or regen) and at least
//    RECENT 300 ms after the last draw above it. 2026-12-01 19:46:42 (limit 3 A):
//    a hard maneuver sagged the bus to 49.1 V under discharge, it recovered to
//    51.8 V at -0.8 A, and the old all-samples minimum called that a 2.7 V "rise".
//    +1 A: above idle draw and sensor noise; I*R at 1 A is tens of mV at most.
//    Discharge sag says nothing about the voltage the pack holds while charging,
//    so it's left out; the 300 ms hold-off keeps a stale sagged voltage sample
//    (5 Hz, see RECENT) paired with an already-low current out too. When a long
//    discharge leaves no such sample in the window, the last reference is kept:
//    discharging only lowers the pack's own voltage, so the held value can only
//    make a rise look smaller, never invent one.
//  - MAX_VIN 56.5 V: above any voltage a 16s LiFePO4 pack reaches while still
//    accepting charge at these currents, and 0.5 V under the VESCs' 57 V fault.
//  - REGEN_A -2 A (both VESCs summed) within the last RECENT 300 ms: a rise trips
//    only while we push meaningful charge into the pack. When the board blocks
//    charging, the VESC's input current (computed from the motor side) still
//    shows the regen it is trying to push, up to 6 A summed at the 3 A fallback
//    and 17 A at the baseline, until the 55 V taper; coasting, a light touch on the
//    brake or the tail of a maneuver sit around -1 A or less (-0.8 A at 19:46:42),
//    rest noise is about +/-0.1 A. Deliberately not relaxed when the
//    limit is raised: a raised limit makes real trips show more current, not
//    less, and MAX_VIN and the VESC fault still catch any rise this misses.
//    RECENT 300 ms: the input current stays negative while the bus spikes, but
//    STATUS_4 (50 Hz) and the 5 Hz voltage samples don't line up in time.
//  - VIN_VALID 40 V: ignore 0 / garbage voltages (a VESC not yet reporting).
//  - REARM 2 s: one trip line and one fall-back per episode, not one per sample.
constexpr float REGEN_TRIP_RISE_V = 2.0f;
constexpr uint32_t REGEN_TRIP_WINDOW_MS = 2000;
constexpr float REGEN_TRIP_MAX_VIN = 56.5f;
constexpr float REGEN_TRIP_REGEN_A = -2.0f;
constexpr float REGEN_TRIP_REST_MAX_A = 1.0f;
constexpr uint32_t REGEN_TRIP_RECENT_MS = 300;
constexpr float REGEN_TRIP_VIN_VALID = 40.0f;
constexpr uint32_t REGEN_TRIP_REARM_MS = 2000;

// Button qualification (button_guard.h). 2026-12-01: after a rewire the wheels-off
// bench test aborted three times on "button" with nobody near the chair, and the
// glitch telemetry caught a raw LOW on the CAL line (pin 4) while the motors ran.
// Noise coupled from the motor wiring lasts microseconds; a human press lasts
// 80 ms or more. So a press counts only once its line has been LOW without a break
// for the qualification time; the interrupts only timestamp pulses for DBG BTN.
//  - LEAN, REMOTE, and the CAL line's own press/release: 20 ms, 4x shorter than
//    the quickest human tap, 2000x a 10 us spike. The DISARM hold into ASSIST
//    starts from a qualified DISARM press.
//  - DISARM: 5 ms. It is the stop request, so it stays fast (was 50 ms debounce),
//    still 500x a 10 us spike.
//  - Release: the line HIGH without a break for 20 ms. Shorter HIGH blips while a
//    button is held are contact chatter, not a release (ezButton used to give the
//    same tolerance with its 50 ms debounce).
//  - Bounce window 50 ms (telemetry only): pulses ending up to 50 ms before a
//    qualified press starts, inside it, or starting up to 50 ms after its release
//    are contact bounce, not glitches.
constexpr uint32_t BUTTON_QUALIFY_MS = 20;
constexpr uint32_t DISARM_QUALIFY_MS = 5;
constexpr uint32_t BUTTON_RELEASE_MS = 20;
constexpr uint32_t BUTTON_BOUNCE_MS = 50;
// DBG BTN lines: at most ~20 per second (burst of 20), the rest counted as dropped.
// Each line is ~110 bytes and the HC-06 link is near its ~5.8 kB/s practical limit.
constexpr uint32_t BUTTON_LOG_PER_S = 20;

// CAL press: glitch-proof; Charles 2026-12-01: CAL doesn't need to be quick. In
// LEAN a calibration zeroes both motors, so a glitch passing the old 50 ms debounce
// mid-ride would have made the chair coast. A calibration now starts only when the
// CAL line has been LOW without a break for CAL_HOLD_MS (it starts at that moment,
// not on release, so the rider sees it take) AND the chair is stopped: both wheels
// under CAL_STILL_RPM by a STATUS_1 under CAL_STATUS_FRESH_MS old, and nothing
// commanding motion (target and sent RPM under CAL_STILL_RPM).
constexpr uint32_t CAL_HOLD_MS = 1000;
constexpr float CAL_STILL_RPM = 2.0f;
constexpr uint32_t CAL_STATUS_FRESH_MS = 200;
// Holding CAL on past this (from first touch) starts the dynamic reach
// calibration, which ends in DISARM on release (issue #12, "long press disarms").
// It was 300 ms after the press; with a 1 s start every "hold until it takes"
// press would have drifted into it and disarmed. 4 s keeps it a deliberate act,
// 3 s past the start.
constexpr uint32_t CAL_REACH_HOLD_MS = 4000;
static_assert(CAL_REACH_HOLD_MS >= CAL_HOLD_MS + 3000, "the reach hold must stay well past the calibration start");

}

namespace DriveConstants = common;
