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
constexpr float STOP_GUARD_RELEASE_RPM = 11.0f;
constexpr float STOP_GUARD_ENGAGE_RPM = 14.0f;
static_assert(STOP_GUARD_FLOOR_RPM + 2.0f <= STOP_GUARD_RELEASE_RPM, "the speed loop must be able to pull the wheel under RELEASE");
static_assert(STOP_GUARD_RELEASE_RPM < STOP_GUARD_ENGAGE_RPM, "hysteresis");

// Regen limit test (regen_limit.h, Charles 2026-12-01): find the battery-current
// regen level at which the battery's protection board (Bioenno BLF-4830A, LiFePO4
// 16s, ~53 V) trips on charge overcurrent. The live "Regen limit per side" setting
// raises each VESC's l_in_current_min without storing it.
//  - DEFAULT 3 A = what both VESCs hold in flash (l_in_current_min -3 A in the
//    11/22 dumps), so the setting's boot value matches the VESCs' boot value.
//  - MAX 10 A per side (20 A into the pack): the top of the planned test, not a
//    battery rating. Raise it only after the team has looked at the data.
//  - MAX_RAISE 2.5 A per write: the planned steps are 3 -> 5 -> 7.5, so each trip
//    attempt lands one small step above the last good one. Lowering is unlimited.
// Charles 2026-12-01 (live testing): sensor-fault checks (sensor at ADC rail,
// centre-of-pressure jump with a dead channel) only LOG while testing; they don't
// disarm. The team rides with a hand on the e-stop. Each would-be disarm logs
// "DBG EVT <ms> would-disarm why=<rail|cop-jump> raw=..." (at most 1 per second
// per reason). Set false to make them disarm again.
constexpr bool SENSOR_FAULTS_LOG_ONLY = true;

constexpr float REGEN_LIMIT_DEFAULT_A = 3.0f;
constexpr float REGEN_LIMIT_MAX_A = 10.0f;
constexpr float REGEN_LIMIT_MAX_RAISE_A = 2.5f;

// Protection-board trip detection. When the board blocks charging, regen current
// has nowhere to go: the bus capacitors charge up, the VESCs taper regen from
// l_battery_regen_cut_start 55 V to zero at l_battery_regen_cut_end 57 V and fault
// OVER_VOLTAGE at l_max_vin 57 V (both VESCs, 11/22 dumps), and the chair coasts.
//  - RISE 1.5 V above the REFERENCE (below), with meaningful regen: a pack
//    accepting charge rises only by I*R (estimated 0.5-1 V at 10-20 A; not yet
//    measured on this pack), a pack refusing it jumps to the VESC cut-off. Check
//    the rise in DBG BATT (vinMax vs vmin2s) on the first stops at 5 A.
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
//    shows the regen it is trying to push, up to 6 A summed at the 3 A default
//    and more when raised, until the 55 V taper; coasting, a light touch on the
//    brake or the tail of a maneuver sit around -1 A or less (-0.8 A at 19:46:42),
//    rest noise is about +/-0.1 A. Deliberately not relaxed when the
//    limit is raised: a raised limit makes real trips show more current, not
//    less, and MAX_VIN and the VESC fault still catch any rise this misses.
//    RECENT 300 ms: the input current stays negative while the bus spikes, but
//    STATUS_4 (50 Hz) and the 5 Hz voltage samples don't line up in time.
//  - VIN_VALID 40 V: ignore 0 / garbage voltages (a VESC not yet reporting).
//  - REARM 2 s: one trip line and one fall-back per episode, not one per sample.
constexpr float REGEN_TRIP_RISE_V = 1.5f;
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

// ------------------------------------------------------------------------------
// Flip (tip-over) stop (Charles 2026-12-01; imu_tilt.h, flip_detect.h).
// Both VESC 6 MK6 carry a BMI160 IMU; the Teensy polls COMM_GET_IMU_DATA from each
// (vesc_monitor.h) and measures tilt as the angle between the VESC's current gravity
// vector (its own Madgwick AHRS, 200 Hz) and the one captured as "level". A flip
// zeroes both motor currents, disarms and latches until the chair is back near level
// and the rider presses LEAN.
//
// FLIP_STOP_ENABLED acts even while SENSOR_FAULTS_LOG_ONLY is true: a chair on its
// side or back with the motors still driving is worse than any false stop, and the
// detector needs both IMUs to agree (one if the other is silent), so one bad sensor
// can't stop the chair. false = detect and log "DBG EVT would-disarm why=flip" only.
constexpr bool FLIP_STOP_ENABLED = true;
//  - TILT 45 deg sustained DWELL 200 ms (starting point from Charles). Direction-agnostic:
//    the VESC mounting is unknown, so forward, back (a tip-back) and sideways all count
//    the same. A loaded power chair passes its static tipping point at roughly 15-30 deg,
//    so 45 deg held means it is going over or already on its side or back; DWELL rides
//    out a single bad sample (each VESC is sampled every 100 ms, the pair every 50 ms).
//    A hard stop (MAX_ACCEL 3.7 m/s^2 = 0.38 g) would fool a bare accelerometer by
//    ~21 deg; the VESC's AHRS rejects most of it (gyro-led, accelerometer correction
//    capped near 11 deg/s), so a stop reads a few degrees.
//  - RATE: a tilt rate of RATE_DPS or more while already RATE_TILT_DEG over: stop at once,
//    no dwell (catches a tip-back early, while it can still matter). Rate = the gyro
//    component across gravity, so spinning in place (yaw up to ~600 deg/s at 90 RPM
//    opposing wheels) never counts. 30 deg is past any ramp (ADA 4.8 deg, steep 10 deg)
//    or curb drop the chair should ride through.
//  - REARM 15 deg: a LEAN press clears the latch only when every IMU that is reporting
//    reads within 15 deg of level (the chair is back on its wheels, anti-tippers included).
constexpr float FLIP_TILT_DEG = 45.0f;
constexpr uint32_t FLIP_DWELL_MS = 200;
constexpr float FLIP_RATE_DPS = 100.0f;
constexpr float FLIP_RATE_TILT_DEG = 30.0f;
constexpr float FLIP_REARM_DEG = 15.0f;
static_assert(FLIP_RATE_TILT_DEG < FLIP_TILT_DEG && FLIP_REARM_DEG < FLIP_RATE_TILT_DEG, "rearm < rate tilt < tilt");
// IMU sample handling (imu_tilt.h):
//  - STALE 300 ms: no IMU reply from a VESC for 3 polls (100 ms each) and that side is
//    left out; the other decides alone. Both stale: no detection (and nothing stops).
//  - LEVEL capture (at boot, and on request: chair_config.py imu-level): the chair still
//    (both wheels and commands under CAL_STILL_RPM by a fresh STATUS_1), the IMU still
//    (|gyro| under STILL_DPS: BMI160 zero-rate offset is up to ~3 deg/s uncalibrated,
//    gyro_offsets are 0 on both VESCs), |accel| within STILL_G of 1 g, and the AHRS
//    agreeing with the accelerometer within CONVERGED_DEG (a VESC that just booted starts
//    its AHRS flat and needs up to ~15 s to settle at madgwick_beta 0.1), all for LEVEL_MS.
//    The reference is the average AHRS gravity over that second.
//  - SUSPECT: when the IMU is still (as above but SUSPECT_G) and its AHRS disagrees with its
//    accelerometer by more than SUSPECT_DEG, that side's AHRS can't be trusted (a VESC
//    reboot mid-session) and is left out. 25 deg: a hard stop tilts the accelerometer up to
//    ~18 deg within |a| <= 1.05 g, so braking never marks a good IMU suspect.
constexpr uint32_t IMU_STALE_MS = 300;
constexpr uint32_t IMU_LEVEL_MS = 1000;
constexpr float IMU_STILL_DPS = 8.0f;
constexpr float IMU_STILL_G = 0.05f;
constexpr float IMU_CONVERGED_DEG = 3.0f;
constexpr float IMU_SUSPECT_DEG = 25.0f;
constexpr float IMU_SUSPECT_DPS = 10.0f;
constexpr float IMU_SUSPECT_G = 0.05f;

}

namespace DriveConstants = common;
