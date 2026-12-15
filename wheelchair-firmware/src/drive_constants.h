#pragma once

#include <cstdint>

#include "options.h"

namespace common {
// Option A ladder (docs/tuning-options/OPTION-A-refine.md, 2026-12-09): which rung
// of the tuning ladder this build rides. Each rung adds one or two changes to the
// one before; flash the next rung by changing this one number. Settings the chair
// stores follow it too: the tuning store's generation and the saved-settings seed
// in main.cpp are keyed on it, so every rung reaches the chair on its first boot.
// The rung is chosen in src/options.h (options::A_RUNG), with the other options.
// -1 = Option A off: every value below is then charles/mason-fixes-6's (fixes 4-6
// on, lead 30, drift 25, breakaway 0.10, tuning generation 5, no rung seed).
// The save fix (known issue 1, main.cpp saveSettingsToActiveProfile) is in every
// rung, rung 0 included: without it no flash-seeded value survives a power-off.
//  0  as ridden on 2026-12-08 (build d655fff7, measured from the SD logs)
//  1  fixes 4 + 5: forward command smoothed in a far side lean; reverse curve 1.2
//  2  pivot lead limit 30 (fixes 6) + pivot drift gain 10
//  3  forward smoothing near standstill 0.08 s, saved so it lasts (recommended)
//  4  standstill breakaway 0.06 (a branch: costs creep on a shot)
constexpr int OPTION_A_RUNG = options::A_RUNG;
static_assert(OPTION_A_RUNG >= -1 && OPTION_A_RUNG <= 4, "-1 (off) or rungs 0-4");
constexpr bool OPTION_A_OFF = OPTION_A_RUNG < 0; // mason-fixes-6's values below
constexpr float WHEEL_CIRCUMFERENCE_M = 74.75f * 0.0254f;
// Shared derived value, refreshed when the dashboard changes wheel circumference.
inline float LINEAR_TO_RPM = 60.0f / WHEEL_CIRCUMFERENCE_M;
constexpr float MAX_ACCEL = 2.85f * 1.3f;      // m/s^2
constexpr float MAX_SPEED = 4.91744f;   // m/s (x% of 11 mph for testing).
constexpr float CONTROLLER_MAX_SPEED = 0.5f; // Fraction of MAX_SPEED for REMOTE commands.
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
// Spin exit yaw tether (spin_exit.h, ride 8 on 2026-12-09). After a spin ends
// into a forward ask, the forward channel may lead the backward wheel's measured
// speed by a tether that starts at the exit's wheel difference (~110 RPM) and
// shrinks at DECAY to FLOOR. 400 RPM/s: just under how fast the backward wheel
// came up when the forward wheel was not dragging it (ride 8 20:03:45.14: -56 to
// -5 RPM in 100 ms), so a backward wheel that reverses briskly (Reverse brake)
// never holds the forward wheel back, and one that stalls (ride 8: -16..-23 RPM
// for 400 ms, the chair turning on) makes the forward wheel wait. Higher = less
// overshoot, slower sprint; 0 = off. Host plant (spin_exit_test): 150 -> 57 deg
// 330 ms, 400 -> 47 deg 530 ms, 800 -> 33 deg 800 ms (no Reverse brake modelled).
constexpr float SPIN_EXIT_YAW_DECAY_RPM_S = 400.0f;
constexpr float SPIN_EXIT_TETHER_FLOOR_RPM = 10.0f;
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
// LEAN pivot allowance (lean_wheel_targets.h): how far past zero the inside wheel
// may be asked to go, i.e. how much of a turn may come from spinning on the spot.
//  - PIVOT 52 RPM: the half difference a full side lean asks for at standstill
//    (turn authority 0.45 x reference 0.75 x 155 RPM), so a spin from rest is
//    never limited by this.
//  - FADE 25 RPM (0.8 m/s): by this rolling speed no pivot is left and the inside
//    wheel stops at zero. Halfway (12.5 RPM, a slow walk) half the spin remains.
//    A first guess; not ridden as of this commit.
// LEAN turn channel (lean_wheel_targets.h TurnSmoother). Until 2026-12-02 each
// wheel's command went through the same smoother as a sprint start, whose
// acceleration limit (MAX_ACCEL, about 116 wheel RPM/s) is there so the chair
// does not throw the rider forward or back. A turn is the two wheels moving
// apart, so the same limit applied to it: swinging from a 30 RPM turn one way
// to 30 the other is 60 RPM per wheel, half a second at that limit. Charles,
// watching S-turns: "he leans to the right and then like a second later the
// chair is turning ... it should be one to one".
// The turn (half the wheel difference) now has its own smoother, and only the
// forward part (the mean) keeps the sprint limits.
//  - TAU 0.04 s: just enough to take single-sample steps out of the lean signal
//    (the control tick is 5 ms; the lean reading is a median of 3 ticks).
//  - MAX_RATE 400 RPM/s of half difference: that S-turn swing in 0.15 s. The
//    motors may not manage it; this is how fast the COMMAND may move, and the
//    VESC current limits decide the rest. A first guess, not ridden yet.
constexpr float LEAN_TURN_TAU_S = 0.04f;
constexpr float LEAN_TURN_MAX_RATE_RPM_S = 120.0f; // 400 at first; 120 is where S-turns "felt great" (21:12)
// Lean filter and launch compensation (Charles/Mason live, 2026-12-02, ride of
// 20:48). The seat reads the rider's weight, and weight shifts with the chair's
// own acceleration as well as with intent: speeding up leaves the upper body
// behind (reads as "slow down"), slowing throws it forward (reads as "go"), and
// the chair and the body then push each other back and forth about twice a
// second. Logged: the lean rocked 0.27" forward-back and 0.34" sideways about
// every 0.6 s, and the asked forward speed swung by 21 RPM while the wheels
// moved 2.6.
//  - LEAN_FILTER_TAU 0.06 s: a low-pass on the lean's speed and turn commands.
//    It takes about a third off a 0.6 s rocking and costs 0.06 s of delay. More
//    filter is smoother and less "one to one"; it is a live setting, to find the
//    balance on the chair.
//  - Launch compensation (default 0 = off): like the braking lean compensation
//    but for speeding up: the centre of pressure is moved FORWARD by this many
//    inches per m/s^2 of measured acceleration, to cancel the body being left
//    behind. Too much feeds itself (speeding up reads as "go faster"), so raise
//    it from 0.1 in small steps. LAUNCH_COMP_MAX_ACCEL caps what it acts on.
// Reverse curve (SD log LEAN0022, 2026-12-08 21:07-21:13). Mason: backing up is
// delayed and slow. Traced at 50 Hz, the chair did what it was asked; it was
// asked for very little. Stopped and leaning back, his command read -0.05 to
// -0.13, 7 to 20 RPM backward. He sits against a backrest, so his weight moves
// back about a third of the back reach at most, and the forward curve (a square
// law, right for the long forward lean) turns a third into a ninth. Pulled by
// hand the same evening the team showed what they want: 0.5 m/s backward within
// 0.02-0.4 s of stopping and 0.8-1.7 m/s at the top.
// So below neutral the curve's exponent is this, not the forward one. 1.2: the
// leans he made (a quarter to a third of the reach) ask for 0.19-0.27 of full,
// 0.9-1.3 m/s, where they asked 0.05-0.13. 1.0 would be a straight line; a
// little curve keeps the first tenth of the lean gentle (0.1 -> 0.06). The
// standstill hold (10%) still covers body movement at rest. Not ridden.
// Option A check (2026-12-09, replay of the forward command from the seat in the
// SD logs, docs/tuning-options/option-a/command_replay.py, which matches the
// logged command to a median 0.0001): in 22 reversals from a 0.8-2.7 m/s roll the
// command first asked 16 RPM backward 1.35 s after the forward lean was let go;
// with 1.2 it would have been 0.63 s, and backing up from rest gets past the
// standstill hold sooner. Cost: the braking compensation alone (rider not behind
// the dead zone) makes a back ask over 5 RPM 9.4 times a minute rolling, against
// 4.5 (4.1 against 2.6 in turns). Kept; the fallback is in the plan. 2.0 = off
// (rung 0): the code below only uses this exponent when it is under the curve's.
constexpr float LEAN_REVERSE_EXPONENT = OPTION_A_OFF || OPTION_A_RUNG >= 1 ? 1.2f : 2.0f;
// Forward command in a far side lean (ride of 21:01-21:05 on 2026-12-08, SD log,
// build a69129e3). In slow hard turns the wheels still jolted (86 a minute), and
// 70% of those jolts had no guard on the wheel at all: the FORWARD command was
// jumping while the rider held a full side lean. Logged at 50 Hz with turn at 1.0:
// forward command 0.04, 0.92, 1.0, 0.0, 0.64, 0.03 in 0.8 s, and the wheel targets
// with it (68, 117, 50, 117, 69 RPM). No rider moves like that. Far over to one
// side the forward reading is at its weakest, and every wheel jolt comes back
// through the seat and the lean compensation as a forward or back lean, which
// asks for the next jolt.
// So the forward command is smoothed in proportion to how far over he is:
//  - START 0.6 of a full side lean: nothing below it, so straight riding and
//    ordinary turns are untouched, bit for bit.
//  - FULL 0.9: the whole smoothing from here.
//  - TAU 0.15 s at full: a jump lasting 60 ms moves the command by a third of
//    its size. The cost is that creeping forward or back in the middle of a
//    hard pivot answers 0.15 s later.
// First values, not ridden.
// Option A check (2026-12-09, docs/tuning-options/option-a/whatifs.py over the SD
// logs of 2026-12-08): with |turn| at 0.6 or more the logged forward command
// jumped by more than 0.1 in one 21 ms row 296 times a minute; through this filter
// 22. Kept. 0 = off (rung 0): the filter then passes the command through.
constexpr float LEAN_SIDE_FORWARD_START = 0.6f;
constexpr float LEAN_SIDE_FORWARD_FULL = 0.9f;
constexpr float LEAN_SIDE_FORWARD_TAU_S = OPTION_A_OFF || OPTION_A_RUNG >= 1 ? 0.15f : 0.0f;
// Rider intent estimator (src/lean_intent.h, docs/tuning-options/OPTION-D-intent.md,
// 2026-12-08 overnight study). OFF by default, and off the chair runs exactly the
// code it ran before. ON, it replaces, for the corner layout only: the braking,
// launch and turn lean compensation shifts (their settings are ignored, the
// DBG BLC line still logs), the reverse curve above, the far-side-lean forward
// smoothing above, and the standstill hold in main.cpp (setting 134 is ignored;
// the estimator's own gate uses the same 10%). One flash, one change. Not ridden.
// Chosen in src/options.h (options::D_INTENT).
constexpr bool LEAN_INTENT_ESTIMATOR = options::D_INTENT;
constexpr float LEAN_FILTER_TAU_S = 0.0f; // off: 0.06 made the rocking bigger (0.34 -> 0.80 in, ride of 20:57)
constexpr float LAUNCH_COMP_DEFAULT = 0.2f; // in per m/s^2: 0.2 ridden from 21:32 on 12/02 with no surge (the ride Mason liked) and all of 2026-12-05; 0.3 from 21:52 on 12/02 never had a clean ride
// Defaults of two saved settings, as the chair stood at the end of 2026-12-02
// (E16), so that a fresh Teensy or a "restore defaults" gives the same chair:
//  - Braking lean compensation 0.1 in per m/s^2. 0.3 braked the chair to a stop
//    by itself on side-to-side swings (slowing reads as a back lean, which slows
//    it more; 47 times in the 22:17 ride). 0.1 was set at 22:27 and has had no
//    clean ride yet.
//  - Forward smoothing near standstill ("Low-speed time constant", NORMAL
//    profile) 0.07 s. 0.03 was the old default, 0.15 the ride Mason liked at
//    21:42, 0.3 "took forever to go forward"; 0.07 from 21:58 on.
constexpr float BRAKE_LEAN_COMP_DEFAULT = 0.2f; // 0.2 ridden all of 2026-12-05 (0.1 was never ridden)
constexpr float LEAN_FORWARD_LOW_TAU_DEFAULT_S = 0.15f; // 0.15: the ride Mason liked, and all of 2026-12-05
// Forward smoothing near standstill that the saved-settings seed in main.cpp puts
// on the chair at each rung (Option A, 2026-12-09). The 0.08 s that the build of
// 2026-12-08 21:00 meant to set never reached a ride: replayed against the SD logs
// the smoother on every ridden build fits 0.15 s (kd 0.5), because the seed was
// changed in RAM and the save that followed skipped it (Persistence::save writes
// only when marked dirty). 0.08 s: a 20 RPM ask leaves the VESC dead band (5.2
// RPM) at 0.07 s and reaches 16 RPM (0.5 m/s) at 0.23 s, against 0.08 and 0.385 s
// at 0.15 (whatifs.py). 0.07 was ridden on 2026-12-02; 0.3 "took forever". Cost:
// forward launches are snappier too.
// (Unused with Option A off: no rung seed runs then.)
constexpr float LEAN_FORWARD_LOW_TAU_RUNG_S = OPTION_A_RUNG >= 3 ? 0.08f : 0.15f;
// The smoother's other two saved values, put back by the same seed so the chair's
// state is known: kd 0.5 and jerk 2500 RPM/s^2, as saved on the old Teensy and
// seeded on 2026-12-05 (the code defaults are 2 and 500). The SD replay agrees: kd
// 0.5 fits the rides, kd 2 with 0.15 does not.
constexpr float LEAN_FORWARD_KD_SAVED = 0.5f;
constexpr float LEAN_FORWARD_JERK_SAVED = 2500.0f;
constexpr float LAUNCH_COMP_MAX_ACCEL = 4.0f;    // m/s^2, like brakecomp::MaxBelievedDecel
constexpr float LAUNCH_COMP_MAX_SHIFT_IN = 1.0f; // never more than half the forward reach
// Reverse braking lean compensation (brake_lean_comp.h reverseShiftFor; Mason
// 2026-12-09: backing up then stopping lurched him and the motors jumped and
// jittered, his body thrown back read as "keep reversing"). Its gain is the
// "Braking lean compensation" setting (97) times this; no new setting, the
// tuning store is full. 1.0 = the same rider-specific value as forward braking,
// 0 = off (the forward shift is untouched either way). Knob builds scale it.
constexpr float REVERSE_BRAKE_COMP_SCALE = 1.0f;
constexpr float LEAN_PIVOT_RPM = 52.0f;
// How much of the measured rolling speed a turn may keep when the rider is not
// leaning forward (lean_wheel_targets.h). 0.8: the forward command sits a fifth
// under the wheels, so the speed loop brakes gently and the chair loses speed
// through the turn the way a coasting chair does. A first guess.
constexpr float LEAN_COAST_KEEP = 0.8f;
// "Turn carry speed" setting (lean_wheel_targets.h, 2026-12-05): its top value,
// and the half difference (RPM) by which the hold is fully in. 10 RPM is a
// third of the most a side lean asks for at speed.
constexpr float LEAN_CARRY_MAX_FRACTION = 0.95f;
constexpr float LEAN_CARRY_FULL_HALF_RPM = 10.0f;
// "Crawl pivot speed" setting (lean_wheel_targets.h, 2026-12-05): its top value,
// and the rolling speed over which the allowance fades out above it. 17 + 15 =
// 32 RPM is 1.0 m/s, below everything that was tuned at speed.
constexpr float LEAN_PIVOT_HOLD_MAX_RPM = 80.0f;
constexpr float LEAN_PIVOT_HOLD_FADE_RPM = 15.0f;
// Pivot turn (lean_wheel_targets.h, 2026-12-05). First values, not ridden.
//  - FWD: asked forward speed, RPM. 31 = 0.2 of full, just under the 0.23 he
//    held while crawling into a flick; 70 = 0.45 of full, a clear "go forward".
//  - SIDE: fraction of a full spin ask (LEAN_PIVOT_RPM). 0.6-0.85 is a side
//    lean of roughly 70-90% of the reach on the turn curve.
constexpr float LEAN_PIVOT_FWD_FULL_RPM = 31.0f;
constexpr float LEAN_PIVOT_FWD_NONE_RPM = 70.0f;
constexpr float LEAN_PIVOT_SIDE_START = 0.6f;
constexpr float LEAN_PIVOT_SIDE_FULL = 1.0f; // 0.85 while it was a mode; the whole last part of the lean now
// Pivot spin speed and turn rate (2026-12-05 14:02): in a pivot the inside wheel
// was asked for -34 RPM, the command took 0.15 s to get to -16 behind the 120
// RPM/s turn rate limit, and the wheel sat between 0 and -7 RPM for 0.4 s.
// "Not reversing like it should." So a pivot has its own spin speed and its own
// rate limit; both are only reached as the command goes over to a pivot
// (Wheels::pivot), so no other turning sees them. First values, not ridden.
// 70 with Option A off (2026-12-09): 180s on the spot were a touch slow, median
// 206 deg/s; 70 aims at about 230. Rung builds keep 62.
constexpr float LEAN_PIVOT_SPIN_DEFAULT_RPM = OPTION_A_OFF ? 70.0f : 62.0f;
// Pivot drift (lean_wheel_targets.h, 2026-12-05 15:25). First values, not ridden.
//  - OFFSET 0.1 in: where "neither forward nor back" sits, a touch forward of
//    the calibrated neutral, so a neutral 180 backs off slightly, not creeps in.
//  - MAX 25 RPM (0.8 m/s): the most the chair's middle is moved by it.
//  - Gain default 40 RPM per inch: the 0.3 in of back lean seen in a pivot gives
//    -16 RPM, about what the lean command itself asked for and never got.
constexpr float LEAN_PIVOT_DRIFT_OFFSET_IN = 0.5f; // 0.1 until 15:50: see the set point note in lean_wheel_targets.h
constexpr float LEAN_PIVOT_DRIFT_MAX_RPM = 25.0f;
// Forward lean, inches above the set point, over which the carried forward
// speed comes back in a slow far-over turn (lean_wheel_targets.h).
constexpr float LEAN_PIVOT_CARRY_BAND_IN = 0.4f;
constexpr float LEAN_PIVOT_DRIFT_GAIN_DEFAULT = 40.0f;
// Pivot drift gain and pivot lead limit, defaults of settings 131 and 130 (Option
// A, 2026-12-09, SD logs LEAN0019/0024). Spinning on the spot Mason's weight sits
// 0.04 in back of neutral (median of the first 0.6 s; 10-90% -0.18 to +0.27), so
// at 25 RPM/in from the 0.5 in set point the drift asked the chair's middle for
// -13 RPM (0.42 m/s backward); the logged mean target was -14. The lead limit
// then held the wheel that should go FORWARD at that negative middle: in the two
// spins with a negative mean it was sent under 5 RPM against a target over 10
// for 0.16-0.17 s and passed 10 RPM at 0.59-0.64 s, against 0.38 s in a spin with
// a +3 RPM mean. That is the 0.2 s the chair lost at the start of a spin.
//  - DRIFT 10 RPM/in: the same posture asks -5 RPM (0.17 m/s), the drift the
//    team's hand-spun 180s had (0.12-0.26 m in 0.9-1.0 s, LEAN0025).
//  - LEAD 30 RPM (fixes 6, kept): with the smaller drift the forward wheel may
//    start at about +18 RPM at once instead of waiting.
// Rungs 0-1: 25 and 10, as ridden. Option A off: 25 and 30, as on mason-fixes-6
// (fixes 6 raised the lead to 30 and left the drift at 25).
constexpr float PIVOT_DRIFT_GAIN_DEFAULT_RPM_IN = OPTION_A_RUNG >= 2 ? 10.0f : 25.0f;
// 2026-12-09 knob build (charles/knob-lead20): 20 with Option A off. Mason on ce3cc6d8 (lead 30):
// 180s "touchy, hard to control", from a roll "wide or tight, unpredictable", two "threw me".
constexpr float PIVOT_LEAD_LIMIT_DEFAULT_RPM = OPTION_A_OFF ? 20.0f : OPTION_A_RUNG >= 2 ? 30.0f : 10.0f;
constexpr float LEAN_PIVOT_RATE_DEFAULT_RPM_S = 300.0f;
constexpr float LEAN_PIVOT_FADE_RPM = 25.0f;
// Side lean eats the forward reading at low speed (lean_layout.h
// sideForwardSuppression; LeanDriveMode.cpp). Ride 4 of 2026-12-09 (18:52-18:57):
// 180s from standstill to the RIGHT swung wide, LEFT pivoted. Leaning right, Mason
// (upper body only) read ~2.7 in forward of neutral vs 0.2 in left spins; speed
// command 0.041-0.046 vs 0.009-0.027; the asked middle +19 RPM vs +10 at the
// spin start, and balancePivot never holds a wheel below the asked middle, so
// the pivot point moved forward. Per inch of |side| CoP offset past
// SIDE_FWD_SIDE_START_IN this many inches come off the forward offset (never
// below the neutral zone's forward edge; a back lean is untouched): a full side
// lean (~2.25 in, 1.5 past the start) removes ~2.6 in, so the
// side-lean artifact pivots at the centre while a deliberate big forward lean
// still widens the arc. Full below the crawl pivot speed (setting 127), fading
// to nothing at twice it, so rolling carves are unchanged. Symmetric on purpose:
// we don't yet know if the right-side forward reading is the rider or the
// sensors. 0 = off.
constexpr float SIDE_FWD_COUPLING_IN_PER_IN = 1.75f;
// Side lean (inches of CoP x from neutral) below which nothing is suppressed: a
// straight forward lean wanders sideways too (the E9 forward hold in
// tests/native/lean_intent_test.cpp moves x by 0.49 in), and must stay as it is.
constexpr float SIDE_FWD_SIDE_START_IN = 0.75f;
// Per-spin latch of the suppression above (lean_layout.h
// sideForwardSuppressionLatched). Ride 5 of 2026-12-09 (19:15:56-19:16:17): a
// slight forward lean on the right 180 lurched. Mostly NOT the speed fade: at
// under 15 RPM, with the suppression fully on, x swung 3.0 -> 0.35 in within
// 0.2 s while y read 2-3.5 in, the cut fell with x and the speed ask hit 1.0
// six times (19:16:00.8, 02.4, 03.1, 03.8, 12.3, 15.9). The fade did matter in
// spins begun while still rolling 30-68 RPM (19:15:56.6: ask 0.67 at 40 RPM),
// which stay rolling carves and are unchanged. Latched, the chair speed is
// ignored and the held side lean falls no faster than this, so a full lean
// (~2.25 in past the start) lets go over ~0.75 s. Higher = the arc widens
// sooner when the side lean eases. Must be > 0.
constexpr float SIDE_FWD_HOLD_DECAY_IN_PER_S = 3.0f;
// End of a latched 180 (rider, 19:19 and later): two kinds. (A) 180 then hold
// still, body ends slightly forward: the chair must not go (the ride 5 lurch,
// e.g. 19:16:15.84-15.94: x 1.94 -> 0.35 in at y 3.3 in, ask 0.10 -> 1.0).
// (B) 180 into a sprint: must go at once. Forward reach is 1.48 in, the latched
// cut up to ~2.6 in, so releasing it slowly would kill sprints. When the side
// lean returns, only min(CAP, the cut then) is kept, ramping to 0 over
// RELEASE_S; a forward reading under it is soaked up, one of 2 x CAP or more
// passes untouched (lean_layout.h sideForwardResidualCut). Spin exits 19:15-
// 19:21, CoP y from neutral in the first second: holds median 0.1-0.9 in,
// sprints 1.6-3.0 in, so CAP 0.9 sits between (a sprint at 1.8 in passes whole).
constexpr float SIDE_FWD_RELEASE_CAP_IN = 0.9f;
constexpr float SIDE_FWD_RELEASE_S = 0.4f;
// Pivot lead limit without edges (lean_wheel_targets.h balancePivot, 2026-12-08).
//  - BALANCE_FADE 10 RPM: the smaller of the two opposite wheel targets at which
//    the lead limit is fully on. A real 180 asks 50-60 RPM each way, so it is
//    fully on there within the first tenth of the lean; a slow turn whose inside
//    wheel hovers within a few RPM of zero barely feels it.
//  - AHEAD_BAND 10 RPM: the difference in how far ahead the two wheels are over
//    which the hold moves from one to the other.
// First values, not ridden.
constexpr float LEAN_PIVOT_BALANCE_FADE_RPM = 10.0f;
constexpr float LEAN_PIVOT_AHEAD_BAND_RPM = 10.0f;
//  - 2026-12-02 21:42 ride: in rolling turns the inside wheel was asked for 0 RPM
//    and rolled at about 15, because 0.5 A/RPM x 15 RPM is only 7.5 A against a
//    chair that is being driven round by the outside wheel; the rider got about
//    80% of the turn asked. The gain is now the live "Wheel hold brake gain"
//    setting. 1.0 A/RPM (15 A at that gap) was ridden at 22:03-22:11 together
//    with a wider side reach and felt "objectively worse, losing control"; it
//    went back to 0.5 at 22:16 and stayed there. 1.0 has not been ridden on its
//    own (experiments/README.md E16), so the default is 0.5, where the session
//    ended.
constexpr float STOP_GUARD_BRAKE_A_PER_RPM = 0.5f;
constexpr float STOP_GUARD_BRAKE_A_PER_RPM_DEFAULT = 0.75f; // 0.75 since 2026-12-05 14:40 (Charles), ridden for the rest of that session
constexpr float STOP_GUARD_BRAKE_MAX_A = 24.0f;
constexpr float STOP_GUARD_RELEASE_RPM = 11.0f;
// Reverse brake (Mason, game of 2026-12-08: "I start leaning back, it's very
// delayed"; 180s the same). A rolling wheel the rider asks to go the OTHER way is
// held by the guard and braked by current in proportion to how far it is from the
// ask. That current fades as the wheel slows, exactly where it has to get under
// RELEASE before it may reverse: in the 180 of 18:21:26 the inside wheel sat at
// 13-14 RPM for 0.4 s on about 15 A. In 30 forward-to-back leans in the game the
// chair took 0.7 s to back up from rest, 1.5 s from a slow roll. So a wheel asked
// to reverse now gets this much brake current flat, not a share of it, when BOTH
// wheels are asked the same way (backing up). Not inside a pivot: there the lead
// limit was grabbing and releasing the wheels, and a flat 24 A would hit harder. 24 A is the
// hold brake's own ceiling and the VESCs' braking limit, nothing new. 0 = as
// before. Not ridden when written.
constexpr float REVERSE_BRAKE_DEFAULT_A = 24.0f;
// The reverse ask (fraction of full speed, backward) at which a rolling chair
// gets the whole reverse brake; less ask, less brake (main.cpp setMotorPower).
// 0.15 is a clear lean back, 23 RPM of ask. Not ridden when written.
constexpr float REVERSE_BRAKE_FULL_ASK = 0.15f;
// Standstill hold (Mason, same game: lining up a shot, "my chair's going like
// this"). Stopped, the chair needs a deliberate ask to move off: the larger wheel
// target must reach this fraction of full speed. Under it the targets are zero.
// Moving, nothing changes. From the game's Bluetooth log: of 61 asks from rest
// that went nowhere (wheels under 20 RPM), 34 peaked under 0.10; of 37 real
// starts none did (their smallest tenth peaked at 0.22). 0 = off.
//  - STILL 3 RPM (0.1 m/s) on both wheels for HOLD 300 ms counts as stopped.
// Option A (2026-12-09): a spin from rest needs a quarter turn of 0.30 (a side lean
// of about 45% of the reach) before a wheel is asked for 0.10, and the hold cost
// 0.08-0.38 s at the start of each clean spin in the SD logs; backing up from rest
// it waited 0.5 s once while the back lean hovered at -0.05..-0.07. Rung 4 tries
// 0.06 (turn 0.18, a third of the reach): no real start of 22 is blocked at either
// value, and of 65 asks from rest that went nowhere 0.10 holds back 43 and 0.06
// holds back 40 (34 with the reverse curve at 1.2). Rungs 0-3 keep 0.10.
constexpr float STANDSTILL_BREAKAWAY_DEFAULT = OPTION_A_RUNG >= 4 ? 0.06f : 0.10f;
constexpr float STANDSTILL_STILL_RPM = 3.0f;
constexpr uint32_t STANDSTILL_HOLD_MS = 300;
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
//    It limits a PERSON's set (RaiseLimitedField::update, over Bluetooth). The
//    power-on climb to the baseline never goes through it: the setting simply
//    starts at the baseline, and the controller sends that once both VESCs are read.
// Charles 2026-12-01 (live testing): sensor-fault checks (sensor at ADC rail,
// centre-of-pressure jump with a dead channel) only LOG while testing; they don't
// disarm. The team rides with a hand on the e-stop. Each would-be disarm logs
// "DBG EVT <ms> would-disarm why=<rail|cop-jump> raw=..." (at most 1 per second
// per reason). Set false to make them disarm again.
constexpr bool SENSOR_FAULTS_LOG_ONLY = true;

constexpr float REGEN_LIMIT_DEFAULT_A = 3.0f;
constexpr float REGEN_LIMIT_MAX_A = 10.0f;
constexpr float REGEN_LIMIT_MAX_RAISE_A = 2.5f;
// BASELINE 7.5 A per side (15 A total into the pack): the value the setting
// STARTS at, at every power-on and after Revert / Defaults / a profile change.
// main.cpp (updateRegen) sends it to the VESCs as soon as both have been read
// back, in ANY mode (armed, LEAN, REMOTE included; 2026-12-15, below), and it is
// as far as the limit climbs back after a soft fall-back (regen_limit.h).
//  - 2026-12-15 (Charles): "always 7.5 A unless a designed mechanism makes it
//    fall back". Until then the climb to the baseline waited for DISARM, so a
//    rider who armed in the first seconds rode at 3 A (the 12/08 game: 16 min,
//    "braking seems really slow"), and a 20 s power-on hold ignored LEAN/REMOTE
//    presses to stop that. Both are gone. What still holds a raise back: a VESC
//    not talking or not yet read (never raise blind; the frame also carries
//    l_in_current_max as read), a read-back outstanding, a Bluetooth VESC write
//    running (it stores the live mcconf), and, ABOVE the baseline only, not
//    being in DISARM (the trip test to 10 A is done standing).
//  - 2026-12-01 (Charles/Mason, court, experiments E15): 8.5 A per side, the
//    limit the team settled on that night, together with the -24 A motor limit
//    and s_pid_kp 0.006 that were stored on the VESCs. With regen left at 3 A
//    the -24 A motor limit makes the motor current surge to -28..-33 A in a hard
//    stop, and one set of stops was ridden that way by accident after a restart.
//    That is why the setting starts above the 3 A fall-back at all.
//  - 2026-12-08: the team moved the baseline to 7.5 A per side (15 A total into
//    the pack). Every ride up to and including 2026-12-05 was at 8.5 A.
//    For scale, on the cold pack of 2026-12-05 (below): the stop that pushed
//    17.0 A lifted the bus 1.6 V (0.094 ohm) and tripped the 1.5 V RISE rule;
//    15 A through 0.094 ohm is 1.4 V, just under it. The other trip that day
//    was 1.6 V at 12.7 A (0.126 ohm); 15 A through that is 1.9 V and still trips.
//  - DEFAULT 3 A is still what the chair falls back to on a suspected battery
//    trip, a silent VESC or a read-back mismatch, and it then stays at 3 A until
//    the next power-on or someone raises it (a person's raise up to the baseline
//    now goes in any mode, like the power-on one). The soft fall-back's own
//    recovery climb is unchanged: DISARM only.
//  - Only tested on a mid-charge pack, and at 8.5 A: 17.0 A total into the pack,
//    54.5 V peak from 53.3 V at rest. A freshly charged pack has less room under
//    the VESCs' 57 V limit, and the protection board's trip current is still
//    unknown.
//  - Both VESCs hold -8.5 A in their own flash (stored by a Bluetooth settings
//    write made while the chair held 8.5 A; in every snapshot from 2026-12-02
//    19:34 on), so each VESC powers up at 8.5 A, above the baseline. The Teensy
//    reads that and sends 7.5 A in the same loop, armed or not: main.cpp builds
//    the controller at the baseline (2026-12-15), so there is no dip to 3 A on
//    the way (the "main start" tests in tests/native/regen_limit_test.cpp). A
//    VESC holding less (the old -3 A) is raised to 7.5 A once both VESCs are
//    read. A VESC the Teensy cannot read stays at what it stored, and the other
//    one is lowered to 7.5 A if it holds more, but not raised, until it can.
//  - A Bluetooth VESC settings write stores the whole live motor config of the
//    one VESC it is sent to, so from this build on it stores -7.5 A there (or
//    the lower limit in force after a fall-back). That is intended: the write
//    gate (main.cpp vescPatchGate) only refuses limits ABOVE the baseline, so a
//    VESC still at its stored 8.5 A blocks writes until the Teensy has lowered it.
constexpr float REGEN_LIMIT_BASELINE_A = 7.5f;
static_assert(REGEN_LIMIT_DEFAULT_A <= REGEN_LIMIT_BASELINE_A && REGEN_LIMIT_BASELINE_A <= REGEN_LIMIT_MAX_A,
              "the baseline must be a value the setting accepts");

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
// Soft fall-back and recovery (regen_limit.h; Charles, court 2026-12-05, E17).
// A pack left overnight in a cold shop showed 0.09-0.12 ohm against 0.065 on
// 12/02, so 12.7 A and 17.0 A of regen lifted the bus 1.6 V and tripped the RISE
// rule twice with the pack still taking the charge. At the 3 A fall-back every
// hard stop then chattered (41 wheel-speed jumps in 15 min; none at 8.5 A).
//  - SOFT_FLOOR 5.5 A per side: a rise trip above this lowers the limit to what
//    the measured resistance allows, never under this. 2026-12-01 showed the
//    chatter at 3 A and not at 5 A. A rise trip AT the floor goes to 3 A.
//  - RISE_TARGET 1.2 V: the rise the lowered limit is sized for, 0.3 V under the
//    trip, so the next hard stop does not trip again.
//  - EST_MIN 6 A summed: a regen stretch must reach this to count as a
//    resistance measurement.
//  - RECOVER 10 s: the least time between a soft fall-back (or a recovery step)
//    and the next step back up. Steps are at most MAX_RAISE, only in DISARM.
constexpr float REGEN_SOFT_FLOOR_A = 5.5f;
constexpr float REGEN_RISE_TARGET_V = 1.2f;
constexpr float REGEN_EST_MIN_A = 6.0f;
constexpr uint32_t REGEN_RECOVER_MS = 10000;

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
