# Untitled session

Claude Code session `acfdf0ea`, started 2026-12-10T02:49:39.893Z, branch `main`. Subagent of session `9f0b75d0`. Tool calls are shown as one-liners; tool output, thinking and system messages are left out.

**User**:
Live LEAN wheelchair session, the team is waiting and losing patience: aim for 12-15 minutes, small focused diff, tested. Work ONLY in `<worktree>\wheelchair-firmware` (branch `charles/bt-ride-log`, head 31c9808 = build cac3fdf7 on the chair now). Don't flash. Commit (end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`), `pio run`, report the stamp (src/build_stamp.h), run `python -X utf8 tools\run_tests.py native` (29/29 pass now).

Problem: 180 into a sprint is "way too slow". The lean ask is NOT the problem (it hits 1.0 within 0-100 ms of the turn ending). The delay is between the targets and the wheel commands (columns leftSmoothedRPM/rightSmoothedRPM = "cmd"). Trace from ride 7, exit at 19:47:41.33 (data `<repo>\wheelchair-firmware\logs\live\current.csv`, columns host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,leftSmoothedRPM,rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,...), right spin then sprint:
  +100 ms ask 1.00 | tgt 116.5 114.2 | cmd 38.6 -44.5 | act 50.5 -56.3
  +250 ms        | tgt 116.5 116.2 | cmd 38.2  -9.0 | act 42.1 -26.4
  +400 ms        | tgt 116.5 112.8 | cmd 37.9  -8.0 | act 32.6 -13.8   (stop guard holds inner at -8)
  +450 ms        | cmd 41.8 34.3
  +800 ms        | cmd 78.8 79.2 | act 42.8 22.1
  +1600 ms       | cmd 107.8 104.3 | act 87.3 92.2
Observations: (1) the OUTER (forward-moving) wheel's command is frozen at ~38 for 300-350 ms while the inner wheel unwinds toward zero, even though its target is 116: looks like the smoother/accel limit acts on the mean (forward) and difference (turn) channels, so a rising mean plus a collapsing difference leaves the outer wheel flat. (2) the inner wheel's command is held at -8 by the stop guard until its measured speed crosses (~150-250 ms). (3) then both ramp together at roughly 100 RPM/s. Other exits: 19:47:31.40 and 19:47:34.00 (same pattern, and there the rider gave up the lean after ~300 ms because nothing happened).

Find the exact code path (LeanDriveMode.cpp, lean_wheel_targets.h, main.cpp setMotorPower / smoothing / accel limiting / jerk limit / stop guard; constants in drive_constants.h; speed knob 3 now has full accel 3.7 m/s^2 = MAX_ACCEL, drive_knobs.h). Then fix (1) so that when the turn ends into a forward ask, the forward-moving wheel keeps accelerating toward its target immediately at the accel limit (e.g., slew each wheel from its own current command toward its own target, or initialise the forward channel from the outer wheel, whichever fits the code with least risk), while the inner wheel reverses as fast as the stop guard allows. Do NOT remove or weaken the stop guard (it prevents VESC ABS_OVER_CURRENT trips seen 11/22) and do not raise MAX_ACCEL or currents. Scope it so straight-line launches/stops, pivots, carves and back-ups behave exactly as now (only the spin-exit-into-forward transition changes); explain how you ensured that. Add a native test reproducing the frozen outer wheel (spin at +58/-83 targets with commands settled, then targets jump to 116/116: outer command must rise every tick from the first tick). Report in under 150 words: root cause (file:line), the change, tests, stamp, expected time-to-60-RPM improvement.

**Claude**:
> `Bash` Check branch and grep smoothing code
> `Read` <worktree>\wheelchair-firmware\src\main.cpp
> `Bash` Locate smoother definitions and tests
> `Bash` Read turn brake hold and turn smoother
> `Bash` Read smoother and balancePivot
> `Bash` Check options, stop guard, test runner
> `Bash` Inspect test runner and main includes
> `Write` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Edit` <worktree>\wheelchair-firmware\src\rpm_setpoint_pid.h
> `Edit` <worktree>\wheelchair-firmware\src\lean_wheel_targets.h
> `Edit` <worktree>\wheelchair-firmware\src\main.cpp
> `Edit` <worktree>\wheelchair-firmware\src\main.cpp
> `Edit` <worktree>\wheelchair-firmware\src\main.cpp
> `Edit` <worktree>\wheelchair-firmware\src\main.cpp
> `Bash` Gather tuning values for test
> `Bash` Check test includes and loop period
> `Write` <worktree>\wheelchair-firmware\tests\native\spin_exit_test.cpp
> `Edit` <worktree>\wheelchair-firmware\tools\run_tests.py
> `Bash` Find shell test runner entry
> `Bash` Sync shell runner and run native tests
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Bash` Run native tests
> `Bash` Commit, build firmware, show stamp
> `Bash` Confirm clean tree and branch
I've fixed the frozen outer wheel on spin exit, committed it as `e0d799e` on `charles/bt-ride-log`, and built it: stamp `0xdde05d1f`. Not flashed. Native tests pass, 30/30. I skipped the DBG SLIP telemetry add-on as you asked.

**Root cause:** `src/main.cpp:349-363` (line numbers before the edit). The forward smoother raised the mean at the accel limit while the turn smoother cut the half-difference at its own rate, so forward + turn stayed flat. The mean clamp (measured mean + 50, near 0 mid-spin) then held it.

**Change:** new `src/spin_exit.h`. It fires only on the tick a real spin (both commands, and the backward wheel's measured speed, past ±15 RPM) meets a both-wheels-forward ask:
- The forward smoothers restart from the outer wheel's command and the turn from zero.
- Until the wheels catch up, each wheel is clamped to its own measured ±50.
- The backward wheel gets the stop guard's −8 floor at once. That makes the guard and hold brake engage about 150 ms sooner than today (same −8 floor and hold-brake formula, now acting on it earlier). Guard code, MAX_ACCEL and current settings are unchanged.

**Tests:** `tests/native/spin_exit_test.cpp` covers your +58/−83 → 116/116 case. The outer command rises every tick from the first, and the old path still shows the freeze. Straight runs, carves, pivots, back-ups, exits into reverse or a stop, and zero-crossing slow turns give identical commands with and without the fix. All of this is in simulation; it hasn't been ridden.

**Expected (estimate):** the outer command should reach 60 RPM about 400 ms sooner (about +0.2 s after the exit instead of +0.6 s).
> `Bash` Inspect CSV format and SLIP lines
> `Bash` Analyze spin exits ride 7 vs ride 8
> `Bash` Trace one ride 8 spin exit
> `Bash` Check repo state and constants area
Now add the tether to spin_exit.h.
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Edit` <worktree>\wheelchair-firmware\src\drive_constants.h
> `Edit` <worktree>\wheelchair-firmware\src\main.cpp
> `Bash` Update test and run native suite
> `Bash` Trace plant exit with tether
> `Bash` Find built test binary
> `Bash` Locate test output directory
> `Bash` Run plant trace
> `Bash` Show tethered plant trace
> `Bash` Sweep tether decay in plant
> `Bash` Read hold and reverse brake logic
> `Bash` Read brake setting defaults
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Edit` <worktree>\wheelchair-firmware\src\drive_constants.h
> `Bash` Fix test expectations and rerun
> `Edit` <worktree>\wheelchair-firmware\src\spin_exit.h
> `Bash` Test, commit, build, show stamp
I've committed a fix for the rotation overshoot as `1dd4d17` on `charles/bt-ride-log` (built on 310a6a5), stamp `0x856fee25`. Not flashed, and the under-10° target probably isn't reachable. Native tests pass, 30/30.

| Ride | Overshoot after exit (median) | Time to 60 RPM, mean measured |
|---|---|---|
| 7 (old) | ~25° (range 10–43°) | 1050–1150 ms |
| 8 (dde05d1f) | ~60° (range 13–220°) | 700–1000 ms |

**Cause:** my first fix sent the inner wheel the guard's −8 floor itself, so only a weak hold brake (~9 A) acted on it. The accelerating outer wheel dragged it backward at −16 to −23 RPM for 400 ms while the chair kept turning.

**Fix, scoped to the spin exit:**
- **Inner brake:** the inner wheel is now asked for +8 instead. The stop guard still sends −8, and the existing Reverse brake (setting 133, 24 A, built for "the inside wheel of a 180") brakes it.
- **Yaw tether:** the outer wheel can't lead the inner wheel's measured speed by more than a limit. It starts at the difference at the exit and shrinks at `SPIN_EXIT_YAW_DECAY_RPM_S` = 400 RPM/s (0 = off). Higher means less overshoot but a slower sprint.

**Before/after:** my host simulation doesn't model the Reverse brake, so the real result is unknown until a ride. The tether alone took 58° to 47° there, and still reached 60 RPM 190 ms sooner than the old path (530 vs 720 ms). From ~200°/s at the exit, I expect about 15–25° at best, not under 10°.
