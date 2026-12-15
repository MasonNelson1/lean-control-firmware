---
name: lean-auto-tune-routine
description: "Caleb's auto-tune idea = Option E, built 2026-12-09, on main since 12/11, with the Pit Wall Tune panel; never ridden; scorer unvalidated, so Propose mode first"
metadata:
  node_type: memory
  type: project
  originSessionId: b054215c-7d0c-497f-a922-c29571fd59ca
  modified: 2026-12-09T21:11:06.063Z
---

Caleb (teammate) proposed on 2026-12-09: one isolating move per lean-comp constant, the rider repeats it, and the chair tunes the gain until the oscillation stops, then saves a per-rider profile. Charles asked Claude to explore it and to brief a future Claude "when we are ready".

Built on 12/09 at Charles's request ("build it as an option to try ... make sure the next AI thread is ready"). It is on `main` since 2026-12-11 (options-integrated and its worktrees are gone). Doc: `docs/AUTO-TUNE-ROUTINE.md` (design, what was built, real-data check, "How to use the Tune panel"). Code: `tools/autotune/`, the Pit Wall Tune panel, `tools/lean_comp_fit.py`. Firmware: Option D's body constants are live settings 135-139 (RAM only, outside the tuning store, which is at 116 of 120 bytes), and there's a `DBG SET` settings-in-force line. Probe scripts: `tools/autotune_probe/`.

State: never ridden. The scorer did NOT rank the 12/05 free-riding turn windows the way Mason felt them, so Propose mode is the first step. Auto mode only after the scorer tells a bad value from a good one on deliberate reps. The REMOTE sit-still run is built behind heavy guards but never tried: a dropped link stops the chair hard, and its speed and acceleration limits are enforced only on the laptop. First try is wheels off the ground with an empty seat.

Key findings:
- The held lean makes intent constant. That fixes the identifiability wall the 12/08 study hit (`charles/auto-lean-comp`).
- A wobble-only loss picks runaway.
- Step between reps, not continuously.
- Mason's 0.2/0.2/0.235 are a sanity band, not truth.
- The twin is steadiest at turn and launch comp 0, which contradicts the court. Don't use the twin to validate the tuner until its rider (which has no active reaction) reproduces the court.

**Why:** a future thread may get "let's build Caleb's auto-tune".
**How to apply:** on chair day, follow "How to use the Tune panel" in the doc. Offline, the open job is the twin rider fix (build order step 0). Related: [[lean-end-user-parker]], [[lean-one-change-per-test]], [[lean-pitwall]].
