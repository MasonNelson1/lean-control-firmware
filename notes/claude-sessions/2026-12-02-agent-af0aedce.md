# Untitled session

Claude Code session `af0aedce`, started 2026-12-02T02:48:01.583Z, branch `charles/fast-tests`. Subagent of session `bd780485`. Tool calls are shown as one-liners; tool output, thinking and system messages are left out.

**User**:
Fix a false positive in the LEAN wheelchair's regen-trip detector. You're in a git worktree; run `git checkout -B charles/regen-trip-fix charles/dev-setup` first (dev-setup is at d051d3c or later), then commit there. Never upload firmware.

File: wheelchair-firmware/src/regen_limit.h, class `TripDetector`, constants in src/drive_constants.h (REGEN_TRIP_*), tests in tests/native/regen_limit_test.cpp.

What happened on the chair (2026-12-01 19:46:42, regen limit at the default 3 A): during a hard maneuver the rider drew a lot of current, and the bus sagged to 49.1 V (discharge sag, battery current positive). It recovered toward 51.8 V while the battery current was only −0.8 A (barely regenerating). The detector logged `regen-trip why=rise vin=51.8 iin=-0.8 vmin2s=49.1`. That's wrong: recovery from a discharge sag isn't a protection trip. A real trip means the pack stops accepting charge **while we're pushing meaningful regen current into it**, so the bus rises above the voltage the pack itself was holding.

Fix it so that:
1. The **reference voltage** the rise is measured against excludes discharge sag. For example, build the 2 s window minimum only from samples where the summed battery current is near zero or negative (≤ ~+1 A), or use a slow "rest voltage" estimate updated only at low current. Choose the simplest robust one and explain it.
2. A `rise` trip also requires **meaningful regen at that moment**: summed battery current ≤ about −2 A (a constant with a reason), or the limit to be raised above the default. Use your judgement, but a trip at the 3 A default with < 1 A of regen must not fire.
3. `Fault` (an over-voltage fault) and `Over` (bus > REGEN_TRIP_MAX_VIN) behave as before.
4. Add native tests that reproduce the 19:46:42 case (sag to 49.1 V under discharge, recovery to 51.8 V with −0.8 A: no trip) and keep all existing trip tests passing (a real rise under −10 A regen must still trip).

Build with `cd wheelchair-firmware; pio run`. Test with `wsl -e bash -c 'source ~/.nvm/nvm.sh && cd <your worktree as /mnt/c/...>/wheelchair-firmware && ./run-tests.sh native'`. Commit with a clear message ending in a blank line plus "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>". Report: the branch and commit, what you changed, the new constants and the test results.

**Claude**:
> `Bash` Create fix branch from dev-setup
> `Bash` Read regen_limit.h and constants
> `Bash` Read tests and usages
> `Bash` Read constants block and other references
> `Bash` Check feed of vin/iin and docs
> `Bash` Read regen inputs in main.cpp
> `Bash` Update trip constants and their rationale
> `Bash` Show constants diff
> `Bash` Restore dropped comment lines
> `Bash` Reword rest threshold comment
Now the detector.
> `Bash` Rework TripDetector reference and regen gate
> `Bash` Add tests and run native suite
The assertion was wrong, not the code: by 6000 ms the 52.0 V samples have aged out and 51.8 V at rest is the correct reference. I'll check instead that the reference never drops to the sag.
> `Bash` Fix assertion and rerun native tests
> `Bash` Update vmin2s doc and build firmware
> `Bash` Rewrap docstring, update doc, run tools tests
> `Bash` Commit the fix
The false trip from 19:46:42 is fixed and committed. The firmware builds, all 36 regen tests pass, and nothing was uploaded.

**Branch / commit:** `charles/regen-trip-fix` at `86818a8`, branched from `charles/dev-setup` at `d051d3c`.

**What changed in `TripDetector`** (`wheelchair-firmware/src/regen_limit.h`):
1. **Reference voltage (`vmin2s`):** it's still the lowest bus voltage over the last 2 s, but now only from samples where the summed battery current is +1 A or less. Samples within 300 ms of the last draw above +1 A are also left out, because the 5 Hz voltage reading can lag the current. Without that, a voltage sample still showing the sag could pair with braking current and fake a rise. If a long discharge leaves no usable sample in the window, the last reference is held. Discharge only lowers the pack's own voltage, so the held value can only make a rise look smaller, never invent one. I picked this over a slow "rest voltage" estimate because it's the same 2 s window with one extra filter, and the name `vmin2s` still means what it says.
2. **Regen gate:** a rise trip now needs at least 2 A of summed regen within the last 300 ms (it was 0.5 A). I made it a fixed threshold that doesn't move with the limit. When the pack refuses charge, the VESCs still report the regen they're pushing, up to 6 A summed at the 3 A default and more when raised. So raising the limit only makes real trips show more current. The 56.5 V check and the VESC over-voltage fault still catch anything this misses.
3. **`Fault` and `Over`:** unchanged.

**Constants** (`wheelchair-firmware/src/drive_constants.h`, reasons written in the comment block there):
- `REGEN_TRIP_REGEN_A`: −0.5 → **−2.0 A** (both VESCs summed)
- New `REGEN_TRIP_REST_MAX_A` = **+1.0 A**: samples at or below this count toward the reference. It sits above idle draw and sensor noise, and the voltage drop at 1 A is a few tens of mV.
- The 300 ms hold-off reuses the existing `REGEN_TRIP_RECENT_MS`.

**New tests** (`wheelchair-firmware/tests/native/regen_limit_test.cpp`):
- **The 19:46:42 case:** 52.0 V parked, 49.1 V at +40 A, then 51.8 V at −0.8 A. No trip, and the reference never drops to 49.1. The old code trips on this.
- **Same case starting straight from boot:** no reference exists yet, so no trip.
- **Sag, then hard braking at −6 A** while the voltage reading still shows 49.1 V for 200 ms, recovering to 52.6 V: no trip.
- **The −2 A gate:** a 2 V rise at −1.5 A doesn't trip; at −2.5 A it does.
- **A real trip right after a sag** (rest 53.0 V, sag 50.0 V, regen at −10 A, jump to 55.5 V): trips, measured against 53.0 V.
- **`Fault` and `Over`** still trip with no regen and no reference.

**Results:**
- Native tests: everything passes; regen_limit is 36/36 (30 before plus 6 new), including all the old trip tests such as the jump at −8 A and the controller's rise trip at −10 A.
- Laptop tools tests: 56 pass.
- `pio run`: SUCCESS.

I also updated the description of `vmin2s` in `wheelchair-firmware/tools/chair_sql.py` and `wheelchair-firmware/building-with-charles.md`. It now reads "bus minimum over the last 2 s at rest or in regen", so anyone reading DBG BATT logs knows it no longer follows the sag.
