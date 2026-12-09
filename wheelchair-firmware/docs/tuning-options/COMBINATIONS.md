# Riding the options in combination

Branch `charles/options-integrated` (from `charles/mason-fixes-6`), 2026-12-09. It merges
`charles/option-a-refine`, `-b-torque`, `-c-yaw`, `-d-intent`, `charles/lean-replay`,
`charles/session-writeup-1208` and `charles/chair-twin` (up to 9fcff6f). Nothing here has
been flashed or ridden.

## Pick a build: one line, one flash

Everything is chosen in the box at the top of `src/options.h`:

```cpp
constexpr int A_RUNG = -1;       // Option A ladder: -1 off, 0-4 a rung, 3 = A's pick
constexpr bool B_TORQUE = false; // Option B: Teensy wheel-speed loop sends motor current
constexpr bool C_YAW = false;    // Option C: yaw-rate turn layer with gyro feedback, LEAN only
constexpr bool D_INTENT = false; // Option D: rider-intent estimator, LEAN corner layout
```

Easiest at the court: `python -X utf8 tools\options_select.py D+B`. It writes those four
lines exactly as below, and prints the stamp and the `flash_target.json` to use. Type them
by hand and the stamp only matches if the line reads exactly as in the table (spaces
included). If it doesn't match, the Flash button refuses, which is the safe way to fail.

Every boot line now has a partner on the SD card and Bluetooth:
`DBG EVT <ms> options A=<rung> B=<0|1> C=<0|1> D=<0|1> name=<A3+C|D+B|off...>`, every 5 s.
So every ride file says what was ridden. Option A's `DBG TUNE` line (settings in force) is
now kept on the SD card too (it was not; see "Bugs").

Since 2026-12-09 (branch `charles/auto-tune-routine`), every build also has:

- **`DBG SET`**, the compensation values in force, on Bluetooth and the SD card, at boot, on
  every entry to LEAN, and 200 ms after any of them changes (a burst of writes gives one
  line; a value that keeps changing still gets one a second). Log only.
  `DBG SET <ms> why=<boot|lean|change> b=<97> bf=<98> l=<123> t=<125> rf= rb= rl= rr=<92-95>
  ifg= isg= iyg= ihz= iz=<135-139> d=<1 if Option D is built in>` (`src/settings_line.h`).
- **Option D's body model as live settings**, RAM only and never saved (not in a profile,
  not in the tuning store; their defaults at every power-on and after a profile selection):
  135 "Intent forward gain" (0-1.5, default 0.30), 136 "Intent side gain" (0-2.0, 0.35),
  137 "Intent yaw gain" (0-1.5, 0.34), 138 "Intent body frequency" (0.3-3 Hz, 0.8),
  139 "Intent body damping" (0.1-1.5, 0.5). They act only on a build with D on; at their
  defaults a D build is unchanged. Twin names: `intentFwdGain`, `intentSideGain`,
  `intentYawGain`, `intentBodyHz`, `intentBodyDamping`.

## The combinations

Stamps are `src/build_stamp.h` after `pio run` with that selection, on `charles/auto-tune-routine` as committed on 2026-12-09, with settings 135-139 and the `DBG SET` line in `src/`. `charles/options-integrated` as checked out in `LEAN-tuning` still builds the earlier stamps (off `edf37082`, D `1d3ece7e`, ...) until this branch is merged there. (A stamp is a hash of every file in `src/`: any later change to `src/` changes all of
them; re-run `tools\options_select.py list`). Builds: `python -X utf8 tools\run_tests.py options`
(`options_select.py --check`), which builds all ten and checks each stamp. "Tests" is the
native suite (`run_tests.py native`, 27 tests) built with that selection.

| Name | A_RUNG | B | C | D | Builds | Stamp | Native tests | For | In the options' own ladders |
|---|---|---|---|---|---|---|---|---|---|
| off | -1 | false | false | false | yes | `ce3cc6d8` | 27/27 | The baseline: mason-fixes-6 + the save fix | C's "Ride 0" (switch off); B's same-session comparison (bring-up step 4); D's "today" |
| A1 | 1 | false | false | false | yes | `2f64dbae` | 27/27 | Fixes 4 + 5 with the lead limit back at 10 | A rung 1 |
| A3 | 3 | false | false | false | yes | `7f55dd50` | 27/27 | A's recommended build | A rung 3 (A's "build"); rungs 4/5 branch from it |
| D | -1 | false | false | true | yes | `733414de` | 23/27 (*) | What the chair is asked | D's ladder, rides 1-3 |
| A3+C | 3 | false | true | false | yes | `b9b5ec1d` | 27/27 | A's settings under C's turn layer | C ladder ride 1 on A's settings (C §10: "their carry, crawl, spin and drift values carry over") |
| D+C | -1 | false | true | true | yes | `54c1902c` | 23/27 (*) | Asked + spin | C's "Throws me about" row (C §5: D takes the throw out of the seat) |
| D+B | -1 | true | false | true | yes | `8f8e21f3` | 23/27 (*) | Asked + how the wheels obey near zero. **Bench first** | B bring-up steps 0-5 with D asking (B: "every reversal number assumes an ask arrives") |
| D+B+C | -1 | true | true | true | yes | `b0246c4b` | 23/27 (*) | All three new layers. **Bench first** | None in one doc: B §"Dependencies" + C §2 + D §9 together |
| B | -1 | true | false | false | yes | `de01c8ff` | 27/27 | The torque loop alone. **Bench first** | B bring-up steps 0-5 |
| C | -1 | false | true | false | yes | `c971a2fc` | 27/27 | The yaw layer alone | C ladder ride 1 onward |

(*) With D on, `LeanDriveMode` starts with the estimator on, so the four tests that pin the
pre-D corner command fail as designed: `corner_layout`, `corner_calibration`,
`brake_lean_comp`, and `lean_intent`'s own `assert(!common::LEAN_INTENT_ESTIMATOR)`
(D's test of "off is the old code"). The required gate is the all-off run: 27/27.

Refused at compile time (`static_assert` in `src/options.h`, checked by `--check`):
D with A rung 0, 1 or 4 (see the pair table).

B0 ("settings-only B": VESC kp 0.03, ki 0.03, min ERPM 100; Teensy settings 112 and 133 at
0) is not a switch. It is a settings write on any of these builds (OPTION-B-torque.md
"Variant B0, exactly"). Settings 112 and 133 are RAM-only tuning settings, kept in the tuning
store: any flash that changes the tuning generation (another A rung, or A on to off and back)
puts them back to 24 A. After such a flash, write B0's zeros again and read them back.

## What to put in `tools\flash_target.json` (main checkout)

The Flash button builds the folder named in `dir` and refuses if it builds a stamp other
than `expect`. One folder serves every combination: select the combination there first
(`options_select.py <name>`), then write the file. Folder, as of 2026-12-09 (if this
worktree moves, use wherever `charles/options-integrated` is checked out, with
`\wheelchair-firmware` on the end):

`C:/Users/CharlesFriley/Projects/LEAN-tuning/wheelchair-firmware`

```json
{"dir": "<that folder>", "expect": "<stamp from the table>", "what": "options <name>: <one line>"}
```

| Name | `expect` | `what` |
|---|---|---|
| off | `ce3cc6d8` | options off: mason-fixes-6 plus the save fix |
| A1 | `2f64dbae` | options A1: Option A rung 1 |
| A3 | `7f55dd50` | options A3: Option A rung 3 (A's pick) |
| D | `733414de` | options D: rider-intent estimator |
| A3+C | `b9b5ec1d` | options A3+C: A's pick with the yaw turn layer |
| D+C | `54c1902c` | options D+C: intent estimator and yaw turn layer |
| D+B | `8f8e21f3` | options D+B: intent estimator and torque loop (bench first) |
| D+B+C | `b0246c4b` | options D+B+C: intent, torque loop, yaw layer (bench first) |
| B | `de01c8ff` | options B: torque loop (bench first) |
| C | `c971a2fc` | options C: yaw turn layer |

`options_select.py <name>` prints this JSON ready to paste. B builds command motor current:
ask before uploading, and run B's wheels-off sign check before anyone sits in it.

## "All off", exactly

All four switches off = `charles/mason-fixes-6` (build `9801e1cb`: fixes 4, 5, 6, lead 30,
drift 25, breakaway 0.10, tuning generation 5, the 12/05 and 12/08 seeds) plus:

1. **The save fix** (known issue 1, `saveSettingsToActiveProfile` calls `refreshDirty()`).
   In every build, never behind a switch. It separates cleanly from Option A's rung
   selector: it is one line in the save function, and A's rung seed only adds its own
   `refreshDirty()` calls. Effect: a value a flash seeds, or a reach calibration, survives a
   power-off. On the chair as it stood on 12/08 (seed marker 0xA6 already written by
   d655fff7) no seed runs, so this changes nothing at power-on; it changes what a reach
   calibration does from then on (it now persists).
2. **Seed marker 0xB0-0xB9 counts as seeded.** Only on a Teensy that has run an Option A
   rung. mason-fixes-6's code would read that marker as an empty EEPROM and put the 12/05
   reach and empty-plate seed over the rider's calibration (and, at the next boot, lowTau
   0.08 and reach back 1.35). Going back to all-off after an A rung therefore keeps the
   rung's saved lowTau (0.08 at rung 3); the RAM-only tuning goes back to mason-fixes-6's
   defaults (generation 5).
3. **Log only:** the `options` line, `DBG TUNE` at boot and on profile change, and `DBG TUNE` /
   `DBG TQBENCH` kept on the SD card.
4. **Dead code:** B's two loop objects and the bench's `Cmd::Current` case (B: +576 bytes),
   C's `yawLayer_.reset()` in `idleRpmDrive`, D's `if (intentOn)` branches.

**Checked:** the chair twin (the real `main.cpp` in closed loop) runs all eight of its
manoeuvres on this all-off tree and on `fixes6` (d7a8829) **bit for bit identically, every 5 ms
tick** (8 traces, 6,123 rows, `twin.py trace <m> --build fixes6` against this checkout, `cmp`).
The twin starts from an empty EEPROM, so items 1 and 2 are not exercised there.

## When two are on

| Pair | Shared mechanism | When both are on (as built) |
|---|---|---|
| A + D | Reverse curve, side-lean smoothing, standstill hold (A tunes them, D replaces them) | D wins in LEAN with the corner layout: its code bypasses all three. **Rungs 0, 1, 4 refused** (compile error): 0 rolls fixes 4-6 back, and under D only lead 10 would remain; 1 and 4 change only things D replaces, so the ride would test nothing of A. **Rungs 2, 3 allowed**: the lead and drift (pivot balance) and the forward smoother act after D and apply. Rung 1's parts inside rungs 2-3 are inert under D. |
| A + B | Stop guard, hold brake (112), reverse brake (133): A's stop and near-zero numbers assume them | While B is on current, they are not used; parked or on stale frames, they are. A's knobs (curve, smoothing, lead, drift) shape B's reference and apply. Allowed, all rungs. |
| A + C | Turn smoother and lead limit (A rung 2 raises the lead to 30) | C replaces both in LEAN: settings 129 and 130 are unused, so rung 2's lead 30 does nothing there (REMOTE still uses it). Rung 2's drift 10 applies (C keeps the pivot drift standing still). Rungs 1, 3, 4 act upstream of C. Allowed, all rungs. |
| B + C | C's lead (0.10 s × rate) and bounded feedback assume the VESC speed loop (C §2); C leans on the stop guard for reversals | C's output is B's reference, unchanged. C's lead was fitted to a 0.10 s VESC lag; B's turn axis lags ~0.04 s, so C over-leads by ~0.06 s. C §2 proposes a torque feed-forward from `referenceRate()` for this pairing: **not built** (it would change both options' behaviour). Allowed. |
| B + D | none | D upstream (the ask), B downstream (the wheels). Allowed. |
| C + D | C exposes `referenceRate()` for D's yaw compensation | D reads the **measured** yaw rate (gyros, else wheels), as on its own branch. It does not use `referenceRate()`: D has no input for it, and adding one would change D. Allowed. Wiring it is the obvious next step (C §5, D §9). |
| B0 + A | VESC kp (A rung 7 wants 0.018, B0 0.03); hold and reverse brake (B0 sets 112/133 to 0, A keeps 24) | Neither VESC value is in code; pick one when writing VESC settings. A rung flash resets 112/133 to 24 A (tuning generation), so B0's zeros must be re-written after every rung change. |

## Chair twin scores (closed loop, `tools\twin.py score --src <tree>`)

The twin on `charles/chair-twin` was usable (9fcff6f: closed loop, scoreboard, validation, tests).
Each combination was scored from a copy of `src/` with that `options.h`. Median over 6 of
Mason's recorded leans per manoeuvre; the leans are open loop (twin-Mason does not react to a
faster chair). Twin limits (`tools/twin/README.md`): spins ~15% slow, rolling 180s ~20% fast,
no jolts, "zero to 0.5 m/s back" slow on 2 of 3 validation events. **Rank, don't trust absolutes.**

| Row | Hand | Chair d655fff7 | off | A1 | A3 | D | A3+C | D+C | D+B | D+B+C | B | C |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Fwd→back: stop (s) | 0.45-0.85 | 1.4-2.1 | 0.76 | 0.76 | 0.74 | 0.64 | 0.74 | 0.64 | **0.52** | **0.52** | 0.53 | 0.76 |
| Fwd→back: near zero ±3 RPM (s) | ~0.1 | 0.45-1.1 | 0.41 | 0.41 | 0.37 | **0.19** | 0.37 | **0.19** | 0.35 | 0.34 | 0.30 | 0.41 |
| Fwd→back: zero to 0.5 m/s back (s) | 0.02-0.4 | 0.75-1.2 / never | 0.76 | 0.76 | 0.68 | **0.24** | 0.68 | **0.24** | 0.31 | 0.31 | 0.62 | 0.76 |
| Fwd→back: top reverse (m/s) | 0.8-1.7 | 0.3-0.75 | 1.47 | 1.47 | 1.53 | 1.38 | 1.53 | 1.38 | 1.51 | 1.51 | 1.23 | 1.47 |
| Standstill→0.5 m/s back, from lean (s) | 0.02-0.13 | 1.2 | 0.83 (3/6 never) | 0.83 (3/6) | 0.80 (2/6) | 0.80 (3/6) | 0.80 (2/6) | 0.80 (3/6) | 0.73 (3/6) | 0.73 (3/6) | 0.75 (3/6) | 0.83 (3/6) |
| Standstill→0.5 m/s back, from first motion (s) | - | - | 0.21 | 0.21 | 0.56 | 0.24 | 0.56 | 0.24 | 0.76 | 0.78 | 0.82 | 0.20 |
| 180 on the spot: 90° (s) | 0.46-0.52 | 0.70-1.0 | 0.58 | 1.56 | 0.52 | 0.57 | **0.48** | **0.48** | 0.60 | 0.59 | 0.60 | **0.48** |
| 180 on the spot: 180° (s) | 0.87-1.0 | 1.4-1.8 | 1.78 | never 2/3 | 1.72 | 1.00 | 1.76 | **0.86** | 1.34 (1/3 never) | 1.60 (1/3 never) | 1.81 (1/3 never) | 1.69 |
| 180 on the spot: peak (°/s) | 230-265 | 100-200 | 243 | 162 | 251 | 252 | 271 | 268 | 257 | 257 | 256 | 268 |
| 180 on the spot: drift (m) | 0.12-0.26 | - | 0.82 | 2.26 | 0.45 | **0.12** | 0.51 | **0.09** | 0.14 | 0.10 | 0.39 | 0.30 |
| Left into right: gap (s) | 0.04-0.08 | not measured | never | never | never | never | 0.79 | 0.21 | **0.15** | 0.28 | never | 0.72 |
| Left into right: body thrown sideways (in) | - | - | 1.56 | 1.10 | 1.76 | 0.90 | 1.78 | 0.96 | 0.73 | **0.69** | 0.84 | 1.65 |
| 180 from a roll: 180° (s) | 0.95-1.25 | - | 1.73 (5/6 never) | 2.07 (5/6) | 3.05 (4/6) | 1.55 (5/6) | 1.72 (4/6) | 2.34 (2/6) | 1.71 (2/6) | 2.04 (2/6) | 1.90 (4/6) | 1.77 (4/6) |
| 180 from a roll: peak (°/s) | 205-255 | ~135 | 190 | 175 | 231 | 250 | 248 | 257 | 242 | 249 | 209 | 242 |
| 180 from a roll: forward travel (m) | 0.5-1.6 | 1.4-8.6 | 1.27 | 1.27 | 1.47 | 1.22 | 1.15 | 1.17 | 0.82 | **0.75** | 0.80 | 1.12 |
| Hard stop from 2.5 m/s (s) | - | - | 1.12 | 1.12 | 1.10 | 1.13 | 1.10 | 1.13 | **0.99** | 1.02 | **1.88** | 1.12 |
| Slow turn jolts/min; shot creep (m) | - | 86-101; moves | 0; 0 | 0; 0 | 0; 0 | 0; 0 | 0; 0 | 0; 0 | 0; 0 | 0; 0 | 0; 0 | 0; 0 |

Reading it, with the twin's limits in mind:
- **D carries the reversal rows** (near zero 0.41→0.19 s, zero to 0.5 m/s back 0.76→0.24 s), as
  its doc argues: the ask was the problem. B alone helps the stop and near zero a little and
  is **slower from standstill and much slower on the hard stop from 2.5 m/s (1.88 s against
  1.12)**. That contradicts B's own simulator (1.00 s); worth a look before B rides (B's
  20 A first-ride drive limit explains the standstill row, not the hard stop).
- **D+B** has the best stop (0.52 s, inside the hand range) and the best left-into-right
  gap (0.15 s). Adding C to it (D+B+C) gives no gain over D+B on spins and loses a little.
- **C (and A3+C, D+C) has the quickest 90°** (0.48 s, inside the hand range), and **D+C the
  only 180 on the spot inside the hand range** (0.86 s) with hand-like drift (0.09 m).
- **A1 is worse than off on every spin row** (lead limit back to 10); A3 ≈ off with a little
  better back-up and spins.
- Jolts and shot creep read 0 for every build: the twin cannot see them (README).

## Bugs and contradictions found while merging (none fixed silently)

1. **Option A: `DBG TUNE` never reached the SD card.** A's doc says to read it in the SD log
   before every comparison, but `sdlog::keepLine` dropped it. Fixed here (log only): `DBG TUNE `
   and B's `DBG TQBENCH ` are now kept; `sd_log_test` checks both.
2. **Option A: rung 0 is not "today".** It is d655fff7 as ridden (fixes 4-6 rolled back, lead
   10), not mason-fixes-6. No rung equals mason-fixes-6, hence `A_RUNG = -1` here.
3. **Option A seed marker against mason-fixes-6's seed code**: see "All off" item 2.
4. **Option C's lead is fitted to the VESC speed loop**, so with B it over-leads (pair table).
   C's doc says with B "the lead becomes a torque feed-forward": not implemented anywhere.
5. **D does not use C's `referenceRate()`**; both docs describe that link as the plan.
6. **Twin vs B's simulator on the hard stop** (above).
7. **`tools/tests/test_lean_replay.py`: 5 of 10 fail**, here and on `charles/chair-twin` itself.
   `charles/lean-replay` was branched from fixes 3 (3c19b6b); its tests expect no reverse
   curve and no side smoothing, and its real-ride check expects the logged d655fff7
   commands. They pass on their own branch. Not repaired here.
8. **Line endings:** `charles/chair-twin` 9fcff6f turned `tools/run_tests.py` to CRLF (and
   `twin.py` and `test_twin.py` were CRLF). Merged with LF kept.
9. **The twin's README says min ERPM 150 = 2.58 wheel RPM, not the 5.2 in README-2026-12-08**
   and in options A-C's docs. Not settled here; it matters for every "dead band" number.

## Not done

- C's torque feed-forward under B and D's use of `referenceRate()` (pair table): design changes,
  left to their owners.
- The four pre-D tests under D builds and the lean_replay tests (bugs 7, *).
- No flash, no serial port, no Bluetooth. Nothing pushed.
