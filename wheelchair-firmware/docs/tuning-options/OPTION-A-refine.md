# Option A: keep the architecture, tune it

Branch `charles/option-a-refine` (from `charles/mason-fixes-6`), 2026-12-09. Not flashed, not ridden.

## Conclusion

- **Today's architecture can roughly halve the reversal and spin-start delays. It cannot reach the hand targets for near-zero time, the left-into-right swap, or a 180 from a roll.** The near-zero time belongs to how the seat is read, and the swap and the rolling 180 belong to the turn logic.
- **The evening's two unexplained delays are pinned down:**
  - **0.2 s lost at the start of a spin:** the pivot drift (131 = 25 RPM/in) asks −14 RPM of backing for Mason's normal seat position. The lead limit (130, which was really **10** on the chair) then holds the *forward* wheel at that negative middle for 0.16–0.17 s. The standstill hold (0.08 s) and the 120 RPM/s turn rate add a little.
  - **0.45–1.1 s near zero when reversing:** in that window the rider's ask is under 5 RPM for a median 0.81 s, against 0.06 s for the smoother crawling through the VESC dead band, 0.06 s of wheels stuck, and 0 for the stop guard. The chair is barely being asked, so this is a lean-reading problem, not a braking one.
- **Two of tonight's changes never reached a ride.** The 0.08 s smoothing and the 1.35 in back reach were lost at the first power-off (known issue 1; the SD replay fits 0.15 s and 1.88/1.59 in on every later ride). The lead limit sat at 10 all evening. This build fixes the save path, and a `DBG TUNE` line at boot now shows what the chair is really running.
- **Recommended build = rung 3:** save fix, fixes 4, 5 and 6 (all kept), pivot drift 10, smoothing 0.08 s that persists. Everything else stays as ridden. VESC changes are a separate rung that starts with a wheels-off bench check.

## Latency budget (Mason, SD 48 Hz, LEAN0015/18/19/22/24; median, range)

t0 = the lean crosses the dead zone (starts, spins), or the forward lean is let go (stops, reversals). Script: `option-a/latency_budget.py --events`.

### Back up from a roll (22 events, v0 1.27 m/s, 0.81-2.7)

| Stage | Chair | Owner (code) | Hand |
|---|---|---|---|
| Command crosses zero | 0.20 (0.04-1.80) | rider lets go | |
| Raw seat CoP behind dead zone | 0.81 (0.02-1.48) | body thrown forward | |
| Ask ≥ 0.08 back (12 RPM) | **1.26** (0.06-1.94) | square-law curve on a third of reach (`LeanDriveMode.cpp:259`, `lean_layout.cpp:33`) | |
| Wheels ≤ 3 RPM (stopped) | 0.98 (0.11-2.31) | brake 24 A ≈ 2.5 m/s² | 0.45-0.85 |
| Command < 0 / beyond VESC dead band | 1.26 / 1.53 | smoother runs under the guard | |
| Wheels ≤ −3 RPM | 1.64 (1.10-3.25) | | |
| **Near zero (+3 to −3)** | **0.77 (0.46-2.32)** | ask < 5 RPM 0.81; smoother in dead band 0.06; stuck 0.06; guard 0.00 | ~0.1 |
| Wheels ≤ −16 RPM (0.5 m/s back) | 2.59 (1.72-3.95), 11/22 never | ask too small | +0.02-0.4 after zero |
| Top reverse | 0.47 m/s (−0.3-1.23) | ask peaks 28 RPM | 0.8-1.7 |

### Back up from standstill (8 events)

| Stage | Chair | Owner | Hand |
|---|---|---|---|
| Ask ≥ 0.10 = standstill hold lets go | 0.19 (0.08-2.30) | hold 134 (`main.cpp standstillHold`); once 0.5 s with the lean stuck at −0.05..−0.07 | |
| Command beyond dead band (5.2 RPM) | 0.27 (0.15-2.36) | smoother 0.15 s | |
| Wheels ≥ 3 RPM | 0.29 (0.17-2.38) | VESC loop, ~12 A breakaway | |
| Wheels ≥ 16 RPM (0.5 m/s) | **1.03** (0.63-2.74), 4/8 never | small ask (peak 0.24), smoother, motor at most 81 RPM/s | **0.02-0.13** |

### Hard stop from speed (11 events, v0 1.26 m/s)

| Stage | Chair | Owner | Hand |
|---|---|---|---|
| Target drops / command drops | 0.00 / 0.09 | | |
| Brake current ≥ 5 A | 0.13 (0-0.46) | VESC speed loop | |
| Half speed | 0.48 (0.15-0.72) | 24 A ceiling (peak 23.9 A median) | |
| Tail 15 → 3 RPM | 0.23 (0-0.64), 6.9 A | hold brake fades with the gap (`stop_band_guard.h:79`) | |
| Standstill | **0.83** (0.15-1.46) = 1.66 m/s² | stop guard engaged 46% of it | 0.45-0.85 (2-3.8 m/s²) |

### 180 on the spot (6 spins from rest; 3 clean; Mason never finished a 180 on the spot, he drove out of them)

| Stage | Chair (clean 3) | Owner | Hand |
|---|---|---|---|
| Standstill hold lets go | 0.19-0.38 | hold 134 waits for turn ≥ 0.30 (45% of side reach) | |
| Turn ≥ 0.5 | 0.35-0.42 | rider's own ramp, turn curve 1.53 | |
| Target half difference ≥ 20 RPM | 0.29-0.40 | | |
| Command half difference ≥ 20 | 0.40-0.58 | turn rate 120 RPM/s until the pivot weight rises (`main.cpp:214`) | |
| Forward wheel > 10 RPM | **0.59-0.64** (0.38 when mean ≥ 0) | **drift −14 RPM + lead limit 10 hold it at the negative middle 0.16-0.17 s** (`lean_wheel_targets.h:147`, `:251`) | |
| 90° | **1.26-1.31** | motor ~122 RPM/s per wheel at 32.7 A | 0.46-0.52 |
| Peak yaw | 92-195 °/s at ~1.0 s | | 230-265 at 0.41-0.54 |
| Drift | 0.09-0.50 m | | 0.12-0.26 |

### 180 from a roll (decisive flicks, ≤ 1.4 m/s: 9 of 37)

| | Chair | Owner | Hand |
|---|---|---|---|
| Command reaches the target | 0.23 s (all 37) | | |
| 180° | **2.76** (1.95-3.41) | carry 0.8 holds the roll; Mason leans forward 1.15 in through them, so the drift never engages | 0.95-1.25 |
| Peak | 163 °/s (104-193) | target 62 RPM OK; inside wheel must brake and reverse | 205-255 |
| Forward travel | 2.9 m (0.67-6.8) | | 0.5-1.6 |

### Plant (`option-a/plant_limits.py`)

| | Measured |
|---|---|
| Deceleration per amp of brake current | ~0.1 m/s² per A; **24 A ≈ 2.5 m/s²** |
| Straight-line acceleration at ≥ 30 A | 2.57 m/s² (81 RPM/s) |
| Spin wheel acceleration at 32 A | ~122 RPM/s per wheel |

## Settings (each one: value, effect, cost, how sure)

Sources: `latency_budget.py`, `command_replay.py` (open loop, median error 0.0001 against the logged command), `whatifs.py`, and `tools/lean_replay.py` from `charles/lean-replay`.

| Knob | Ridden | Option A | Predicted effect | Cost | Sure |
|---|---|---|---|---|---|
| **Save fix** (known issue 1) | — | every rung | Seeds and reach calibrations last past a power-off | A reach calibration now persists into the next ride; read `DBG TUNE` | High |
| Reverse curve (fixes 5) | 2.0 | **1.2, keep** | lean_replay: ask ≥ 0.5 m/s within 0.2 s of stopping 3/5 (from 0/5); top ask 1.54 m/s (in range 5/5) | Compensation-made back asks 4.5 → 9.4/min rolling (2.6 → 4.1 in turns) | Med-high |
| Side-lean forward smoothing (fixes 4) | off | **0.15 s, keep** | Forward-command jumps in a far side lean 296 → 22/min | Creep in a hard pivot answers 0.15 s later | Med |
| Pivot lead 130 (fixes 6) | 10 | **30, keep** | With drift 10, the forward wheel starts at about +18 RPM at once | More creep into a defender | Med |
| Pivot drift 131 | 25 | **10** | Spin drift −14 → −5 RPM (= hand drift); forward wheel > 10 RPM at ~0.4 s (from 0.6); 90° about 0.2 s sooner | Less deliberate back-off in a pivot | Med-high |
| Smoothing near standstill 70 | 0.15 (0.08 lost) | **0.08**, persisted; kd 0.5 and jerk 2500 rewritten | lean_replay: command at 0.5 m/s back 353 → 291 ms; a 20 RPM ask reaches 16 RPM 0.15 s sooner | Snappier forward launch; rocking on 12/02 at 0.07 | Med |
| Standstill hold 134 | 0.10 | 0.10 (rung 4: 0.06) | 0.06 would start spins 0.05-0.3 s sooner | lean_replay: unasked breakaways 13 → 31 (shot lining) | High that it costs |
| Back reach 93 | 1.59 (1.35 lost) | **1.59, drop 1.35** | With 1.2 the top ask is already 1.54 m/s; 1.35 would overshoot the hand top | — | Med |
| Dead zone 91 | 0.25 | 0.25 (branch 0.20) | Near-zero time with no ask 0.51 → 0.45 s (0.15 → 0.35) | Shared with turning: twitchier at rest | Med |
| Forward curve 30 / turn curve 31 | 2.0 / 1.53 | keep | The turn curve costs only ~0.03 s at spin start | Fine control under the hoop | Med |
| Brake comp 97 | 0.2 | keep | 0.3 would bring the back ask ≥ 16 RPM to 0.23 s (from 0.63) | Self-made back asks 15/min; 0.3 stopped the chair by itself on 12/02 | High that it costs |
| Launch comp 123 / turn comp 125 | 0.2 / 0.235 | keep | Turn comp is the seat-reading option's job (fit suggests 0.31-0.38) | — | — |
| Hold brake 112 / gain 124 | 24 / 0.75 | keep | Gain 1.25 saves ~0.03 s on the stop tail | Grabbier inside wheel; 1.0 "losing control" on 12/02 | High |
| Reverse brake 133 / full ask | 24 A / 0.15 | keep | With 1.2 the full brake comes earlier in reversals, as the hand stop wants | — | Med |
| Turn rate 120 / 121 / 129 | 0.04 / 120 / 300 | keep | The motor (~122 RPM/s) is the limit, not the command | Faster rates worsen "throws me left/right" | Med |
| Carry 126 / crawl 127 / spin 128 / set point 132 | 0.8 / 45 / 62 / 0.5 | keep | 62 RPM = 239 °/s is in the hand range. Lower carry would shed speed in rolling 180s, but brings back the 12/05 inside-wheel lurch in fast turns | — | Med |
| Stop-guard 8/11/14 RPM | | keep | The guard is never the near-zero owner (0.00 s) | ABS_OVER_CURRENT history | High |
| VESC brake limit | 24 A | **32 A, rung 6 only** | 2.5 → ~3.2 m/s²; stop from 1.5 m/s ~0.7 → ~0.6 s | See rung 6 | Low-med |
| VESC speed kp / min ERPM | 0.012 / 5.2 RPM | kp 0.018, rung 7; min ERPM keep | Breakaway 0.13-0.33 → ~0.1-0.2 s; min ERPM is worth only 0.06 s | Low-speed jitter, current spikes | Low |

**Does it arrive and stay?** RAM-only settings (130, 131, 134): `TUNING_GENERATION = 10 + rung`, so each rung's first boot ignores the stored block. Saved settings (70, 73, 75): a seed keyed on the rung (marker 0xB0 + rung), with `refreshDirty()`, saved 2 s into DISARM. Constants (curve, side smoothing) are compiled in. One catch: a saved **profile** slot overrides the seed at boot. On the chair `activeProfile` was −1 all evening (empty slot), so the seed stands. `DBG TUNE ... why=boot` shows the truth on every ride.

## Ladder (flash = change `OPTION_A_RUNG` in `src/drive_constants.h`)

Check `DBG TUNE` in the SD log before each comparison (rung, lowTau, lead, drift, reach).

| Rung | Change | SD number | Now → predicted | If worse |
|---|---|---|---|---|
| 1 | Save fix + fixes 4 + fixes 5 | Back-ups where the ask reaches 0.5 m/s back within 0.2 s of the wheels stopping (`lean_replay` hit0.2) | 0/5 → 3/5; top ask 0.71 → ~1.5 m/s; side-lean jumps 296 → ~22/min | Backs off on its own in turns (compensation-made back asks > 6/min) or reverses too eagerly: knee 0.5:0.4 (exp 1.32). Still slow: straight line 1.0 (top 1.87, over the hand top) |
| 2 | Lead 30 + drift 10 | Spin from rest: forward wheel > 10 RPM after the lean | 0.59-0.64 → ~0.40 s; 90° 1.26-1.31 → ~1.05 s; drift ≤ 0.3 m | Creeps into a defender: drift 15, then lead 20. Pivots jolt: lead 20. Spin start still late: rung 4 |
| 3 (build) | Smoothing 0.08 s, saved | Back-up from rest: time to wheels −16 RPM | 1.03 → ~0.75 s | Launch surges or rocks (copDy swing in the first 1.5 s above 12/05): 0.10. Still slow: the ask is the limit, go back to rung 1's branches |
| 4 (branch) | Breakaway 0.06 | Spin from rest: hold release after the lean | 0.19-0.38 → ≤ 0.1 s | Chair moves on shots (unasked breakaways 13 → ~31 predicted): back to 0.10, or try 0.08 |
| 5 (branch, edit the seed) | Dead zone 0.20 | Near-zero time (+3 to −3 RPM) | ~0.5 → ~0.45 s | Turning twitchier at rest: 0.25 |
| 6 (VESC, bench first) | Brake limit 24 → 32 A | Stop from ≥ 1.2 m/s: mean deceleration | ~2.5 → ~3.2 m/s² | Any fault, or regen trip: back to 24 |
| 7 (VESC, bench first) | Speed kp 0.012 → 0.018 | sent ≥ 8 → wheels ≥ 5 RPM | 0.13-0.33 → ~0.15 s | Slow-turn jolts/min rise: 0.012 |

**Rung 6 bench, wheels off:**
1. In VESC Tool set `l_current_min` −32 A on both VESCs.
2. Spin each wheel to 60 RPM, apply 32 A of brake current, and log peak current and faults: the peak must stay well under the 49/52 A ABS trip.
3. Repeat at 10 RPM.

Then raise `STOP_GUARD_BRAKE_MAX_A` and the 112/133 ceilings to 32 in code (not in this build). The risk is ABS_OVER_CURRENT; the 2026-11-22 trips came from speed-mode shorts under min ERPM, not from brake current, which is current-controlled. Battery regen stays capped at 7.5 A/side, so at speed the VESC caps the braking anyway. A harder stop also throws the rider forward more, which feeds the braking compensation.

**Rung 7 bench, wheels off:** a step response at 5-20 RPM, watching for oscillation in the logged RPM and for current spikes.

## Ceiling of this architecture

| Target row | Hand | Chair 12/08 | Option A best (estimate) | Needs |
|---|---|---|---|---|
| Stop from 1.5 m/s | 0.45-0.85 s | 1.4-2.1 | ~0.7 s (24 A), ~0.6 s (32 A) | Reachable |
| Near zero | ~0.1 s | 0.45-1.1 | ~0.35-0.5 s | **Seat reading** (body thrown forward reads as no back lean) |
| Zero to 0.5 m/s back | 0.02-0.4 s | 0.75-1.2 / never | ~0.35-0.5 s | Top of the range at best; motor 81 RPM/s |
| Top reverse | 0.8-1.7 m/s | 0.3-0.75 | ~1.5 | Reachable |
| From standstill to 0.5 m/s back | 0.02-0.13 s | 1.2 | ~0.35-0.45 s | Not reachable by any software foundation at 32.7 A (current limit) |
| 180 on the spot | 0.87-1.0 s; 90° 0.46-0.52 | 1.4-1.8; 0.7-1.0 | ~1.05-1.2 s from first wheel motion; 90° ~0.65 | Close; the motor current sets the floor |
| Left straight into right | 0.04-0.08 s | "throws me" | ~0.5 s+ and jolty | **Yaw-rate turn logic** |
| 180 from a roll | 0.95-1.25 s, 0.5-1.6 m | 1.4-8.6 m | ~1.6-2.0 s, 1.5-3 m | **Yaw-rate turn logic or seat reading** (carry versus fast turns can't be separated with settings) |

## What the data could not settle

- **Spins on the spot:** only 3 clean, and no completed 180 (Mason drove out of them). The spin predictions lean on one trace (LEAN0024, 276.6 s).
- **Left straight into right:** no clean example in Mason's rides.
- **Open loop only:** the replays feed in his recorded body. Faster braking would throw him differently, so near-zero and compensation predictions hold only for the first few hundred ms.
- **Saved profile:** whether one exists on the chair (it would override the seed). `DBG TUNE` will tell.
- **VESC behaviour at 32 A brake and kp 0.018:** untested; hence the bench rungs.
- **Hardware:** the left side's standing drag of 10-30% more current, and casters on reversing (one back-up stalled 0.4 s at 15-25 A), are not separable from tuning in these logs.
- **Other riders:** whether the settings transfer to Brian or Parker (upper-body lean only) is unknown.

## Files

- `src/drive_constants.h`: `OPTION_A_RUNG` and each rung's values, with sources.
- `src/main.cpp`: save fix, rung seed, tuning generation, `DBG TUNE`.
- `src/config/DriveSettings.cpp`: defaults for 130 and 131.
- `tests/native/corner_*_test.cpp`: expectations follow `LEAN_REVERSE_EXPONENT`. Fixes 5 had left these failing on `mason-fixes-6`.
- `docs/tuning-options/option-a/*.py`: the analysis scripts (plain Python, read `LEAN_SD`).
