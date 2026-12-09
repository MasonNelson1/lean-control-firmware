# Option B: replace the low-speed motor layer (Teensy current control)

Branch `charles/option-b-torque` (from `charles/mason-fixes-6`). Written 2026-12-08/09
overnight by Claude for the side-by-side with options A (tune today's design), the
yaw-rate controller and the intent rewrite. Nothing here has run on the chair.

## The verdict

**Do variant B0 (VESC settings only) first. Bring up the full torque loop second, and
only for the two things B0 cannot give: a stop that does not fade near zero, and a
turn axis that follows its command about three times more closely.** On the
reversal rows of the targets table, B0 matches or beats the full design in the
model. The motor layer is also only part of the reversal problem: the casters have
to flip round, and the rider's ask is small.

What the data and the model say, in one paragraph. Physics sets most of the targets
table, not the control loop. The chair weighs about 168 kg moving (fit), so the
VESCs' 24 A braking limit is worth about 1.7 m/s² and the hand's 2-3.8 m/s² stop is
out of reach of any controller at today's current limits. On a reversal the front
casters have to swing round first. In the logs the wheels sit within 3 RPM for
0.3-0.7 s while the VESCs push 6-22 A, against 2.6 A of drag once rolling. Today's
speed loop builds that breakaway current slowly (1.14 A per RPM of error, 0.57 A/s
of integral). Both B0 and B push through it 3-4x sooner. The spins in the targets
table are not limited by the motor layer at all: given a 62 RPM pivot ask, every
variant, today's included, turns 180° in 0.9-1.1 s (hand 0.87-1.0). The chair's
slow spins come from the ask and the turn path, upstream of this layer.

## What changes (switch ON)

`src/main.cpp`: `constexpr bool TORQUE_LOOP_ENABLED = false;`. **Off is today's
firmware**: every guarded line is dead code. The switch-off build is 576 bytes of code
bigger than `charles/mason-fixes-6`. That is the constructors of two unused loop
objects, plus the bench's new `Cmd::Current` case, which the bench routine never
sends. `setMotorPower` and every other function are unchanged (checked with `nm`).

With the switch ON, in LEAN and REMOTE:

1. The pipeline up to the wheel targets is untouched: lean, shaping, forward
   smoother, turn smoother, mean clamp, pivot balance, turn-brake hold. What
   would have gone into the stop-band guard (`leftWanted`/`rightWanted`) becomes
   the **reference** of `torque::Loop` (`src/torque_loop.h`).
2. The loop sends **CAN SET_CURRENT** to each VESC, every 5 ms tick. No stop-band
   guard, no hold brake, no reverse brake: a current command never shorts the
   motor. In `CONTROL_MODE_CURRENT`, `control_duty` stays false
   (`docs/vesc-firmware-ref/mcpwm_foc.c` 3340-3377), and shorting is the only thing
   the guard exists to prevent. The VESC still applies its own limits in this mode:
   motor current 32.68 A driving and 24 A braking, and battery regen through
   `mod_q` (mcpwm_foc.c 3655-3671).
3. **Park.** Once both references are under 0.5 RPM and both wheels under 2 RPM
   for 200 ms, the wheels go back to today's RPM path. Setpoint 0 there means the
   VESC's duty-0 short: today's standstill exactly. A pushed wheel (over 8 RPM) or
   any ask takes the wheels out of park. At standstill the current is about 0 in
   both paths, so the hand-over has no step.
4. **Lost frames.** If a STATUS_1 is over 150 ms old, the wheels fall back to
   today's RPM path, guard included: today's behaviour on lost frames. From 70 ms
   they go to Hold first: feed-forward plus a frozen integrator, with the current
   ramping down at the slew rate. Recovery needs 100 ms of fresh frames and starts
   from the current the VESC reports, so there is no step.
5. **Hand-over to RPM mode at speed: deliberately not done.** The VESC resets its
   speed integrator whenever it enters speed mode (`foc_math.c` 507-511), so every
   hand-over would be a P-only step: the jolt the team is trying to remove. Above
   about 3 m/s, braking is set by the 7.5 A battery limit, not the loop, and the
   VESC enforces that in current mode too. 50 Hz feedback is plenty for a 168 kg
   chair at speed. If cruising feels rough, the bench `fwd90` hold shows it
   (rsd), and that is when to revisit this.
6. Logs: SD flag bit 6, a new `torque` column in `tools/sd_decode.py` (1 = on
   current control; `sent*` is then the loop's reference). DBG EVT lines:
   `torque mode=...`, `torque-sign-suspect`, `torque-diverge` and
   `torque-vesc-limited on|off ... vinL= vinR=`. All are log-only.
7. Bench (`chair_config.py set "bench" 1`): the **sign check** in
   `src/torque_bench.h` runs first. The usual bench steps start only if it passes,
   and their RPM steps then go through the loop with wheels-off gains
   (`torque::benchTuning`).

### The control law (`src/torque_loop.h`)

The chair is controlled in its two natural modes, MEAN = (L+R)/2 and
DIFF = (L−R)/2. Both fits are from the SD logs, `tools/option_b/fits/`:

| | Gain | Coulomb drag | Source |
|---|---|---|---|
| MEAN | 1.9 RPM/s per A (0.75-1.08 per A of IL+IR across 5 files) | 2.6 A (5 RPM/s) | `fit.py`, straight rows |
| DIFF | 6.8 RPM/s per A (6.75-7.05) | 4.0 A (27 RPM/s, caster scrub) | `fitturn.py`, pivot rows |
| Caster flip | +9.5 A of breakaway on a change of direction, gone after about 5 cm | | `stuck.py`, LEAN0018 53.8 s and 67.8 s; LEAN0022 18.5-19.4 s |

Check: Kt = 1.5 × 4 pole pairs × 0.0177 Wb = 0.106 Nm/A; × 14.55 / 0.302 m gives
5.1 N/A per wheel, which means 168 kg at 1.9 RPM/s/A. That is chair plus Mason.

Per tick, for each mode:

- **Observer.** It predicts speed from the current it applied (the one thing
  known exactly) and corrects with each new STATUS_1. The innovation is measured
  against the estimate from when the frame was taken (the age column), with gain
  0.25 per frame. A single frame more than 8 RPM off counts as a dropout and is
  clamped. Two in a row the same way are accepted as real: a heavier rider, a
  held wheel, a wrong sign.
- **Feed-forward:** the reference's own acceleration ÷ the gain, plus Coulomb
  drag in the reference's direction (faded in over 3 RPM).
- **PI on reference − estimate.** MEAN Kp 2.5 A/RPM, Ki 3 A/(RPM·s). DIFF Kp
  1.2 A/RPM, Ki 2.4. The integrator clamp is 6 A per mode. Integration is
  conditional: it stops while the output is held short of what was asked, while
  frames are stale, and while a VESC under-delivers.
- **Allocation with turn priority.** DIFF gets the largest value for which some
  MEAN still fits both wheels' limits, then MEAN is fitted. Limits per wheel:
  20 A driving (first rides; 32.68 is the VESC's), 24 A braking (what the hold and
  reverse brakes already send today), and the regen cap
  0.9 × 7.5 / (0.84 × 0.00382 × |RPM|), which only binds above about 97 RPM.
- **Slew:** 400 A/s per wheel (2 A per tick).
- **No drive current** once a wheel is 10 RPM past its own reference.

**What the 50 Hz status rate allows.** STATUS_1 arrives every 20-21 ms, aged 0-20
ms (occasionally 40-62 ms: `ages.py`). Below 25 RPM the measured speed carries
about 3.2 RPM of noise per frame, and 1-4% of frames drop to about 0 for one frame
(`noise.py`). That noise, not the delay, bounds the gain. 2.5 A/RPM on an
observer-filtered mean leaves about 2 A of current noise. The loop rates this buys
(about 4.75 rad/s MEAN, 8.2 DIFF) sit well inside the about 25 ms of effective
delay. Feed-forward does the fast work and feedback only trims.

**Left/right.** Measured on the trustworthy rides (after 18:17:44): at the same
steady speed the left draws 6-23% more current (median L/R ratio 1.06-1.23 per
file). On reversals, the median gap between the two wheels crossing zero is 0 ms,
with a spread of ±21-41 ms: one or two log rows (`asym.py`). Nothing is built
around a side: the DIFF integrator absorbs the drag difference (under 1 A against
a 6 A clamp).

## Predicted numbers

From `tools/option_b/sim.cpp`. It runs the real smoother, turn smoother, stop
guard, hold and reverse brakes, and `torque_loop.h` against the chair model
(`tests/native/chair_plant.h`): the fits above, the VESC speed loop and limits
from the firmware source, measurement noise, dropouts, and the caster flip.

**Model validation.** Replaying the asks of LEAN0018 and LEAN0024, the model's
today chain lags 380-400 ms on MEAN and 140-160 ms on DIFF. The logs show 210-336
ms and 84-105 ms, wheel behind sent command. So the model is somewhat pessimistic
about today; differences between variants are the safer reading than absolute
values. With Mason's real back ask (12 RPM), the model's today gives 0.45 s near
zero and 0.96 s from standstill to half the ask. The chair measured 0.45-1.1 s and
1.2 s.

Variants:

- **today**: d655fff7..fixes-6.
- **B0**: VESC `s_pid_kp` 0.012→0.03, `s_pid_ki` 0.006→0.03, `s_pid_min_erpm`
  150→100, and Teensy settings hold brake (112) = 0, reverse brake (133) = 0.
- **B**: the full loop at first-ride limits (20 A drive, 24 A brake).
- **B full**: the full loop at 32.68 / 24 A.
- **Brian**: B full with a 30% heavier rider.

| Row (seconds unless stated) | Hand | Chair 12/08 | today (model) | **B0** | **B** | **B full** | Brian (B full) |
|---|---|---|---|---|---|---|---|
| Stop from 1.5 m/s (to ≤ 3 RPM) | 0.45-0.85 | 1.4-2.1 | 1.41 | 1.23 | **1.00** | **1.01** | 1.23 |
| Near zero (±3 RPM), full ask | ~0.1 | 0.45-1.1 | 0.14 | 0.13 | 0.27 | 0.17 | 0.21 |
| Near zero, Mason's ask (12 RPM) | | | 0.45 | **0.13** | 0.27 | 0.22 | 0.29 |
| Zero → 0.5 m/s back (from a 1.5 m/s roll) | 0.02-0.4 | 0.75-1.2 / never | 0.44 | **0.34** | 0.67 | 0.38 | 0.52 |
| Standstill → 0.5 m/s back | 0.02-0.13 | 1.2 | 0.74 | 0.51 | 0.75 | **0.44** | 0.60 |
| Standstill → half of Mason's ask | | | 0.96 | 0.38 | 0.43 | **0.25** | 0.39 |
| 180 on the spot, given a 62 RPM ask | 0.87-1.0 | 1.4-1.8 | 0.99 | 0.91 | 1.08 | 0.96 | 1.03 |
| 90° | 0.46-0.52 | 0.70-1.0 | 0.62 | 0.56 | 0.71 | 0.59 | 0.67 |
| Peak turn rate (deg/s) | 230-265 | 100-200 | 244 | 254 | 248 | 249 | 249 |
| Left straight into right: within ±3 RPM | 0.04-0.08 | not measured | 0.03 | 0.04 | 0.05 | 0.04 | 0.04 |
| ... to 90% of the other spin | | | 0.78 | 0.66 | 0.91 | 0.71 | 0.93 |
| Replay lag, MEAN (ms) | | 210-336 | 380-400 | 280-300 | 280-300 | **200** | 280 |
| Replay lag, DIFF (ms) | | 84-105 | 140-160 | 120 | 40-60 | **40** | 60-80 |
| DIFF rms error at that lag (RPM) | | | 3.1-6.0 | 3.2-6.6 | 1.9-2.4 | **1.1-1.8** | 1.8-2.6 |

How to read it:

- **Stop:** B is the only variant without fade. It brakes at its limit all the way
  to zero, where today's and B0's brakes pass through the floor and release
  thresholds. That gains about 0.4 s on today and 0.2 s on B0. None reach the
  hand's 0.45-0.85 s at 24 A; that would need about 50 A per wheel, past
  `l_abs_current_max` 49 A.
- **Reversals:** B0 is as good as B or better. Its loop runs inside the VESC at
  kHz rates on the VESC's own speed, with no 20 ms frame delay and no 3 RPM of
  frame noise. B's gain is capped by that noise.
- **Spins:** a wash. The motor layer already does 240°/s in about 0.5 s when
  asked. The chair's 100-200°/s is the ask.
- **Turn axis:** B's real gain. The DIFF lag drops to 40 ms from 120-160, and the
  error to a third. The feed-forward supplies the 4 A of caster scrub at once,
  where a speed loop has to build it from error. This is the variant most likely
  to help "pivot one way then the other throws me left and right". The model
  cannot predict that, because it has no rider in the loop (it shows 0 jolts/min
  for every variant).
- **First-ride B** (20 A drive) is slower than today on anything that has to
  drive the chair back up. It is a bring-up limit, not a tuning.

**What B cannot fix:**

- The stop is current-limited, and so is the caster flip (0.2-0.3 s of
  breakaway).
- The rider's ask. The 12/08 rides ran with back reach 1.59 in, not the intended
  1.35, so Mason's reverse ask was 7-20 RPM for reasons upstream. See
  `tools/lean_replay.py` on `charles/lean-replay`.
- The forward smoother's lag (147-168 ms ask → sent in the logs).
- Seat-feedback jolts (the 90 ms compensation lag hypothesis).

## Dependencies on the other options

- **Intent (seat reading):** B only follows a reference, so every reversal number
  above assumes an ask arrives. With the 12/08 asks, about 0.4 s of the chair's
  measured delay is the ask, not the motors.
- **Yaw-rate controller:** it composes with B. It produces a DIFF reference (or a
  DIFF acceleration), and B tracks DIFF with 40 ms of lag. With today's RPM path
  it would sit on 120-160 ms. If it is chosen, B's DIFF channel is where it pays
  off most. B's allocation already gives DIFF priority.
- **Option A (tune today):** competes with B0 for the same knobs (hold brake,
  reverse brake, guard). Do B0 under A, or decide which owns them.

## Risks, ranked

1. **Wrong current sign on a wheel (runaway with a person in the seat).** A
   wrong sign makes the loop push the wheel away from its target at the current
   limit. Defences, in order:
   - One sign convention: forward-positive on both wheels, the same as the RPM
     setpoints. The VESC's `m_invert_direction` flips current and ERPM together.
     ASSIST mode already sends currents this way.
   - The bench sign check, open loop at 3 A, which must pass before any loop
     closes. Re-run it after any VESC configuration write.
   - The runtime `torque-sign-suspect` line, which is log-only. It is too slow to
     protect: about 0.8 s and 1 m/s the wrong way in the model. That is why it
     logs and why the bench check is mandatory.
2. **Integrator runaway.** Clamped at 6 A per mode, so the integrator alone can
   never push harder than 11 RPM/s (0.36 m/s²). Integration is conditional
   (frozen while saturated, stale or VESC-limited) and the integrators are reset
   on every entry. No drive current past the reference + 10 RPM. Tested (10 s on
   a stuck wheel; overspeed both ways).
3. **Chatter near zero from frame noise.** Hall speed below 25 RPM is noisy and
   drops out. Mitigations: the observer with outlier clamp, park at standstill,
   and gains set against measured noise. The model shows none, but the model's
   noise is Gaussian and the real one is not. The bench creep holds (3/5/8 RPM)
   are the first test.
4. **Battery dropping off the bus** (19:27:08 and 21:20:18 on 12/08: 41-58 V with
   under 1 A of regen). The VESC regulates current whatever the bus voltage while
   it has duty headroom, but it cuts our current itself past
   `l_battery_regen_cut_start` 55 V (braking) and below `l_battery_cut_start`
   48 V (driving). The same happens today inside the VESC speed loop. B detects
   the shortfall: reported current under half the ask for 60 ms. It then holds
   its integrators, predicts with what the VESC delivers, and comes back at no
   more than 2 A per tick (tested: 300 ms dropout, no step on recovery). What B
   loses: braking with the battery gone needs somewhere for the energy to go.
   Today's brake-current hold may still dissipate some of it in the windings
   (its duty-0 short); B's regen current cannot. Unverified. If it recurs, the
   ladder has a fix.
5. **Plant error.** Brian is heavier, the drivetrain changed, the idler is new.
   Feed-forward under-delivers and the PI and observer absorb it (Brian rows
   above). Re-fit with `fit.py` after any drivetrain repair.
6. **VESC timeout.** In current mode the VESC holds the last current until
   `timeout_msec` (250 ms) if the Teensy stops sending. 20 A for 250 ms is about
   0.3 m/s of unwanted change. Recommend 100 ms (the patch tool allows it).
7. **SD log meaning.** `sent*` is the reference, not an RPM setpoint, when
   `torque=1`. The guard columns stay 0.

## Variant B0, exactly

VESC (both sides, `tools/vesc_set.py`, all within the `vesc_patch.h` bounds):
`s_pid_kp` 0.012→0.03, `s_pid_ki` 0.006→0.03, `s_pid_min_erpm` 150→100. Teensy
live settings: hold brake (112) 24→0, reverse brake (133) 24→0, so a guarded wheel
is braked by the stiffer speed loop's current (no fade) down to the 8 RPM floor.
The guard itself stays: it is needed while setpoints can short the motor.

Risks: 12/02's kp 0.012 / ki 0.012 "felt jerky" (with the guard switching
then). kp 0.03 has never run. The bench `up1`/`down1` steps show overshoot (`ovs`)
and `rsd` before anyone rides. Predicted: the B0 column. The fallback is one
settings write.

## Bring-up (nothing below has been done; each step has a pass/fail number)

Ask Charles before uploading: this code commands motors.

0. **Desk.** `pio run` and `python -X utf8 tools\run_tests.py native`
   (`torque_loop`: 2478 checks). Flash a build with `TORQUE_LOOP_ENABLED = true`.
   Optional VESC change: `timeout_msec` 250→100.
1. **Wheels off, sign check.** DISARM, seat empty, `set "bench" 1`. **Pass:** two
   `DBG TQBENCH ... pos`/`neg` lines with `ok=1` on all four, and
   `k` between 15 and 60 RPM/s per A (model: about 25 measured, drag included).
   Then `result pass=1`. **Any `ok=0`: stop.** Do not ride; check
   `m_invert_direction` on that VESC.
2. **Wheels off, bench steps through the loop** (same run, automatic). **Pass,
   from `tools/bench_report.py` and the SD log:**
   - creep3/5/8: `ok=1` and `rsd` under 1.5 RPM (no chatter);
   - fwd15-90 and rev15-90: `ok=1`;
   - up1: t90 under 0.6 s (model 0.25), `ovs` under 20%;
   - no `torque-sign-suspect`, `torque-diverge` or `VFAULT`;
   - `torque` column 1 during the RPM steps.
3. **On the ground, REMOTE, nobody seated, speed knob 1** (REMOTE goes through the
   same path). Forward/back and spins, someone walking alongside, hand on the
   e-stop. **Pass:**
   - at steady speed, |sent − rpm| under 5 RPM;
   - stopped, `torque=0` (parked) within 0.5 s;
   - in torque mode near zero, motor current rms under 2 A;
   - zero sign-suspect or diverge lines.
4. **First ride, Mason, knob 1, then 3** (drive 20 A, brake 24 A). Five each:
   forward→back from a roll, stop from speed, standstill→back, spin each way,
   spin into spin. **Pass, from the SD log:**
   - near-zero dwell (both |rpm| ≤ 3) under 0.3 s on reversals;
   - stop from 1.5 m/s under 1.1 s;
   - no diverge;
   - any sign-suspect explained by a shove.
   Compare with the same five on the switch-off build in the same session. One
   change per flash: this is the change.
5. **Raise the drive limit to 26, then 32.68 A** (one per ride). Predicted: the
   "B full" column.

## Iteration ladder (on the court)

| Rider says | Confirm in the log | Move |
|---|---|---|
| Still slow to reverse | In the dwell, is \|motor\| at the limit (20 / 24 A)? | Yes: `driveMaxA` 20→26→32.68. No, and \|sent − rpm\| > 5 RPM: `kpMean` 2.5→3.5 (and `kiMean` ×1.4). No, and sent itself crosses zero late: not this layer (smoother/ask). |
| Grabby / lurches at the start of a move | Motor current jumps over 6 A between rows at move-off; `torque mode` line at each start | `ffGain` 1.0→0.7, then `slewAps` 400→250 |
| Oscillates at standstill | `torque` 1 with refs near 0, motor current changing sign at 2-5 Hz; `torque mode` flipping park↔torque | `parkRefRpm` 0.5→1.5, then `kpMean` 2.5→1.8 |
| A wheel chatters | One wheel's current alternating every row or two, the glitches count in `torque mode` lines climbing | `obsGain` 0.25→0.15, then `kpDiff` 1.2→0.8 |
| Pulls to one side | `intD` near ±6 in the event lines | That side's drag (left idler); `intMaxA` 6→8 only after the hardware is checked |
| Weak stop at speed | Battery current at −7.5 A (regen-limited) | Physics (regen 7.5 A fixed) |
| No braking after a bus event | `torque-vesc-limited on` while braking, vin over 55 V | Hand that wheel to today's brake-current path while limited and braking (not built: needs one more event in the logs first) |

Every knob above is a field of `torque::Tuning`, with its source in the comment.
Changes go in by flash.

## What I am unsure of

- The caster-flip numbers come from three clean events. The DIFF flip (15 RPM/s)
  is a guess.
- The model lags more than the chair does today (380 vs 210-336 ms MEAN), so
  absolute predictions are soft. Rankings between variants are firmer.
- Whether the VESC's own speed estimate near zero is as clean as B0's prediction
  assumes. The model gives the VESC its true speed. Adding 1.5 RPM of noise
  changed nothing, but hall quantization at 2-8 RPM is not modelled.
- Torque sign of the reported current near 0 RPM: the fit used rows above
  15 RPM. Below 2 RPM the shortfall check makes no judgement.
- Whether regen braking survives a battery drop-off in brake-current mode (see
  risk 4).
- `k` measured by the sign check on the bench includes drag. Its pass band
  (15-60) is wide on purpose.

## Files

- `src/torque_loop.h`: the law (pure logic).
- `src/torque_bench.h`: the bench sign check.
- `src/main.cpp`: the switch and wiring.
- `src/bench_test.h`: `Cmd::Current`.
- `src/sd_log.h`, `tools/sd_decode.py`: the `torque` flag.
- `tests/native/torque_loop_test.cpp`, `tests/native/chair_plant.h`: tests and model.
- `tools/option_b/sim.cpp`: scenarios and log replay.
  `zig c++ -std=c++17 -O2 -I src -I tests/native tools/option_b/sim.cpp -o .pio/optb_sim.exe`,
  then `.pio\optb_sim.exe`, `... replay <LEANxxxx.csv>` or `... trace <ctl> <scenario>`.
- `tools/option_b/fits/`: the SD fits.

Known unrelated test failures on the base branch too: `corner_layout`,
`corner_calibration` (they fail identically on `charles/mason-fixes-6`).
