# Option D: read the rider's intent with a model of the rider

Branch `charles/option-d-intent` (from `charles/mason-fixes-6`), 2026-12-08 overnight.
Code: `src/lean_intent.h`, `src/driveModes/lean_intent_corner.h`, wiring in
`LeanDriveMode.cpp` and `main.cpp`, tests `tests/native/lean_intent_test.cpp`, replay
`tools/intent_replay.py`. One switch, `common::LEAN_INTENT_ESTIMATOR` in
`src/drive_constants.h`, **off**. Off, the chair runs exactly the code it ran before:
a test feeds the old and new code the same ride and checks every command bit for bit.
Not ridden. Nothing flashed.

**Verdict: worth doing.** It is the only one of the four options aimed at the
loop through the rider's body, and on the logs it fixes the two failures that loop
causes: the back lean that never reached the wheels, and the turn command swinging
back after every pivot jolt. It does not fix the rocking in straight riding on its
own, and it can't make the wheels follow faster, which is Option B's job.

## 1. What the logs say about intent against thrown body

All Mason, SD logs at 48 Hz (LEAN0003 game, LEAN0015/18/19/22/24). Every ride
after 18:17:44 has a healthy drivetrain, so all of these count.

**The body answers a jolt over 300-400 ms, not 90.** 320 forward jolts
(acceleration crossing 1.5 m/s², rolling above 0.5 m/s). Signs are flipped so the
jolt is positive (the chair speeding up), so the body is thrown backward (negative):

| ms after the jolt | CoP moved (in) | today's compensation adds to y | estimator adds |
|---|---|---|---|
| 0 | +0.04 | **+0.34** | +0.15 |
| 100 | -0.14 | +0.23 | +0.23 |
| 200 | -0.34 | +0.16 | +0.30 |
| 300 | **-0.45** | +0.12 | +0.32 |
| 400 | -0.45 | +0.09 | +0.31 |
| 600 | -0.27 | +0.06 | +0.20 |
| 800 | -0.21 | +0.02 | +0.10 |

Today's 0.2 in per m/s² follows a 90 ms filter. It adds a third of an inch at the
moment of the jolt, when the body has not moved yet, and in the direction that asks
for more of the same jolt. At the peak of the real throw, 300-400 ms later, it is
almost gone. A kick at once and a shortfall 0.3 s later make a swing with a period
of about 0.6 s, which is the "about twice a second" rocking logged on 12/02 and
12/08. It also explains why the 0.06 s lean filter made the rocking worse (0.34 ->
0.80 in): it added delay to a loop that was already late. The pendulum model
(below) adds less at once and most at the peak. It still over-adds by about 0.1 in
at 0 ms because its input is the same 90 ms-filtered acceleration.

**The same shape, fitted:** a damped mass on a spring driven by the chair's
acceleration. Forward: 0.28-0.37 in per m/s² at rest, natural frequency 0.6-1.0
Hz, damping 0.3-0.7 (670 jolts of 2 m/s² or more).

**Turning throws the body, and nothing compensates the yaw part.** Around turn-rate
jolts (8 rad/s² or more), signed so the jolt is a left spin-up:

| | events | CoP x before (the lean that caused it) | at +200 ms | +300 | +500 | +800 |
|---|---|---|---|---|---|---|
| pivots, under 0.4 m/s | 61 | -0.11 in (leaned left) | +0.18 | +0.41 | +0.72 | +0.89 |
| rolling, over 0.8 m/s | 197 | -0.20 in | +0.66 | +0.95 | +1.04 | +1.14 |

The rider leans left 150-200 ms before the chair spins left; then, from 80-120 ms
after the jolt (too soon to be a deliberate reversal), the CoP swings 0.7-1.1 in the
other way and the turn command follows it (+0.25 at 500 ms in pivots). That is
"throws me left, throws me right", measured. At low speed the throw is not
sideways acceleration (speed × turn rate is near zero); it fits 0.34 in per rad/s
of change in turn rate through the same 0.8 Hz pendulum.

**In a far side lean, the forward reading is posture.** Rows 1.5-3 in into a
side lean at under 0.4 m/s read y +0.15 to +0.6 in (median) and up to +1.25 in
(90th percentile), against a 0.25 in forward dead zone. Chair motion explains 1-5%
of it (regression on speed², acceleration, turn-rate terms). So the forward neutral
moves forward with the side lean, and it wanders. That is the forward command
jumping 0↔1 in a held pivot; the body model cannot predict it.

**The back lean is short and fast.** Leaning back from a forward lean, Mason's CoP
drops 1.6 in in 0.25 s, then braking throws it forward by 0.3-0.5 in for
0.3-0.6 s, then it settles 0.55-0.76 in behind neutral (backrest). The back
reach in force was 1.59 in, so the square law gave 0.05-0.13 of full.

**What did NOT separate them:**
- Total plate load: it changes with leaning back (+200 counts, about 8%) and with
  bracing, in both cases.
- Plain regression of CoP on acceleration: it comes out with the wrong sign
  (+0.10 in per m/s²) on every ride. That is the closed loop, as
  `docs/AUTO-LEAN-COMP.md` (branch `charles/auto-lean-comp`) found.
- The hand demos: plate load jumps 25-30% while the chair is pushed (the pusher,
  the rider bracing), so they are not clean thrown-body data.

The causal handle that works is **timing and sign**. A lean comes 150-250 ms
before the motion it causes. The throw comes after the jolt and points the other
way. The event averages use that. They are still averages over a closed loop, so
the gains are estimates (section 8).

## 2. The estimator

One tick, in this order (`intent::cornerStep`):

1. **Predict the thrown body and take it off** (`Estimator::correct`). Three inputs
   go through one pendulum each (0.8 Hz, damping 0.5, unit gain at rest): forward
   acceleration (×0.30 in per m/s²), sideways acceleration = speed × turn rate
   (×0.35 in per m/s²), and turn rate minus its 5 s average (×0.34 in per rad/s).
   Inputs: the same filtered wheel speed and acceleration the compensation uses
   today, and the VESC gyros (wheel speeds if the gyros are stale). Each axis is
   capped at 1.2 in.
2. **The safety rule** (`limitCorrection`, per axis). The correction may (a) move
   the reading toward neutral, (b) restore a lean the rider is visibly making
   (fading in from the dead zone to twice the dead zone; an upright rider gets
   nothing), or (c) cross neutral only as a **brake against the chair's current
   motion**, scaled by how fast it is moving (0 at 0.2 m/s or 0.2 rad/s, full at 0.5
   m/s or 0.6 rad/s). It can never make a drive command out of an upright rider,
   and it can never push the chair further the way it is already going unless the
   rider leans that way.
3. **Brake hold** (`holdBack`). Rolling forward above 0.3 m/s, a corrected
   reading behind the back dead zone starts a hold. The deepest back reading is
   held flat for 0.6 s, then relaxes with 0.35 s. It ends when the chair is down
   to 0.15 m/s, when the rider leans 0.6 in forward, or after 1.5 s. It only ever
   slows a forward-rolling chair. Reverse after the stop comes from the live lean.
4. **Far side lean:** the forward neutral (dead zone and full lean together) moves
   forward 0.35 in per inch of side lean beyond 1 in, at most 0.8 in. This is in
   full up to 1.0 m/s and fades out by 2.5 m/s. A wider dead zone made the curve
   past its edge steeper and the jumps worse; shifting does not.
5. Today's corner math and forward curve, unchanged.
6. **Back line:** below neutral, a straight line from the 0.25 in dead zone to
   1.0 in behind neutral, reaching **0.35 of full** (about 1.7 m/s; nothing
   downstream caps reverse, and -1 would be 4.8 m/s).
7. **Standstill gate** (`gate`): after 300 ms with both wheels under 3 RPM,
   nothing moves until forward ≥ 0.10, back ≥ 0.105 (0.48 in behind neutral) or
   turn ≥ 0.30. Once past, the ask goes through on that tick, untouched. Back to
   still after 300 ms still with the ask under half the threshold.

Then everything downstream is shared and unchanged: turn authority and mixing,
reverse steering, braking turn fade, pivot drift, smoothers, guards.

**Delay added to a real change of intent: 0 ms.** Nothing filters the CoP. The
prediction comes from the chair's motion, which follows the lean by 150-250 ms, so
a new lean reaches the command on the same 5 ms tick as today; the native test
`onAddsNoDelay` checks it tick by tick. What does change, without delay:
- The standstill gate is the same 10% as today's hold for forward. For back it is
  0.48 in. Today's back threshold was effectively never reached.
- In a far side lean below 1 m/s, forward needs up to 0.8 in more lean.
- During a brake hold, a gentle forward lean under 0.6 in is ignored for up to
  1.5 s. Mason's riding lean is 1.0-1.4 in.

**Latching with the rider upright, designed out:** (1) the safety rule above; (2)
the brake hold is a brake on a forward-rolling chair only, ends at 0.15 m/s, and
is capped at 1.5 s; (3) the gate re-arms whenever the chair has been still for 0.3
s. The native test `neverLatchesAnUprightRider` closes the loop with a passive
upright rider whose real body is thrown half, equal to or twice what the model
predicts. Starting from 1.5 m/s and 1.5 rad/s, speed and turn rate never grow, the
chair never reverses, and it ends stopped and Still. The one behaviour left is a
brake that outlives the rider's back lean by up to about 1 s; it can only stop
the chair. `holdFlatS` is the knob.

## 3. What it replaces

| Today | The complaint it fixed | How the estimator still covers it |
|---|---|---|
| Braking compensation, 0.2 in per m/s², 90 ms (setting 97) | Brake let go as the body was thrown forward (12/01) | The forward pendulum, timed like the body; brake hold on top; the safety rule lets it turn a forward reading into a brake |
| Launch compensation, 0.2 (setting 123) | Body left behind at launch read as "slow down" | Same pendulum, other sign; may only restore a forward lean the rider is visibly making |
| Turn compensation, 0.235, cap 0.3 (setting 125) | Turns at speed pulsed every 0.6 s | Lateral term at 0.35, plus the turn-rate term that nothing had. The cap was there to stop a self-holding turn; the safety rule does that for any gain, so Brian's 1.5 can be typed in |
| Reverse curve exponent 1.2 (fixes 5) | Back lean asked for 7-20 RPM | Back line with its own reach and top speed |
| Side-lean forward smoothing, 0.15 s (fixes 4) | Forward command jumping in a held pivot | Forward neutral shifts with the side lean, with no delay |
| Standstill hold, 10% (setting 134) | Body movement at rest drove the chair | The gate, on intent instead of wheel targets, with a separate back threshold |
| Reverse flip (already off) | n/a | Still off |

Settings 97, 123, 125 and 134 are ignored with the switch on; the DBG BLC line still logs.

## 4. Replay on the failure cases (open loop)

`python -X utf8 tools\intent_replay.py report --sd <logs\sd>` runs the firmware's
own code (`cornerStep`, `lean_layout.cpp`, `brake_lean_comp.h`) row by row. The
reach and curves in force were not logged. Forward 1.7, back 1.59, side 1.9 in
and exponents 2 and 1.5 reproduce the logged commands (mean squared error under
0.005). **Open loop:** the chair's motion is what the old firmware made it do, and
Mason reacted to that chair. These numbers are what the estimator would have asked
for at that moment, not what the ride would have become.

**Backing up, LEAN0022** (forward command, fraction of full; 0.1 ≈ 0.48 m/s):

| Lean back at | While stopping: firmware | estimator | First second stopped: firmware | estimator |
|---|---|---|---|---|
| 17.84 s | -0.01 | **-0.22** (brake hold) | -0.07 | **-0.22** |
| 23.12 s | +0.02 | -0.01 | -0.06 | **-0.22** |
| 30.61 s | +0.00 | -0.02 | -0.06 | **-0.16** |

Stopped and leaning back it asks 0.8-1.1 m/s against 0.3, inside the hand target
(0.5 m/s within 0.2 s, 0.8-1.7 at the top). While stopping, only the first back-up
gains. In the other two the seat, after taking off the predicted throw, reads
"upright while braking", and the safety rule won't turn that into reverse. Did
Mason lean back during those stops? The seat can't say.

**Held full side lean, LEAN0018 29.4-30.3 s:** forward command firmware 0.00-1.00,
mean 0.56; estimator 0.00-0.50, mean **0.15**; turn 1.00 in both. Over all 104 s of
far side leans in five rides: forward steps of 0.3 or more fell from **20 a minute
to 6**.

**After a turn-rate jolt** (turn command change against the jolt; 0 is ideal):

| | events | firmware +300 ms | estimator | firmware +500 ms | estimator |
|---|---|---|---|---|---|
| pivots, under 0.4 m/s | 127 | +0.15 | **+0.04** | +0.25 | **+0.10** |
| rolling, over 0.8 m/s | 338 | +0.36 | +0.25 | +0.45 | **+0.16** |

**Straight riding** (|turn| < 0.15 above 0.8 m/s; only 22 s qualify): forward
command reversals per 10 s went 36 → 39, 22 → 26 and 38 → 28; the 1.5-3 Hz content
went 0.19 → 0.15, 0.28 → 0.24 and 0.20 → 0.18. No conclusion. Rocking is a loop
effect and open loop can't show it. Section 1's timing table is the argument that it
should improve: a third of an inch less fake lean at each jolt's onset.

**Asks from rest:** every ask the firmware let through still goes through (43/43,
7/7, 11/11, 5/6, 10/10, 13/14). Of the small ones it stopped (under 10%), the
estimator lets through 7/13, 1/1, 3/5, 1/16, 0/2 and 2/14. These are back leans,
and most were held 1.1-3.2 s at 0.64-0.94 in with the chair creeping back: failed
back-up attempts, not shots. A shot-lining sway that reaches 0.48 in behind
neutral will now move the chair backward; see the "moves when I shoot" row of the
ladder.

## 5. Predicted effect on the targets table (README-2026-12-08)

| Stage | Hand | Chair | With D |
|---|---|---|---|
| Stop from 1.5 m/s | 0.45-0.85 s | 1.4-2.1 s | Somewhat faster when the rider leans back before the brake throw (hold keeps the full brake ask); unchanged otherwise. The stop is mostly B's |
| Near zero | ~0.1 s | 0.45-1.1 s | Unchanged (guards, VESC) |
| Zero to 0.5 m/s back | 0.02-0.4 s | 0.75-1.2 s or never | The ask is 0.8-1.1 m/s within 0.1 s of the lean; how soon the wheels get there is B's |
| Top reverse | 0.8-1.7 m/s | 0.3-0.75 | Up to 1.7 m/s (cap) |
| From standstill, 0.5 m/s back | 0.02-0.13 s | 1.2 s | Ask on the tick the lean passes 0.48 in |
| 180 on the spot | 0.87-1.0 s | 1.4-1.8 s | Turn rate unchanged (authority, mixing are C's); less turn-back after the spin-up, fewer forward jumps |
| Left straight into right | 0.04-0.08 s | n/a | The swing back after a pivot is taken off (−60 to −70% at 300-500 ms in replay) |
| 180 from a roll | 0.5-1.6 m travel | 1.4-8.6 m | Shorter: forward neutral shift takes 0.3-0.4 off the forward ask in the turn |

## 6. A new rider's set-up

Per rider: three gains, the pendulum's frequency, back reach `backFullIn` and back
top `backMaxCommand` (`intent::Params`; compile-time for now).

1. Calibrate as today (neutral press, reach hold).
2. **Back reach, 30 s:** stopped, lean back as far as is comfortable three times.
   Read the CoP from DBG COP or the SD `copDy` column, and set `backFullIn` to 1.3×
   the median (Mason 0.6-0.76 → 1.0).
3. **Body, about 2 minutes, rider sitting still on purpose:** the auto-comp study's
   sit-still script over REMOTE (it needs agreement: it commands the motors). Use
   straight pulses of 1-2 m/s², spins on the spot at 1-2 rad/s, and circles. With no
   intent, the CoP *is* the throw, and an event-average fit like the one in
   section 1 gives gains and frequency without closed-loop bias. That fit was done
   with one-off scripts for this study; the tool to run it on a new rider's ride
   is not written yet. Halve the accelerations for Parker.
4. Without the script: start from Mason's values scaled by plate load, then use
   the ladder below. Brian's turn fit (about 1.5) can be typed in, because the
   safety rule does the job the 0.3 cap did.

## 7. Iteration ladder for the court

Flash with the switch on. Read back settings after power-on, including regen 111.
The SD card now keeps DBG INT (state, throwX, throwY, corrected x/y, held): 20 Hz,
only with the switch on. Any ride can also be replayed with `intent_replay.py csv
LOG.csv key=value`, which tries a knob on a ride already logged.

**Ride order:**
1. **Back-ups**, five from 1.5 m/s and five from standstill. Watch the SD `speed`
   column in the first second stopped with `copDy` under -0.5: expect -0.14 to
   -0.24 (today -0.05 to -0.10). `rpmL/R` should reach -15 (0.5 m/s) within 0.2 s
   of the wheels stopping. If the speed column is right but the wheels are late,
   that is B's.
2. **Pivots**, two seconds left then right, five times, then 180s on the spot. Watch
   the forward `speed` column while |`copDx`| > 1.5: steps of 0.3+ per minute
   (expect about 6, today 20). Watch the turn command at +300/+500 ms after a
   turn-rate jolt (`intent_replay.py report` table, expect +0.04/+0.10).
3. **Free riding and shooting**: straight runs at 2-3 m/s for rocking, and
   standing still lining up shots for the gate.

| Complaint | Knob (`intent::Params`) | SD number that confirms it |
|---|---|---|
| Still slow to back up | `backMaxCommand` 0.35 → 0.45, or `backFullIn` 1.0 → 0.85 | `speed` while stopped with `copDy` < -0.5 (want ≤ -0.15); rows from zero RPM to -15 RPM (want ≤ 10, 0.2 s). If `speed` is right and RPM late: B |
| Slow to stop when leaning back | `holdFlatS` 0.6 → 0.8; `forwardGainInPerMS2` 0.30 → 0.40 | DBG INT state 2 for the whole stop; `speed` during the stop (want ≤ -0.15) |
| Moves when I shoot | `startBack` 0.105 → 0.15 (0.6 in), `startSpeed` 0.10 → 0.15 | Rows leaving state 0 with \|`speed`\| under the new threshold's peak; replay "asks from rest" table |
| Rocks me | `forwardGainInPerMS2` ±0.1; `bodyHz` 0.8 → 1.2 if the rocking is faster than 1.5 Hz | Forward `speed` reversals per 10 s in straight runs (replay table; today 22-38); DBG INT `throwY` against `copDy` swing |
| Throws me in a pivot | `yawGainInPerRadS` 0.34 → 0.45; lower if it now over-corrects (turn hangs on after a spin) | Turn command at +300/+500 ms after turn-rate jolts (want near 0, not negative); DBG INT `throwX` against `copDx` |
| Pivot carves forward | `sideSlope` 0.35 → 0.5 or `sideStartIn` 1.0 → 0.8 | Forward `speed` while \|`copDx`\| > 1.5 and under 1 m/s (today mean 0.56) |
| Too sensitive (back) | `backMaxCommand` down | `speed` at a given `copDy` |
| Too sensitive (forward or turn) | Unchanged from today: reach settings 92-95, curves | As today |
| Brake stays on after I sit up | `holdFlatS` 0.6 → 0.3, `holdTauS` 0.35 → 0.2 | DBG INT state 2 lasting after `copDy` > 0 |

## 8. Risks, ranked

1. **The gains are from closed-loop event averages, not a clean experiment.** The
   timing-and-sign argument is good, but the size of the throw is mixed with
   Mason's own reaction after about 200 ms. Too high a gain over-corrects. The
   safety rule keeps that from latching anything, but it could still feel like the
   chair fighting the rider in turns (turn hanging on after a spin). The first
   pivot ride settles it, and the yaw gain is one knob.
2. **The back line is much stronger.** Today's back lean of 0.6 in asks for 0.3 m/s;
   with D it asks for 0.8 m/s. Sways at rest that reach 0.48 in behind neutral will
   now move the chair backward. A person is in the seat, so the first back-up rides
   should be slow and on a clear court.
3. **Brake hold outlives the lean by up to about 1 s.** Brake only, capped, but
   a rider who changes their mind mid-stop must lean 0.6 in forward to cancel it.
4. **Open-loop replay only.** Once the chair answers differently, the rider moves
   differently. Rocking in particular can't be judged until it is ridden or run on
   the twin (`cornerStep` is pure and takes the twin's rider model as input; it was
   not on a branch when this was written).
5. **Parker.** He cannot brace, so his throw will be bigger and slower than
   Mason's. His usable back lean may be tiny, and the hip-thrust artifact
   (experiments/README) moves the CoP without upper-body intent. He needs his own
   `Params` and the sit-still fit at half the accelerations. Do not ride him on
   Mason's numbers.
6. Two tests (`corner_layout`, `corner_calibration`) already fail on
   `charles/mason-fixes-6` (the fixes-5 reverse curve changed numbers the tests pin).
   This branch doesn't touch them.

## 9. What it cannot fix

- **How fast the wheels follow** (stop time, zero crossing, the 1.2 s to 0.5 m/s
  backward): the stop-band guard, the hold brake fading at low speed and the VESC's
  5.2 RPM dead band are all after the command. That is B.
- **How fast the chair spins** (authority, mixing, a yaw-rate loop): C. D gives C
  a cleaner turn input; with C controlling turn rate, the spin jolts that feed the
  yaw throw get smaller, so the two help each other.
- **Intent that never reaches the seat.** If the rider doesn't move their weight,
  there is nothing to read. Two of the three LEAN0022 stops look like that.
- Hardware: the plate rocking on a diagonal, motor noise on the sensor lines.

**Dependencies:** D sits before A's tuning (it replaces A's compensation knobs, so
don't run both). It works with B or C, on the input side of either.

## 10. Data that would settle the open questions

1. **Sit-still scripted ride** (REMOTE, rider passive): forward pulses, spins on
   the spot both ways, circles. This gives the three gains and the pendulum with no
   closed-loop bias, for Mason, Brian and later Parker at half accelerations.
2. **Hand demonstrations with the rider seated and NOT holding on**, the pusher on
   the frame not the backrest. The 12/08 ones were spoiled by load from the pusher
   or bracing (plate load +25-30%).
3. **Back-lean calibration**: three relaxed maximum back leans, stopped, per rider.
4. **Shooting at rest**, five shots with the chair armed and the gate logging,
   to put a number on how far a shot moves the CoP back.
5. **An event marker** (button or laptop) at the start of each scripted move, so
   the tools find them without clock windows.
6. The settings in force, logged at boot and on change (the auto-comp study's item 1).
   The reach for this study had to be fitted back out of the commands.
