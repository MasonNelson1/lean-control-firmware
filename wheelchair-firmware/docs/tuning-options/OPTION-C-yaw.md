# Option C: replace the turn layer (command yaw rate and middle speed)

Branch `charles/option-c-yaw` (from `charles/mason-fixes-6`). Written 2026-12-08 night.
Code: `src/yaw_turn.h`, wired in `src/main.cpp` `setMotorPower` behind
`YAW_TURN_LAYER` (default **false** = the chair exactly as on mason-fixes-6).
Tests: `tests/native/yaw_turn_test.cpp` (36 checks). Offline replay:
`tools/yaw_sim/yaw_sim.cpp` (runs the real firmware headers against a chair model
fitted from tonight's logs); numbers: `tools/yaw_sim/hand_profiles.py`.
**Never ridden.**

## Conclusion

Worth riding. On the fitted model it takes a 180 on the spot from 1.35-1.74 s
(today, which matches the 1.4-1.8 s the chair actually did) to 1.06-1.30 s. The
hands did 0.9-1.16 s. A 180 from a roll gets the hands' shape: the middle slows to
about 0.5 m/s and keeps going, 1.06-1.41 s. Most of the gain comes from deleting
two rules: the turn-in rate that only opens up deep into the lean, and the pivot
lead limit that holds the forward wheel at about 16 RPM while the other one winds
up. Gyro feedback adds 0.1-0.5 s when one wheel is weak. The price is more yaw
acceleration (560-930 deg/s² against 430-720 today), which can make "throws me
left and right" worse until the intent option takes the chair's own yaw
acceleration out of the seat reading. That is the first thing to watch on the
court.

## 1. The hand profiles (LEAN0025, DISARM, pulled by hand)

Yaw is wheel yaw, (right − left) / 0.94 m, as in the README. Times run from the
moment the yaw passes 20 deg/s (the hands have no "lean start").

**180 on the spot** (10 spins, 59-89 s, alternating directions)

| | value (range over 10) |
|---|---|
| duration (yaw over 20 deg/s) | 0.91-1.16 s |
| 90 deg / 180 deg reached | 0.48-0.54 s / 0.87-1.00 s |
| peak yaw rate, when | 229-265 deg/s at 0.41-0.54 s |
| 10-90% rise of the rate | 0.25-0.33 s |
| peak yaw acceleration (0.1 s average) | 770-1000 deg/s² |
| peak to stop (10% of peak) | 0.48-0.75 s; stopping at up to 730-1400 deg/s² |
| inner / outer wheel at the peak | −0.82 to −0.97 (a near-pure pivot) |
| drift of the middle | 0.10-0.21 m; forward speed −0.1..+0.35 m/s (the push comes late) |

Mean profile (deg/s every 0.1 s from |yaw| > 5 deg/s):
`2 71 155 211 236 247 244 229 207 171 92 35 8 1`. That is a ramp at about 800
deg/s², a short plateau around 245, and a ramp down.

**Left straight into right** (109-134 s; the first two at 109-112 s were pulled
backward and are left out): each half 145-181 deg at 206-258 deg/s. The yaw goes
from one peak to the other in **0.98-1.02 s**, passing through zero at
**870-1370 deg/s²**. There are 0.06-0.10 s between the two turns being over 20 deg/s.

**180 from a 0.8-1.4 m/s roll** (8 spins, 150-211 s; the two slow pieces at
153.8 and 156.5 s are not 180s)

| | value |
|---|---|
| duration | 1.14-2.08 s (from 180 deg: 0.98-1.27 s) |
| 90 deg | 0.54-0.65 s |
| peak | 204-255 deg/s at 0.35-0.75 s |
| peak acceleration / stopping | 733-905 / 428-783 deg/s² |
| forward speed | 1.0 m/s, then 0.46 within 0.2 s, held at 0.45-0.55 through the turn, 0.6-0.8 after |
| sideways acceleration (speed × yaw) at the peak | 1.2-2.9 m/s², median about 2.0 |
| inner / outer wheel | −0.51 to −0.65 |
| travel of the middle during the turn | 0.46-1.53 m; net drift 0.18-0.96 m |

Mean profile: `2 61 104 137 172 190 210 221 217 197 160 123 93 63 40 28 18`.
Mean speed (m/s): `1.02 0.62 0.46 0.58 0.54 0.50 0.48 0.47 0.45 0.44 0.51 ...`

So the hands do not stop and then spin. They cut the middle to about half and
turn hard around a point just ahead of the middle.

### The gyro (tonight's logs)

| | LEAN | DISARM |
|---|---|---|
| update rate | every 42 ms (24 Hz) | every 206 ms (5 Hz); fine for logging, useless for a fast spin |
| timing against the logged wheel speeds | the gyro is 20-40 ms *ahead* | 40 ms ahead |
| gain against the wheels | 0.946 (LEAN0024), 0.895 (LEAN0018, real slip) | 0.946 (hands: no motor slip) |
| left − right gyro | 0.04-0.06 rad/s rms | 0.01 rad/s rms |
| at rest | mean 0.0003 rad/s, sd 0.04-0.05 (2-3 deg/s) | same |
| sign | both VESCs read positive in a left spin, matching the wheels (confirmed on 0024, 0025, 0018) | |

So the gyro is as fresh as the wheel speeds, unbiased and quiet. It reads 5.5%
less than the wheels even with no motor slip: either the effective track is
about 0.995 m or the gyro scale is off by 5%. The layer scales it by 1/0.945.
In DISARM its 5 Hz cannot resolve a hand spin; see §8.

### The chair as a plant (fitted, `tools/yaw_sim`)

Fitted by replaying the logged setpoints through a simulated VESC speed loop
(LEAN0018/19/24, 279 windows of 0.6 s). The 0.6 s prediction error of the wheel
difference drops from 13.3 RPM (assuming nothing changes) to 3.8 RPM.

- Speed loop ≈ 1.1 A per RPM of error; the wheel difference follows its setpoint
  with a lag of about **0.10 s**, the forward part about 0.36 s.
- Turning: **5-8 wheel RPM/s per amp** of current difference. A direct current
  regression gives 5.1, the simulation fit 6.5-8. At 32.7 A per wheel that
  is **600-950 deg/s²** of yaw acceleration at most. The hand 180 needs 770-1000.
  **The motors can only just do the hands' profile.**
- Logged current is positive when motoring, whatever the direction. The torque
  current is current × sign(duty). (Worth knowing for anyone fitting from these logs.)

Limits of the model: no drivetrain slack (the left idler pulley was broken), no
wheel slip, no rider in the loop. Replaying Mason's own leans, OFF turns 10-30%
further than the real chair did and shows none of the logged 1000 RPM/s jolts.
The model is good for comparing layers, not for jolts.

## 2. What the layer does

A side lean asks for a **yaw rate** and the forward lean for the **speed of the
chair's middle**; the layer makes the chair follow both. The ask is still
`leantargets::shape()`, so the lean-to-turn mapping (authority fade, pivot spin
speed 62, carry, crawl pivot, knob cap) is unchanged. Today a full lean at rest
already asks for about 241 deg/s, inside the hands' 229-265. **The mapping was never
the problem; what happens after it was.**

1. **Rate reference.** The asked half difference (which *is* a yaw rate) is
   followed through today's 0.04 s first-order filter, then a limit on yaw
   acceleration: **900 deg/s² growing, 1200 deg/s² toward zero**. That is the hands'
   770-1000 up and 730-1400 stopping, and the motors' ceiling. Above 60 RPM
   (1.9 m/s) the limit is today's "Turn max rate" (120 RPM/s) and the reference
   is `TurnSmoother` **bit for bit** (tested). It blends over 45-60 RPM.
   - A "flick" profile was considered and rejected. The hands' 180 *is* a rate
     ramp at about 900 deg/s², a plateau and a ramp down, which a plain rate command
     with these limits reproduces (sim: peak 244-252 at 0.77 s, the hands 229-265
     at 0.41-0.54). A stored profile would also need a heading target the rider
     cannot give.
2. **Feedforward lead.** The setpoint leads the reference by 0.10 s × its rate
   (the fitted VESC lag), so the motor gets its current when the turn starts.
   Lean to motion in the sim: 0.09-0.10 s today, 0.03-0.04 s with the layer.
3. **Yaw feedback.** Measured yaw comes from the gyros if both are fresh and
   agree within 0.35 rad/s, one gyro if only one is fresh, and the wheel speeds
   otherwise. It is checked against the wheels: a reading of the wrong sign above 1.5 rad/s for
   250 ms marks the gyro as distrusted until power-off (log only:
   `DBG EVT yaw-src`). PI on the error: kp 0.8, ki 4/s, a dead zone of 6 deg/s,
   **bounded at ±15 RPM** of half difference, active only while a turn is asked
   or still running, and only below 1.9 m/s. This pushes a wheel that is slow to
   reverse and stops the spin when the reference stops.
4. **Middle feedback** (replaces the lead limit). In a pivot, 0.6 × (measured
   middle − asked middle) comes off both wheels, up to 20 RPM. The wheel that is
   ahead waits and the one behind gets more, with no "which wheel is ahead"
   choice to flip 7-12 times a second.
5. **Rolling flick.** Far over (`shape()`'s pivot weight) and rolling faster
   than 0.3-0.6 m/s, the middle keeps 0.8 of its speed but never more than
   **2.0 m/s² / yaw rate** (the hands' median sideways acceleration): about
   0.48 m/s at 240 deg/s, the hands' 0.45-0.55. A real back lean is obeyed as
   today. **Standing still, today's pivot drift is kept** (the back-off from a
   defender, 12/05).

Below the layer nothing changes: the forward smoother, the ±50 RPM clamp of the
forward part, the knob clamp, the outside-wheel hold, the stop guard, and the hold
and reverse brakes.

**What it assumes of the motor layer:** each wheel takes an RPM setpoint and
follows it with about 0.10 s of lag, up to 32.7 A driving and 24 A braking; the stop
guard holds a reversing wheel at the 8 RPM floor with brake current until it is
under 11 RPM; nothing happens below 5.2 RPM. The layer stays stable when the wheels lag,
because the feedback is bounded and switches off at speed.
**With Option B (torque control)** the lead becomes a torque feedforward
(yaw inertia × `referenceRate()`). Reversals are then limited by 32.7 A driving
instead of 24 A braking through the guard, and the stop loses the dead band below
5.2 RPM. Expected effect: left-into-right through zero goes from 470-870 to
about 900+ deg/s², and the spin stops crisply instead of coasting the last 10-20 deg/s.
The reference and feedback sit on top unchanged.

## 3. Rules: replaced or kept

| Rule (where) | The complaint it fixed | With the layer ON |
|---|---|---|
| Turn authority fade (LeanDriveMode, 11/22) | Spin-out reversing at half speed | **Kept** (it is in the ask) |
| Limit turn to forward + pivot allowance (shape, 12/02) | "Gives up going forward and just turns" | **Kept** (in the ask). The rolling flick acts only far over and slow |
| Both parts scale under the knob cap (shape, 12/02) | Positions felt different | **Kept** |
| Carry (shape, 12/05 21:32, Caleb) | "Can't get it to go side to side"; lurch at speed | **Kept** at speed. In a slow far-over turn the rolling flick caps it at 2 m/s² sideways |
| Crawl pivot allowance (shape, 12/05) | Too slow when crawling | **Kept** (in the ask) |
| Pivot spin speed boost 62 (shape, 12/05) | Far lean too slow at rest | **Kept**: it sets the peak rate, the "180 too slow" knob |
| Pivot drift (shape, 12/05) | Cut into the defender; back off when leaning back | **Kept standing still**. Rolling faster than 0.3-0.6 m/s it is replaced by the rolling flick (the hands keep rolling) |
| Turn smoother: 0.04 s, 120 RPM/s turn / 300 pivot (main, 12/02, 12/05) | "A second later the chair is turning" | **Replaced** at low speed by the yaw-acceleration limits; **identical** above 1.9 m/s |
| Pivot lead limit `balancePivot` (12/05, 12/08) | Middle creeps into the defender while one wheel reverses | **Replaced** by middle feedback (a continuous gain on the mean, nothing to flip) |
| Hold the outside wheel braking in a turn (11/22) | Went straight while braking on regen | **Kept** |
| Stop guard, hold brake, reverse brake (11/22, 12/01, 12/08) | ABS_OVER_CURRENT; slow stops | **Kept** (hardware protection) |
| ±50 RPM clamp of the forward part | Over-current | **Kept** |

Settings unused when ON: "Pivot turn rate" (129) and "Pivot lead limit" (130).
Everything else is read as before.

## 4. Predicted numbers (spin rows of the targets table)

Fitted model, ideal rider (full lean rising over 0.25 s, let go so the chair ends
at 180 deg). Ranges cover turning gain 5.5-8 and the right wheel at 60% or 100%,
with and without gyro. Times run from motion onset, like the hand numbers.

| | Hands | Chair today (logged) | Model, today (OFF) | **Model, layer ON** |
|---|---|---|---|---|
| 180 on the spot (settled ±10 deg, <20 deg/s) | 0.91-1.16 s (180 at 0.87-1.0) | 1.4-1.8 s | 1.35-1.74 s | **1.06-1.30 s** |
| 90 deg | 0.48-0.54 s | 0.70-1.0 s | 0.65-0.92 s | **0.55-0.70 s** |
| peak rate | 229-265 deg/s | 100-200 | 196-226 | **216-252** |
| lean to motion | n/a | n/a | 0.09-0.10 s | **0.03-0.04 s** |
| let go before the target | n/a | n/a | 86-104 deg early | **122-143 deg** (coasts 37-58 deg) |
| peak yaw acceleration | 770-1000 deg/s² | n/a | 430-720 | **560-930** |
| drift, spot | 0.10-0.21 m | n/a | 0-0.08 m / 0.26-0.29 m* | **0-0.12 m / 0.25-0.37 m*** |
| 180 from a 0.8-1.2 m/s roll | 0.98-1.27 s, 204-255 deg/s | carves 1.4-8.6 m at 135 deg/s | 1.39-2.21 s, stops and pivots (travel ≤0.24 m) | **1.06-1.41 s, 223-250 deg/s** |
| travel during that | 0.46-1.53 m | 1.4-8.6 m | 0-0.24 m | **0.2-1.5 m** |
| left into right, peak to peak | 0.98-1.02 s | not measured | 1.54-1.93 s | **0.79-1.65 s** |
| through zero | 870-1370 deg/s² | n/a | 465-865 | **465-865 (unchanged: braking-limited, see Option B)** |

\* The first figure is with the lean at the drift set point; the second with a
neutral lean, where today's pivot drift backs off on purpose at up to 0.4 m/s.

On the real chair: the model got today's times right and its peaks too high, so
expect the ON times above and peaks at the low end. Speed above 1.9 m/s: no
change (the reference is tested identical). The model can't predict jolts.

## 5. Thrown left and right: whose job

Both, split. This layer owns how hard the chair accelerates in yaw (the two
limits are the knob), and it removes one known jolt source in pivots (the lead
limit's per-wheel flip). It does **not** compensate the seat: that belongs to
the intent option. It does give the intent option what it needs:
`yawturn::Layer::referenceRate()` is the yaw acceleration the chair is about to
make, known before the chair moves. That is better than a measured one, which
lags about 90 ms (the README's hypothesis about lean compensation). Until that
exists, ON makes the throw **larger** (560-930 against 430-720 deg/s²).

## 6. Risks, ranked

1. **More throw.** See §5. If "throws me about" gets worse, drop the yaw
   acceleration to 600/800 (sim: costs about 0.15 s per 180).
2. **Model fidelity.** No slack, slip or rider; the gains sit on a flat optimum
   in the model (kp 0.5-5 all alike), so the court sets them. Damage is capped:
   the feedback adds at most 15 RPM (58 deg/s) and is off above 1.9 m/s.
3. **Gyro.** It is ready only after 1 s still from boot (until then: wheels).
   A wrong offset under about 20 deg/s cannot move a still chair (dead zone 6 deg/s,
   VESC does nothing under 5.2 RPM = 20 deg/s). A remounted VESC is caught by the sign
   check. Slip at speed cannot feed back (feedback is off there).
4. **Reversals stay braking-limited.** Left-into-right through zero is the same
   as today; the gain there comes from the turn-in and stop only.
5. **Rolling flick changes the 12/05 drift behaviour** above 0.3-0.6 m/s
   (keeps rolling where today backs off). This follows the hands, but Brian's
   cut-in complaint was from standstill, where the drift is kept. Untested.
6. **Constants are compiled in.** Every knob below is a flash, apart from the
   live settings named.

## 7. What it cannot fix

The forward command jumping in a far side lean, and the seat reading the body
throw (intent). The reversing wheel's physics: the 24 A brake through the guard
and the dead band under 5.2 RPM (motor layer). Backing up (forward channel). Asks
under 10% at rest (standstill hold). Hardware: the idler pulley, and the left
motor drawing 84% more current.

## 8. Court ladder

Before riders: regen 7.5 A (setting 111), and a `DBG EVT yaw-src gyro` line after the first standstill.

1. **Ride 0, baseline.** The same branch with the switch OFF (it equals
   mason-fixes-6; fixes 4-6 were never ridden). Drills: 4 spot 180s each way
   from still with a neutral lean; 2 each way from a jog (about 1 m/s) letting the
   forward lean go; 3 left-into-right; 30 s of S-turns at walking pace; 30 s fast.
2. **Ride 1: switch ON**, the same drills. Predicted: §4.
3. Then one knob per ride, from the complaint:

| Complaint | Confirm in the SD log | Predicted ON | Knob |
|---|---|---|---|
| 180 too slow | Time with \|(rpmR−rpmL)·0.0319/0.94\| > 20 deg/s; peak of yawL/yawR. If motorL/R sit at ±32.7 A (or guard=1 at 24 A) through the rise, it is motor-limited: Option B | 1.1-1.3 s, peak 215-250 | Peak low with current to spare: "Pivot spin speed" (setting 128, live) 62→66. Slow rise with current to spare: `accelUpDps2` 900→1100 |
| Overshoots the basket | Heading from yawL after \|turn\| < 0.2, until \|yaw\| < 20 deg/s | coasts 37-58 deg (today 76-94) | `accelDownDps2` 1200→1500 if it coasts; if yaw rings back (opposite sign over 20 deg/s after the stop): `kp` 0.8→0.4, then `ki` 4→1 |
| Cuts into the defender | Middle travel ∫(rpmL+rpmR)/2·0.0319 dt during a standing flick | −0.4..+0.1 m (neutral lean backs off) | "Pivot drift gain" / "Pivot drift set point" (live); `middleGain` 0.6→0.9 |
| Throws me about | Max yaw acceleration over 0.125 s from yawL/yawR (24 Hz); the turn column swinging sign inside a held turn | 560-930 deg/s² | `accelUpDps2`/`accelDownDps2` 900/1200 → 600/800 (+0.15 s per 180) |
| Twitchy at speed | Jolts (>300 RPM/s between 50 ms rows) with the mean at 45-60 RPM against above 60 | above 60 RPM: same as Ride 0 | `lowSpeedFullRpm`/`NoneRpm` 45/60 → 30/45 |
| Too wide / stops dead from a roll | Mean speed at peak yaw in a rolling flick | 0.45-0.5 m/s at 240 deg/s | `flickLateralAccel` 2.0 ∓ 0.5 |

## 9. Further hand demos (what tonight's could not pin down)

First, **a telemetry-only flash that polls the IMU at 50 Hz in DISARM**. Tonight
it ran at 5 Hz there, which cannot resolve a 1 s spin. With it, every demo
measures the true yaw, not the wheels.

General rules: one motion per block; 2 s fully still before each repetition
(clean onset, and the gyro relearns its offset); say each start out loud
or film it with the laptop clock in view; 5 each way; DISARM.

1. **Quarter turn to a target** (went badly tonight): tape a cross on the floor
   under the axle and cones at 90 deg. One person turns the chair by the push
   handles, both hands, and stops it on the cone, without being helped. Do it from still,
   then 5 from a 1 m/s roll with a second person pushing straight until "now".
   This pins the stop: how fast a turn ends on a target.
2. **Defensive slide** (went badly): a chair cannot slide sideways, so split it
   in two parts. (a) Back up straight at a steady 1 m/s for 3 m.
   (b) Hold still and swing heading ±20 deg at about 1 Hz to a metronome. Then (c) both
   together. The separate parts give clean signals; tonight's mix gave none.
3. **90 and 135 deg on the spot**: does the stop scale with the angle?
4. **180 from 2 and 3 m/s**: is 2 m/s² sideways still the hands' limit at higher
   entry speeds?
5. **A seated passenger spun by hand** (seat logged, the chair DISARMed and still
   on the sensors): copX against yaw acceleration gives the intent option its
   gain for the body throw.
6. **Slow S-turns at walking pace** by hand: the small-lean end of the mapping.

## 10. Where it depends on the other options

- **B (torque):** see §2. This layer works without it, and its reversals and the
  stop improve a lot with it.
- **D (intent):** body-throw compensation uses `referenceRate()`; the forward
  jitter in a far side lean is theirs.
- **A (tune today's):** exclusive in the turn path when ON (their lead limit and
  pivot rate are unused). Their carry, crawl, spin and drift values carry over.

## Reproduce

```
python -X utf8 tools\yaw_sim\hand_profiles.py ..\..\LEAN-Codebase\wheelchair-firmware\logs\sd
zig c++ -std=c++17 -O2 -I src tools/yaw_sim/yaw_sim.cpp -o .pio/yaw_sim.exe
.pio\yaw_sim.exe scripted 8 weakR=0.6           # also: 5.5, nogyro=1, kp=.. ki=.. mid=.. up=.. down=..
.pio\yaw_sim.exe replay <LEAN0024.csv> 276.5 279 8
```
Native tests: 23/25 pass. `corner_layout` and `corner_calibration` fail
identically on mason-fixes-6 (the reverse-curve change of fixes 5 left their
expected values behind); not touched here.
