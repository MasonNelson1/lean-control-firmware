# Automatic lean compensation: a study (2026-12-08)

The question was whether a rider could press a button, ride for a few minutes, and get lean compensation (settings 97, 123, 125) fitted to their body. This page covers the physics, what the logs can and cannot tell us, a prototype estimator (`tools/lean_comp_fit.py`, tests in `tools/tests/test_lean_comp_fit.py`), a court procedure, and a firmware design. Nothing on the chair was changed.

**Answer: partly.** Ordinary riding gives a rough turn gain, good enough to tell a rider who needs 0.4 from one who needs 1.5, but it cannot give the braking or launch gains. The rider's lean causes the chair's acceleration, and the data cannot separate the two. There is a version that does work: the rider sits still on purpose while the chair drives a short script by itself. In simulation it recovers all three gains to within 5% from 2 to 3 minutes of driving. It needs no new sensors. It does need someone (a laptop over the existing REMOTE link, or new firmware) to drive the chair while the rider sits still, and that has never been tried on the chair.

## 1. The physics

The plate measures where the rider's weight presses: the centre of pressure (CoP). When the chair accelerates, the seat has to push the rider along. That push acts at the seat while the rider's mass sits higher, so it tips the rider's weight toward the back of the plate when speeding up, toward the front when braking, and toward the outside in a turn. For a rigid body sitting entirely on the plate, with its centre of mass a height h above it:

```
CoP shift = h × a / g          (a = the chair's acceleration, forward or sideways)
```

The rider's mass cancels out. In the chair's units (inches of CoP per m/s², the units of settings 97, 123 and 125):

```
gain ≈ 4.0 × h_eff   (h_eff in metres)       h_eff = 0.25 m  →  1.0 in per m/s²
```

h_eff is smaller than the true height of the centre of mass. The feet on the footrest, the backrest, the armrests and the rider's own trunk muscles all carry part of the moment. The trunk also behaves like a pendulum, so the shift builds up over 0.2 to 0.5 s rather than all at once. What this means for the three settings:

| Setting | False lean | What resists it | Expect |
|---|---|---|---|
| Braking 97 | body thrown forward, CoP y up, reads "go" | feet and legs on the footrest (only if the rider can push with them), trunk muscles | small for an able-bodied rider who braces; **much larger for a rider who cannot brace** |
| Launch 123 | body left behind, CoP y down, reads "slow" | the backrest | small for everyone |
| Turn 125 | body thrown outward, CoP x out, reads "stop turning" | nothing much: armrests, trunk muscles | the largest of the three |

So **userWeight is a poor predictor and CoM height and bracing are what matter**. A heavy rider and a light one of the same build need the same gains; a tall rider who sits upright and cannot brace needs much bigger ones.

What the firmware does with it: `y_used = y − 97·decel + 123·accel`, `x_used = x − 125·alat` (fade and caps in `brake_lean_comp.h`). The setting that cancels the false lean equals the rider's gain. Set too low, the false lean survives (stops get eased off, turns pulse). Set too high, it feeds itself: slowing reads as a back lean and slows the chair more, or a turn holds itself.

### What the chair measures today

| Quantity | Measured? | How |
|---|---|---|
| CoP x, y (before compensation) | yes | four load cells, `DBG COP`, 20 Hz over Bluetooth, 50 Hz on the SD card |
| Plate total | yes, in counts | not kg: it moves with the empty-plate baseline and the feet (Mason's calibrations ranged 646 to 1538 in one day) |
| userWeight column | yes, in counts | mean of the floors at calibration; tells riders apart (Mason ≈ 650, tonight's big rider ≈ 850 to 970) |
| Forward speed and acceleration | yes | VESC wheel RPM at 50 Hz; the firmware's 90 ms low-passed acceleration is in `DBG BLC` |
| Yaw rate | yes | VESC gyros (`DBG SLIP`, since 2026-12-05 12:33) and wheel-speed difference (track 0.94 m) |
| Lateral acceleration | derived | speed × gyro yaw, as the firmware does |
| Settings in force | **no** | not logged anywhere; recovered for this study from the Claude session transcripts and the `DBG BLC` shift/decel ratio |
| Rider mass in kg, CoM height | no | |
| Trunk angle or motion | no | no IMU on the rider |
| Footrest and backrest loads | no | |
| The rider's intent | no | this is the whole problem |
| VESC raw accelerometer | read, not logged | used only to find "up"; logging it would give acceleration and chair pitch without the wheel filter |

## 2. Why a plain fit fails, and the estimators

In LEAN the measured CoP is intent plus false lean, and the intent causes the acceleration. A forward lean speeds the chair up, so CoP y and acceleration rise together. A plain regression of y on acceleration therefore reads a positive slope where the body's true slope is negative. On every real ride it came out with the wrong sign (table below, "naive").

`tools/lean_comp_fit.py` has five estimators. Each was checked against a simulated chair and rider whose gains are known (`simulate()`: rider intent, a first-order body sway, the firmware's 90 ms acceleration filter, 100 ms lean-to-wheel delay, 3 m/s² limit, 30% radio loss).

| Estimator | Data it needs | Simulation (truth 0.40 / 0.25 / 0.60) | Verdict |
|---|---|---|---|
| **still**: steady-state regression while the rider sits still and the chair drives itself | REMOTE driving with a seated rider | 0.39 / 0.24 / 0.60 from 3 min; within 5% for bodies from 0.15 to 0.8 with a 0.12 s sway, and independent of the comp in force; braking reads 18% low for a slow 0.3 s sway (the scripted stops are short) | **The one to use.** No such ride exists yet. |
| **dither**: the firmware adds small random pulses to the wheel targets, used as an instrument | a firmware change (proposed `DBG DITHER` line) | turn 0.48 to 0.74 across seeds; forward −0.84 to +2.5 | turn only; forward pulses of ±0.25 m/s are swamped by the rider's leaning |
| **arx**: closed-loop prediction-error fit on ordinary riding, read 250 ms into a step | any LEAN riding | turn reads 60 to 100% of the truth and separates a 0.3 body from a 1.2 body on every seed; brake and launch do not separate a 0.15 body from a 0.6 body | **turn, for ranking riders**; brake and launch, no |
| **naive**: plain regression | any | brake −0.35 for a true +0.40 | wrong by construction |
| **events**: onsets of hard brakes and launches, a line per event | any | erratic | wrong-signed on all real rides: riders are still ramping their lean through the first 250 ms, and 20 Hz is too coarse to see past that |

Why the arx fit works at all: the wheels answer a lean 150 to 250 ms later (measured on 203 brake onsets in Mason's game: the lean starts moving 250 ms before the wheels, the command 150 ms before). Acceleration up to one step ahead was therefore set by leans the model already holds, and the body's reaction is what remains. It still struggles fore-aft because forward acceleration is almost a pure function of the rider's past lean, which leaves little independent variation to fit. Turning has more: the lateral acceleration is speed times yaw, and speed comes from the other axis.

Why the 250 ms point and not the steady state: past about 200 ms the rider's own deliberate correction (sitting up once the chair has slowed) looks exactly like the passive throw. The steady-state number is printed as an upper bound.

## 3. Results on the real logs

`python -X utf8 tools\lean_comp_fit.py LOG --from .. --to ..`, arx read at 250 ms (80% bootstrap range in brackets where given). The braking gain in force is read back from `DBG BLC`; the others come from the session transcripts. 12/05 is all Mason. On 12/08: Mason until 19:09; a rider calibrated at 19:12 (userWeight 851) and rode while the Bluetooth link was down (19:12 to 19:18, **no data**); Caleb mostly sat, 19:18 to 19:30; a much bigger rider rode from 19:31 (userWeight 847 to 968, possibly the 19:12 rider) and was hand-tuned live.

| Rider, window | In force 97 / 123 / 125 | arx brake | arx launch | arx **turn** | naive turn |
|---|---|---|---|---|---|
| Mason 12/05 10:31–10:58 | 0.1 / 0.3 / 0 | 0.16 | 0.29 | 0.23 ¹ | −0.58 |
| Mason 12/05 10:59–11:49 | 0.2 / 0.2 / 0 | 0.28 | 0.27 | 0.29 ¹ | −0.42 |
| Mason 12/05 11:52–12:32 | 0.2 / 0.2 / ≈0.235 ² | 0.07 | 0.29 | 0.20 ¹ | −0.31 |
| Mason 12/05 12:33–16:22 (86 min rolling) | 0.2 / 0.2 / 0.235 (0.15 for 12:48–13:36) | 0.19 (0.17–0.20) | 0.18 (0.16–0.19) | **0.31** (0.28–0.33) | −0.34 |
| Mason 12/05 20:38–21:12 (180s, pivots) | 0.2 / 0.2 / 0.235 | 0.35 | 0.12 | 0.45 | −0.30 |
| Mason 12/08 18:12–18:30 (cold pack) | 0.2 / ? / ? | 0.16 | 0.27 | 0.63 | −0.35 |
| Mason 12/08 18:36–19:09 (a real game) | 0.2 / ? / ? | 0.21 (0.18–0.24) | 0.20 (0.18–0.23) | **0.38** (0.32–0.47) | −0.30 |
| Big rider 12/08 19:31–19:46 (3.2 min rolling) | 0.3 / 0.25→0.35 / 0.3 ³ | 0.31 (0.21–0.40) | 0.21 (0.17–0.27) | **1.51** (0.78–1.79) | −0.56 |
| Caleb 12/08 19:18–19:30 (0.8 min rolling) | 0.2 / ? / ? | — | — | — (too little) | |

¹ Before 12:33 on 12/05 there was no gyro line, so yaw comes from the wheels, which a slipping inside wheel inflates. That lowers these turn numbers. ² 0.15 on the old 0.60 m track estimate, the same as 0.235 on the measured 0.94 m. ³ Set by the tuning thread at 19:32; launch went to 0.35 at 19:41.

How to read the table:

- **Mason's turn gain is 0.3 to 0.4** on the gyro rides (12/05 afternoon, the game), and the hand-tuned setting is 0.235 under a firmware cap of 0.3. The arx reads low in simulation, so his true throw is probably above the cap. That agrees with the comment in `brake_lean_comp.h`: the gyro showed 0.33 in per m/s² on 12/05, and turns held for 10 s still pulsed. He also could not feel a difference between 0.15 and 0.235, which fits a gain that is too low either way.
- **The big rider's turn gain is about 1.5, four to five times Mason's.** Even the bottom of its 80% range is twice Mason's. With the firmware capping the gain at 0.3 and the shift at 1.0 in, his turn cannot be compensated on this firmware whatever is typed in. That is consistent with "unusable", but not proven: he rode gently (top speed about 1.25 m/s) and only 3 minutes were logged.
- **The braking and launch numbers happen to land on Mason's hand-tuned 0.2 / 0.2, and the big rider's braking (0.31) matches the 0.3 the tuning thread chose. Treat that as coincidence.** In simulation this estimator cannot tell 0.15 from 0.6 fore-aft. The numbers are printed, but they must not be used to set a chair.
- **The naive fit is wrong-signed on every ride.** That is the closed-loop bias, and it is why a "just regress it" firmware feature would make chairs worse.

How much riding (12/05 afternoon cut into chunks, arx turn at 250 ms, p10–p90 across chunks): 3 min 0.23–0.73; 5 min 0.27–0.64; 10 min 0.38–0.54; 20 min 0.40–0.54. Beyond 10 minutes it barely tightens, because the mix of manoeuvres changes more than the noise shrinks. On Bluetooth data only 37 to 46% of rolling steps can be used, because a row needs 0.6 s of telemetry with no gap. The SD card's 50 Hz with nothing dropped would make every step usable at 2.5 times the rate.

### What the SD log would need for this

`src/sd_log.h` already has CoP x/y, wheel RPM with age, yaw from both gyros and mode, which is enough for every estimator here. What it lacks:

1. **The settings in force.** Write a text line with 97, 123, 125, 124 and reach 92–95 at boot and on every change. For this study they had to be dug out of chat transcripts.
2. **Continuous writing.** The DISARM-only writer keeps about two minutes of LEAN in RAM and drops the oldest, so most of tonight's 33-minute game is not on the card. (An always-on rolling log is being built in another thread.)
3. **A fit-run marker.** A `DBG EVT fit start/stop` from the button gesture or the laptop script, so the tool finds the sit-still run without a clock window.
4. Optional: the VESC accelerometer (x, y) and the firmware's filtered acceleration and three applied shifts per sample (all rebuildable from 1, but cheaper to read).
5. If dither is ever built: the pulse values (`DBG DITHER ms dv dw`, already parsed by the tool).

## 4. Court procedure (proposed)

The safest version keeps the rider still and lets the chair move. It can be done on today's firmware: REMOTE already takes left/right wheel targets over Bluetooth (`0x01` packets) and drops to zero after 100 ms without one. A laptop script would drive it. **Not built**, and it commands motors, so it must be agreed before it runs.

1. **Set up (DISARM).** Rider in the chair as they will play: same strapping, feet on the footrest, hands where they keep them. Regen set (111), reach checked. A short calibrate press for neutral.
2. **Ten seconds still in DISARM.** The tool measures how still this rider can sit. That sway is the noise floor.
3. **Straight line, about 25 m (half court), in REMOTE, rider still on purpose:** speed up to 1.5 m/s at about 1 m/s², cruise 3 s, brake to a stop at about 1 m/s². Three times, then three times at 2 m/s². About 60 s of driving.
4. **Circles, rider still:** 1.5 m/s at 0.6 rad/s (about 0.9 m/s² sideways, a 2.5 m radius) for 8 s each way, then 2 m/s at 1 rad/s (2 m/s²) for 8 s each way. About 40 s.
5. **DISARM. Fit on the laptop.** The tool prints the three gains with ranges and a next step limited to 0.1 per setting and to the firmware's ranges. Charles applies them in DISARM and reads them back.
6. **Two minutes of normal riding in LEAN** with the new values. Ask for the rider's feel. If any fit was more than 0.1 away from the value in force, repeat from step 3: one step per pass.
7. **Save the rider's values** in their rider file (section 5).

**What has to be true for the self-driving part to be safe:**

- Hard limits in the script: at most 2 m/s, 2 m/s² and 1 rad/s, under the knob's speed cap.
- A dead man: the operator holds a key and releasing it ends the script. Link loss already zeroes the targets (the 100 ms REMOTE timeout).
- The rider knows exactly what comes next. Count down every phase.
- A spotter walks alongside, on a clear court.
- The rider can always press DISARM. An automatic abort when the rider leans hard would be a new stop condition; under the no-new-shutoffs rule it may only log `would-disarm` until it has a clean record.
- **For a rider who cannot brace (Parker): start at half the accelerations above.** His throw will be the largest the chair has seen, and he has no legs to catch it.

**Without the self-driving part,** a few minutes of circles and S-turns both ways at two speeds give the turn gain with the arx fit (rough, about ±30%). Nothing in ordinary riding gives braking or launch.

## 5. Firmware design (proposed, not built)

**Where the fit runs:** on the laptop first. The tool exists, the fit is small, and a person sees the numbers before anything changes. Later the still fit could run on the Teensy: it is a handful of running sums per regime, a few hundred bytes of RAM, solved in DISARM. A button gesture (for example a triple tap on CAL in DISARM) would start the scripted run and an LED would show its progress. It would only ever propose values, never apply them on its own.

**Storage:** the EEPROM is full (5 bytes unreserved; profiles at 408 of 415 bytes; the tuning store has 14 bytes free). Per-rider gains therefore go on the SD card: a `RIDERS.TXT` with one line per profile slot (name, 97, 123, 125, date, how the values were fitted), read at boot and on a profile change, plus a laptop copy in `tools/riders/`. If the card is missing, the values in force stand. Note that 123 and 125 sit in the global tuning store today, so turning the profile knob changes 97 but not those two. Per-rider values need that fixed.

**How it avoids making a chair worse:**

- **One step at a time:** a fit moves a gain at most 0.1 from the value in force, within the setting's range (`propose()`). A rider converges over a few passes, each one ridden.
- **Only fits that are sure:** propose only when the 80% range is narrower than about 0.15 and each regime had at least 20 s of steady acceleration. Otherwise say "not enough data".
- **Never while moving:** values change only in DISARM, after the operator confirms, then read back.
- **A way back:** the rider file keeps every previous set. `revert` restores the last one; "restore defaults" restores the conservative start (brake 0.2, launch 0.2, turn 0.2).
- **The caps stay:** `MaxLateralGain` 0.3 and the 1.0 in shift caps stay as they are. If a fit says a rider needs more, as the big rider's 1.5 does, the tool flags it. Raising a cap is a firmware change to test on its own, one change per ride.
- **Logged:** each fit as `DBG EVT fit-result b= l= t= range= n=`, and each applied change as the existing settings event plus the values.

**What to build first:**

1. The settings line in the log and the always-on SD log (item 1 is small; item 2 is under way). Without them no fit can be checked afterwards.
2. A laptop script for the sit-still run over REMOTE (steps 3 and 4). It needs no firmware change, only agreement to command the motors that way. Run it once with Mason and compare with his hand-tuned values, the first real test of the method.
3. Rider files on SD, keyed to the profile knob, with 123 and 125 made per-profile.
4. Only then the on-chair button gesture.

## 6. What this study could not verify

- **No sit-still or REMOTE ride exists in any log.** The estimator that works is validated only in simulation, and the simulator is simple: a first-order body, no wheel slip, a rider who sways only 0.1 in.
- **The 12/08 rider for whom it was unusable** rode while the Bluetooth link was down (19:12 to 19:18). Whether the 19:31 big rider is the same person is unknown; their userWeight (851 and 847) suggests so. The SD card logs from tonight were not pulled and not read.
- **Settings 123 and 125 in force on 12/08 before 19:31** are not in the log; 0.2 and 0.235 are the defaults since 12/05.
- **The live log was still being written.** Results for 19:31 onward use a copy taken at 19:46.
- **Hand-tuned values are not ground truth.** Mason's turn setting sat under a 0.3 cap that was set from a measurement (0.33) made the naive way.
- **The arx numbers are biased.** Turn reads low by up to 40% in simulation; braking and launch from ordinary riding are not identifiable at all.
- The sign and scale of the VESC gyro yaw were taken from the firmware, which already uses them.
