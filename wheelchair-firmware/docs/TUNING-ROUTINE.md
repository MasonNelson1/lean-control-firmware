# Rider tuning routine

Run this every time someone new sits in the chair. It takes 20 to 30 minutes.
You need the dashboard on a laptop next to the chair, open at **Rider tuning**
in the left-hand menu, and a straight run of about 15 m with room to turn.

The page walks these same steps. For each step it shows the one setting, its
value read back from the chair, the score of the last attempt and every attempt
so far. At the end it saves the rider's values to a file named for the rider.

Written 2026-12-08 for firmware build `8512b7dc` (`charles/regen-7p5`). Code:
`debugViewer/tuning.js` (the page) and `debugViewer/tuning-score.js` (the scores).

## The rule at every step

1. Ask for **DISARM**, and ask the rider to stay there.
2. Change the one setting. The page sends it, retries until the chair
   **acknowledges** or **refuses**, reads it back, and saves it. The page will
   not send anything unless the chair reports DISARM.
3. Wait for the green **READY** box ("97 = 0.25, read back from the chair").
   Until it says READY, say "not ready" out loud.
4. Rider goes to LEAN and does the maneuver. The page scores it when they come
   back to DISARM.
5. Same maneuver again with the next value. **One setting per ride.**
6. When the rider likes it and the score agrees, press **Keep this value for
   the rider**, then **Next**.

If the rider and the number disagree, believe the rider and write down why.

## Before you start

- Power on, wait for the regen raise, check `chair_status.py` says
  `Regen limit 7.5 A (read-back L/R 7.5/7.5)`. The regen limit (111) is not part
  of tuning. The page never sends it, and a rider file never carries it.
- Connect the dashboard: **Bluetooth**, or **Bluetooth via Claude's tap** when
  the tap is logging (the HC-06 takes one connection).
- Type the rider's name at the bottom of the page.
- **Rider you have tuned before?** Load their file (Choose File), press
  **Read all from chair**, then **Send rider file to chair** in DISARM. Skip to
  the step you want to check.

## The steps

| # | Maneuver | Setting | Score (better) | Guard |
|---|---|---|---|---|
| 1 | Sit still | Deadzone (91) | Stray command, % (lower; 0) | wobble vs deadzone |
| 2 | Lean to each limit | Reach 92–95 | Reach F/B/L/R and spread between two calibrations (match) | calibration rejected |
| 3 | Creep at walking pace | Forward curve (30) | Creep ripple, RPM (lower) | stuck at zero, % |
| 4 | Launch straight ×3 | Launch compensation (123) | Launch sag, % of the ask (lower) | self-push = 0 |
| 5 | Launch and stop straight ×3 | Braking compensation (97) | Stop rebound, RPM (lower) | self-brake = 0 |
| 6 | Steady cruise | Forward smoothing (70) | Forward rocking, RPM (lower) | forward lag, ms |
| 7 | Slow turn each way | Turn curve (31) | Turn variation, % (lower) | left/right within 20% |
| 8 | Circle at speed each way | Turn compensation (125) | Turn dropouts per 10 s (lower) | rider can end the turn by sitting up |
| 9 | S-turns at speed | Turn max rate (121) | Turn lag, ms (lower) | turn slew (jerk) |
| 10 | 180 each way from a roll | Pivot spin speed (128) | Time to 180, s (lower) | |
| 11 | 180s again | Pivot lead limit (130) | Forward drift, cm (lower) | time to 180 |

The order matters: reach scales every lean, so it comes before anything that
is judged by feel; the forward settings come before the turn settings.

### 1. Sit still

- **Setting:** Deadzone (91), inches. Default 0.25.
- **Do:** rider sits upright and engaged; hold CAL for 1 s (neutral). Then sit
  still in LEAN for 10 s, hands off the wheels. DISARM.
- **Notice:** the chair must not creep or twitch.
- **Score:** *stray command*: % of the time the lean asked for any speed or
  turn. Better is 0. The page also shows the *wobble*: the 95th percentile of
  how far the centre of pressure moved from neutral, sideways and fore-aft.
- **Move it:** if the chair moves by itself, recalibrate first (CAL press). If
  it still moves, raise 91 by 0.05 until stray is 0, and no further: every 0.05
  in of deadzone is lean the rider has to spend before anything happens.

### 2. Lean to each limit (reach)

- **Setting:** Full lean forward / back / left / right (92–95), inches.
- **Do:** reach calibration: hold CAL past 4 s (the CAL LED blinks fast), lean
  as far as comfortable forward, back, left, right, release. It ends in DISARM.
  Do it twice.
- **Notice:** the two calibrations should give about the same reach.
- **Score:** the reach each calibration produced, the reach before it, and the
  rider's peak lean in each direction. The firmware sets reach = 0.85 × peak,
  left and right both from the smaller side; on 12/08 the page's peaks
  reproduced the firmware's reach to 0.02 in. Better: the two calibrations
  within 0.3 in of each other.
- **Rejected:** if the reach does not change, the firmware refused the
  calibration (every direction must reach 1.2 in). The page says which
  direction was short. On 12/08 the third rider's calibration was refused four
  times; their back lean never passed 0.1 in.
- **Pin it.** A reach calibration is **not kept after power-off**
  (`docs/CONTROL-SYSTEM.md` known issue 1; seen on 12/08: the 18:16 reach was
  gone after the 18:22 power-on). Type the four values you want into the page
  and Send: that writes them and saves them.
- **Read it back before every ride you compare** (`WHERE-WE-ARE.md`, "the trap").
  For the same rider the reach moved between 1.3 and 2.8 in from one
  calibration to the next on 12/02 and again on 12/08 (18:13–18:16: forward
  1.29–2.60, back 1.11–2.83).

### 3. Creep: walking pace and slower

- **Setting:** Lean forward response (30), the curve's knee (x, y). Default
  0.5, 0.25 (a square law).
- **Do:** three times: walking pace forward for 3 s, then stop. Then roll 2 m
  as slowly as possible.
- **Notice:** can the rider hold a slow, even speed? Does the chair surge or stall?
- **Score:** *creep ripple*: the wheel speed's wobble around its own 0.5 s
  average while asked for under 15 RPM (`lowspeed_report.py`'s ripple). Lower
  is better. *Stuck at zero*: share of the creep with the wheels not turning
  although the rider asked to move (the VESC holds nothing under 5.2 RPM). The
  page also shows how much of the forward reach walking pace takes.
- **Move it:** knee y in steps of 0.05. Higher y (0.5, 0.3) = more speed for a
  small lean; lower (0.5, 0.2) = finer at walking pace.

### 4. Launch straight

- **Setting:** Launch lean compensation (123), inches per m/s². Default 0.2.
- **Do:** three launches from standstill to jogging speed, straight: lean and
  **hold the lean for 2 s**, then hold the speed for 3 s. Slow down gently.
- **Notice:** does the chair surge then sag (too little)? Does it keep pulling
  after the rider sits back (too much)?
- **Score:** *launch sag*: in the first 1.5 s, the most the asked speed falls
  from its peak while the wheels are still speeding up, as a share of that
  peak. The rider's body is left behind as the chair accelerates, which reads
  as "slow down". Lower is better.
- **Guard:** *self-push* must stay 0: the launch compensation alone made a
  real "go" (10% of full speed or more) out of a lean that asked for nothing.
- **Move it:** sag over about 20%: up 0.05. Any self-push: down 0.05.

### 5. Launch and stop in a straight line

- **Setting:** Braking lean compensation (97), inches per m/s². Default 0.2.
- **Do:** three times: launch to half speed or more, then lean back and hold
  it until the chair stops, straight.
- **Notice:** does the brake ease off mid-stop (too little)? Does the chair
  brake by itself on small slowdowns (too much)?
- **Score:** *stop rebound*: in a stop from 1 m/s or more that goes all the
  way down, how far the asked speed climbs back up from its lowest point while
  the chair is still rolling (RPM). Braking throws the body forward and reads
  as "go" (12/01: 155 → 46 → 118 RPM). Lower is better.
- **Guard:** *self-brake* must stay 0: rolling and slowing, the measured lean
  asks for a real "go" and the compensated one (`DBG BLC yc`) asks for nothing.
  That is the 12/02 failure (0.3 braked the chair to a stop by itself 47 times).
- **Move it:** rebound over about 15 RPM: up 0.05. Any self-brake: down 0.05.

### 6. Steady cruise

- **Setting:** Forward smoothing, low-speed time constant (70), seconds.
  Default 0.15.
- **Do:** twice: cruise straight at a steady speed for 5 s, ease a little
  faster, then a little slower.
- **Notice:** does the chair rock back and forth with the rider? Does it feel late?
- **Score:** *forward rocking*: the asked speed's swing around its own 1 s
  average while rolling straight (RPM; E16's rider–chair rocking). Lower is
  better. The page also shows the *forward lag*: the delay that best lines the
  wheel speed up with the ask (`lowspeed_report.py`'s lag); compare it between
  attempts.
- **Move it:** in steps of 0.03 s. Smoothing adds delay, and delay made the
  rocking worse on 12/02; prefer less.

### 7. Slow turn each way

- **Setting:** Lean turning response (31), the curve's knee. Default 0.35, 0.2.
- **Do:** a walking-pace circle to the left, then one to the right, about 3 s each.
- **Notice:** can the rider hold an even, slow turn? Do both sides feel the same?
- **Score:** *turn variation*: how much the turn command wanders within a held
  turn (standard deviation over mean, %). Lower is better.
- **Guard:** left and right turn rates within 20%. If not, check the side
  reach (94, 95) and the neutral before touching the curve.
- **Move it:** knee y in steps of 0.05. A square law (0.5, 0.25) felt "awful"
  on 12/02.

### 8. Circle at speed each way

- **Setting:** Turn lean compensation (125), inches per m/s². Default 0.235,
  firmware cap 0.3.
- **Do:** circle at speed (1.5 m/s or more) for 5 s to the left, then to the right.
- **Notice:** is it a smooth circle, or a polygon that keeps letting go of the
  turn? **Ask: can you still end the turn by sitting up?**
- **Score:** *turn dropouts* per 10 s of held turn: the turn command falls
  under 40% of its median and comes back over 60%. Lower is better.
- **Guard:** the sit-up question. If the rider cannot end the turn by sitting
  up, step 125 down at once.
- **Move it:** dropouts: up 0.03 (never over 0.3). Turn holds itself: down.
- The page shows a body-throw estimate (CoP x against lateral acceleration
  within each turn). Do not tune on it: the rider steers by leaning, so their
  own lean moves with the turn too. On 12/05 and 12/08 it came out anywhere
  between −0.15 and 0.8.

### 9. S-turns at speed

- **Setting:** Turn max rate (121), RPM/s. Default 120.
- **Do:** S-turns (slalom) at speed, five swings or more.
- **Notice:** does the turn arrive late, or is it jerky?
- **Score:** *turn lag*: the delay that best lines the wheels' turn up with the
  asked turn (ms). Lower is better. *Turn slew*: the 95th percentile of how fast
  the wheels' turn changes (RPM/s); it climbs when it gets jerky.
- **Move it:** in steps of 20. 120 felt great on 12/02; 200 and 400 were jerky.
  Turn response time (120) uses the same S-turns if it ever needs moving; the
  page records it with this step.

### 10. 180 each way from a roll

- **Setting:** Pivot spin speed (128), RPM. Default 62 (52 = no extra).
- **Do:** roll at walking pace, then turn 180 to the left. Again to the right.
  Twice each.
- **Notice:** fast enough to beat a defender? Does it snap in?
- **Score:** *time to 180*: from the asked turn passing 25 RPM to the chair
  having turned 180°, heading from the VESC gyros where `DBG SLIP` has them,
  else the wheels. Lower is better, as long as the rider stays in control.
- **Move it:** steps of 5.

### 11. 180s: drift toward the defender

- **Setting:** Pivot lead limit (130), RPM. Default 10 (20 cut into the
  defender on 12/05).
- **Do:** the same as step 10.
- **Notice:** how far does the chair travel forward while it turns?
- **Score:** *forward drift*: how far the middle of the chair moved along its
  starting direction during the 180 (cm). Lower is better, as long as the time
  to 180 does not climb.
- **Move it:** steps of 5. Lower holds the forward wheel back harder.

The other pivot settings (126 turn carry speed, 127 crawl pivot speed, 129
pivot turn rate, 131 and 132 pivot drift) are not rider-specific as far as we
know. Leave them at their defaults.

## At the end

- Every step should have a ✓ in the step list. Press **Read all from chair**:
  the Chosen column must match the chair column (a difference is marked).
- **Export rider file.** It is named `lean-rider-<name>-<date>.json` and holds
  the chosen values (and, for steps not chosen, what the chair held), the
  firmware build and the rider's weight reference. It never holds 110 or 111.
- Write the session into `../experiments/README.md` like any other test.

## What survives a power-on

Checked in `src/main.cpp` on build `8512b7dc` and in the 12/05 and 12/08 logs.

| Settings | Kept across a power-on? | How it can still be lost |
|---|---|---|
| 91, 30, 31, 70, 97 | Yes: EEPROM main bank. Auto-saved 2 s after a change in DISARM; the page also sends Save straight after each change. | A stored profile picked by the profile knob at power-on replaces them (a "profile slot=" event in the log). Restore Defaults. |
| 92–95 reach | **Only when pinned** (written over Bluetooth, which the page follows with Save). A reach calibration alone is lost at power-off: the firmware's save after a calibration writes nothing (known issue 1). | As above, and any new reach calibration. |
| 123, 125, 120, 121, 128, 130 (and 112, 113, 122, 124, 126, 127, 129, 131, 132) | Yes: the separate "live tuning store" (main.cpp `saveTuning`). Written 1 s after a change, in DISARM or in LEAN with both wheels still. 12/08 18:23 boot: `tuning-loaded n=15`. | A firmware flash that raises `TUNING_GENERATION` puts all of them back to their code defaults (12/05 16:14: `tuning-loaded n=0`). A power-off within 1 s of the change. |
| 111 regen limit | No: 7.5 A is set by the firmware at every power-on. Not part of tuning. | |

The settings storage is 408 of 415 bytes per profile, which is why the newer
settings live in the tuning store; the brief this page was written for said
112, 113 and 120–131 could not be saved at all, which was true until
2026-12-05 15:00.

**After every power-on (or every flash):** connect, Rider tuning, **Read all
from chair**. If anything differs from the rider's file, **Send rider file to
chair** in DISARM and wait for "All n acknowledged, read back and saved". The
page shows NOT READY after it sees the chair restart (`DBG BOOT` with a small
uptime, or `tuning-loaded`) until that check has passed.

## How the scores were checked

`node debugViewer/tuning-replay.cjs <tap log>` runs a log through the same
scoring, one block per stretch in LEAN (`--step brake --set 97=0.2` to narrow
it). Run on `logs/live/2026-12-05-*.csv` and `2026-12-08-*.csv`:

- Stops, launches, held turns, S-turns and 180s are found in ordinary riding.
  Free riding is not the routine: each score means most from its own
  maneuver, ridden as written.
- Self-brake at 97 = 0.2 (12/08, first rider, 42 minutes in LEAN): 3 episodes.
  A looser rule (any crossing of the dead-zone edge) gave about 100 per 10
  minutes for the same rides, so the rule asks for a real "go" (10% of full
  speed) turned into nothing.
- Reach: the peaks reproduce the firmware's reach to 0.02 in; the third
  rider's four refused calibrations are found.
- Body-throw estimates from free riding are shown with their ± and never used
  as a guard: they swing too much (turn: −0.15 to 0.8 in per m/s²).

Not checked without the chair: the page's link handling on the real HC-06 (it
is tested against the dashboard's mocked serial port, including a lost reply),
and any score on a ride that followed this routine.

## Firmware that would make this better (not built)

- Fix known issue 1 (`settings::persistence.refreshDirty()` at the top of
  `saveSettingsToActiveProfile`), so a reach calibration is kept.
- Add the launch shift, the turn shift actually applied, and the yaw source
  (gyro or wheels) to `DBG BLC`. Self-push and the turn scores now recompute
  them from the acceleration and the setting.
- A `DBG EVT` line when the settings in RAM differ from what is stored (or a
  hash of the tuning values in `DBG SYS`), so the page can tell after a
  power-on, without reading every setting, that the chair is not on the
  rider's values.
