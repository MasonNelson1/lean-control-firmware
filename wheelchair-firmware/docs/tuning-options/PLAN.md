# Tuning plan after 2026-12-08

Written overnight after the court session of 2026-12-08, from the SD logs, the
hand demonstrations and four option studies. Nothing in here has been ridden
unless it says so. The numbers under "predicted" come from replaying Mason's
recorded leans or from models fitted to the logs; they rank options, they do not
promise feel.

The data, the hand targets and the evening's changes: `logs/sd/README-2026-12-08.md`
(local) and `experiments/README.md` E18 (branch `charles/session-writeup-1208`).

## The short version

1. **The chair was not slow to obey. It was barely being asked.** Leaning back
   against a backrest moves Mason's weight a third of the back reach at most, the
   square-law curve turns that third into a ninth, and while the chair is stopping
   his body is thrown forward and the reading sits at zero. Three builds on
   12/08 strengthened brakes and smoothing, downstream of that.
2. **Spins start late because two rules from 12/05 fight.** The pivot drift asks
   the chair to back up at 14 RPM for the way Mason sits, and the lead limit then
   holds the wheel that should go forward at that speed for 0.17 s. After that the
   turn-in rate (120 RPM/s) is slow until the lean is deep.
3. **Pivots throw him about because nothing corrects for the spin.** Spinning up
   swings his upper body 0.7-1.1 in against his own lean, and in a far side lean
   the forward reading is his posture, not a command (it jumped between 0 and 1
   up to 296 times a minute).
4. **There is a physical floor.** The chair and rider are about 168 kg. 24 A of
   braking per wheel is about 1.7 m/s2, against 2-3.8 by hand. On a reversal the
   front casters have to swing round: the wheels sit within 3 RPM for 0.3-0.7 s
   while the motors push 6-22 A. No software reaches the hand's 0.1 s at zero.
5. **Several things believed about 12/08 were wrong.** Back reach 1.35 in and
   smoothing 0.08 s were lost at the first power-off and never ridden. The pivot
   lead limit stayed at 10 all evening. Regen sat at 3 A for 16.5 minutes of the
   game. Settings that arrive by flash, and reach calibrations, are not written to
   permanent storage (the fix is one line and is in Option A).

## What the simulator says (added 23:40, after the twin finished)

`tools/twin.py` on branch `charles/chair-twin` runs the firmware's own `main.cpp`
on the laptop against a chair, motor and rider model fitted to the 12/08 logs.
Replaying the same leans as the ridden builds it lands within 0.03-0.14 s of the
chair on stops, back-ups from a standstill and hard stops. Spin rates are off by
15-20% either way, and it scores a faster build with the lean Mason used on the
slower one. Use it to rank changes, not for absolute numbers.

| Never-ridden change | Twin, against the build on the chair (fixes 3) |
|---|---|
| Fixes 4: forward smoothing in a side lean | almost no change in any score |
| Fixes 5: reverse curve 1.2 | top reverse 0.69 -> 1.47 m/s; near zero 0.72 -> 0.41 s; standstill to 0.5 m/s back 1.43 -> 0.83 s (likely overstated) |
| Fixes 6: pivot lead limit 30 | 90 degrees on the spot 1.52 -> 0.58 s; peak 149 -> 243 deg/s (hand 230-265); drift 2.35 -> 0.82 m |

So the two cheapest changes in ride 0 and ride 1 are also the two the twin
rates highest. Score any build with
`python -X utf8 tools	win.py score --build <name or commit> --vs fixes3`.

Three things it turned up that change the picture:

- **The slow-turn "jolts" may be sensor glitches.** With single-frame
  wheel-speed glitches removed (a 5-frame median) the jolts in the events it
  checked disappear, and the VESC's speed reading does drop to zero for one
  frame in 1-4% of frames. So the jolt counts in E18 and in this plan overstate
  real wheel motion. Mason still felt jitter and the forward command still jumps
  in a far side lean (that is the command, not a wheel reading); what he felt
  has not been tied to a signal yet. Before tuning against "jolts per minute",
  filter the glitches and recount.
- **The two VESCs are configured differently:** `foc_openloop_rpm` is 1400 on
  the right and 700 on the left. Worth making equal on the bench before B0.
- **Corrections to numbers used elsewhere:** min ERPM 150 is 2.6 wheel RPM, not
  5.2, and below it the VESC shorts the motor, which is also why brake-current
  mode fades under about 0.5 m/s. `tools/lean_replay.py` matches the logged lean
  command within 0.01 on 70% of samples and the sent RPM within 1 RPM on 44%,
  not "reproduces" as first reported; the twin's own harness gets 94-98% and
  81-95%. Prefer the twin where both can answer.

## Before anyone rides

| # | What | Why |
|---|---|---|
| 1 | Repair the left idler pulley and inspect the list in E18 (fracture surface, left belt teeth, idler bracket, left wheel fixing, motor mount, the right idler) | The left drive came apart once at 18:16:41 already; when the idler broke cannot be seen in the data |
| 2 | Spin each wheel by hand, belt on and belt off, left against right | The left has drawn 10-30% more current on two separate days |
| 2b | Compare the two VESCs' motor configuration line by line and make them equal | `foc_openloop_rpm` is 1400 on the right, 700 on the left |
| 3 | Check the battery connector and its protection board | Two "regen trips" (19:27:08, 21:20:18) show the bus swinging 41-58 V with under 1 A of braking: the battery dropping off. Possibly also the restart at 18:37 |
| 4 | Decide on merging 12/08 into main | Main is still the morning's code. The Flash button, the SD log and 7.5 A regen all live on branches. Flashing a build older than fixes 3 re-seeds the 12/05 settings |
| 5 | A build with the settings-save fix on the chair, then one power cycle and a read-back | Until that fix rides, no flashed setting can be trusted to stay |

## The four options

Each is on its own branch off `charles/mason-fixes-6`, behind a switch that
defaults to off, with its own document here and its own ladder. They are layers,
not rivals, except where marked.

| | A: refine | B: torque through zero | C: yaw-rate turns | D: read intent |
|---|---|---|---|---|
| Idea | Keep the design, best settings | Teensy closes the wheel speed loop and sends current; B0 = VESC settings only | Side lean asks a spin rate, limited by yaw acceleration, checked by the gyros | Model the upper body as a pendulum and subtract it; one mechanism for compensation, reverse, side lean, standstill |
| Layer | Settings on every layer | Motor | Turn | Seat reading |
| Fixes | Reverse ask, spin start, storage bug | Fade of braking near zero, turn tracking lag (140 -> 40 ms) | 180 time, 180 from a roll, turn-in | Reverse ask, thrown-about in pivots, forward jumps in a side lean |
| Cannot fix | Time at zero, left into right, 180 from a roll | The ask; stop distance at today's current limits | Reversal through zero (24 A brake); the throw | How fast wheels obey; spin rate |
| Biggest risk | Low | A wrong current sign runs a wheel away: wheels-off sign check must pass first | More yaw acceleration, so more throw unless D is on | Gains come from closed-loop averages; reverse 2.7x stronger |
| Work to first ride | A flash | B0: two VESC writes and a bench run. Full: five bring-up steps | A flash | A flash; a new rider needs a sit-still ride |
| Overlaps | D replaces its lean knobs; B0 its VESC rungs | A's VESC rungs | A's lead limit and drift | A's compensation, reverse curve, side smoothing, hold |
| Branch | `charles/option-a-refine` | `charles/option-b-torque` | `charles/option-c-yaw` | `charles/option-d-intent` |

Predicted against the hand demonstrations (seconds unless marked):

| Move | Hand | Chair 12/08 | A | B0 / B full | C | D |
|---|---|---|---|---|---|---|
| Stop from 1.5 m/s | 0.45-0.85 | 1.4-2.1 | about 0.7 | 1.23 / 1.01 (model) | - | - |
| Time near zero in a reversal | about 0.1 | 0.45-1.1 | 0.35-0.5 | 0.13 / 0.22 for a 12 RPM ask | - | fixes the ask, not the wheels |
| Reverse ask 0.2 s after stopping | 0.5 m/s | 0.14 m/s | 3 of 5 back-ups reach 0.5 | - | - | 0.8-1.1 m/s in the first second |
| Top reverse | 0.8-1.7 m/s | 0.3-0.75 | about 1.5 | - | - | capped at 1.7 |
| 180 on the spot | 0.87-1.0 | 1.4-1.8 | 1.05-1.2 | 0.9-1.0 given a 62 RPM ask | 1.06-1.30 | - |
| 180 from a roll | 0.95-1.25, 0.5-1.6 m travel | carves 1.4-8.6 m | 1.6-2.0 | - | 1.06-1.41, 0.2-1.5 m | - |
| Left straight into right | about 1.0 peak to peak | not measured, "throws me" | 0.5+ at zero, jolty | turn lag 40 ms | 0.8-1.65 | swing-back +0.04 to +0.10 (was +0.15 to +0.25) |
| Forward jumps in a far side lean | - | up to 296 /min | 22 /min | - | - | 6 /min |

## Best guess: the path I would ride

One or two changes per ride, each with one number to read from the SD log, and
a baseline with the switch off in the same session whenever a switch goes on.
Every ride starts with the three-minute drill at the end of this page.

| Ride | Build | Why this, why now | Number to read | Now -> predicted | If it goes the other way |
|---|---|---|---|---|---|
| 0 | **All options off, stamp `edf37082`**: settings-save fix + reverse curve 1.2 + side-lean smoothing + pivot lead limit 30 | Storage first, plus the two changes the simulator rates highest. (Option A's rung 1 puts the lead limit back to 10 and scores worse on every spin, so it is not the first ride.) | Back-ups whose ask reaches 0.5 m/s within 0.2 s of stopping; spin: first 90 degrees | 0 of 5 -> 3 of 5; 0.7-1.0 -> about 0.6 s | Too eager backward: curve 1.32. Cuts into a defender: lead 20. Then power-cycle and check the settings stayed |
| 1 | **A rung 3, stamp `d626a8a5`**: adds pivot drift 10 and smoothing near standstill 0.08 s | Removes the rest of the 0.17 s the spin loses at the start; quicker off the mark | Spin: time until the forward wheel passes 10 RPM; back-up from rest: time to 0.5 m/s | 0.6 -> about 0.4 s; 1.03 -> about 0.75 s | No back-off from a defender: drift 15. Launch surges: smoothing 0.10 |
| 2 | B0 on the bench, then on the court | Most of the reversal gain for two VESC writes; the stop guard stays | Time near zero for a small ask; slow-turn jolts per minute | 0.45 -> about 0.15 s; jolts must not rise | Jolts rise or any fault: back to kp 0.012 |
| 3 | D on (stamp `1d3ece7e`; with A rung 3 kept under it if ride 1 was good) | The root cause: what the chair is asked | Stopped with a back lean (`copDy` under -0.5), the `speed` column | -0.06 -> -0.14 to -0.24 | Moves when he shoots: raise the back threshold. Turn hangs on after a spin: lower the yaw gain |
| 4 | C on, with D (stamp `0b874dea`) | Faster spins need D to cancel the extra throw | 180 on the spot; 90 degrees; travel in a 180 from a roll | 1.4-1.8 -> 1.06-1.30 s; 0.65-0.9 -> 0.55-0.70 s | Throws him: lower the yaw-acceleration limit (900 deg/s2) before touching D |
| 5 | B full with D (stamp `c2252085`), bring-up steps 1-5 | The last tenths at zero and a turn axis that follows 3x closer | Reversal dwell; stop from 1.5 m/s | under 0.3 s; under 1.1 s | Any sign-check failure: stop, do not ride |
| 6 | VESC brake limit 24 -> 32 A, bench first | The only way to a harder stop | Stop deceleration | 2.5 -> about 3.2 m/s2 | Any fault or regen trip: back to 24 |

Every build above is one command on branch `charles/options-integrated`:
`python -X utf8 tools\options_select.py <name>` writes the selection, prints the
stamp and the `flash_target.json` to use. Stamps for all ten combinations, and
the simulator's scores for each, are in `COMBINATIONS.md` there. A stamp changes
whenever any file in `src/` changes.

What the simulator says about the combinations (ranking only): D is clearly best
on reversals (near zero 0.41 -> 0.19 s; zero to 0.5 m/s back 0.76 -> 0.24 s). D+B
stops in 0.52 s, inside the hand range. D+C is the only one inside the hand range
for a 180 on the spot (0.86 s, drift 0.09 m).

Known rough edges between options: with B and C both on, C's 0.10 s lead is too
early for B's faster turn response; D does not yet use C's predicted yaw
acceleration; B0's two Teensy settings (112, 133) are put back to 24 A by any A
rung flash; and the simulator gives B alone a slower hard stop from 2.5 m/s
(1.88 s against 1.12 s) than B's own model did (1.00 s). Look at that last one
before anyone rides B.

## The other ways through, and when to take them

- **If time is very short (one session left):** rides 0+1 together, then B0.
  That is Option A's ceiling: stops and reverse reachable, 180 on the spot close
  (1.05-1.2 s), no fix for left-into-right or the 180 from a roll.
- **If Mason's top complaint stays "throws me about":** go to D before B0. D is
  the only option aimed at it.
- **If the top complaint stays "180s":** C straight after ride 1, with the
  switch-off baseline first, and accept more throw until D is on.
- **If D feels wrong** (hangs on, or reverse too keen): fall back to A's knobs,
  which D replaced. Do not run A's lean changes and D together.
- **If B0 raises jolts:** skip to B full, which removes the stop guard and hold
  brake whose on-off switching causes them, but only through its bring-up.
- **Inverted steering** (Brian: "much more natural") stays parked on
  `charles/invert-turn`. It reinforces a turn; D's yaw compensation is the piece
  that could make it workable. Not before the deadline.

Each option's own document has the knob and the log number for every complaint
("still slow", "grabby", "rocks me", "cuts in"). Use those once on a branch of
this path.

## For a new rider (Brian, Parker)

- Reach first. Brian's reach calibration was refused six times because his back
  lean never passed 0.1 in. With the save fix, a reach calibration now carries
  into the next ride: read it back before comparing anyone.
- Compensation is per body. Brian ended on 0.3 / 0.35 / 0.3 with the turn value
  at the setting's cap; a fit suggested about 1.5.
- With D, a new rider needs a sit-still ride (the chair drives a short script in
  REMOTE while the rider sits still) to get the pendulum numbers. Do not ride
  Parker on Mason's: he cannot brace and will be thrown furthest. Run his script
  at half the accelerations.
- The guided routine and rider files are on `charles/tuning-routine`; the
  automatic fit study is on `charles/auto-lean-comp`.

## Data still wanted

| What | How | Settles |
|---|---|---|
| Gyro at 50 Hz in DISARM | A telemetry-only change (it reads at 5 Hz there today) | Spin hand demos resolve a one-second turn |
| Quarter turn to a target, redone | From rest, a mark on the floor, stop on it, five each way | How a turn should stop (turn to the basket) |
| Defensive slide, redone | Record the backing up and the heading swings separately | What "stay in front" needs |
| Sit-still ride for Mason | The script from the auto-fit study, rider still | D's gains without his reactions mixed in |
| Left into right, ridden | Mason, five times, on any build | There is no clean example in his rides |
| A wheels-off bench run | `bench_report.py` | B0, B full, the 32 A brake limit |

## The drill, same every ride (about three minutes)

1. Power on, wait 15 s (the regen raise), CAL for neutral, no reach calibration.
2. Back up from a standstill, three times.
3. Roll at walking pace, then back up, three times.
4. 180 on the spot each way, three times; then left straight into right, three times.
5. 180 from a slow roll, three times.
6. Slow turns and spins for 30 s.
7. Sit still and go through shooting motions for 20 s.
8. One minute of free play. DISARM. Plug in: the Flash button pulls the card.

## Tools made overnight

| Tool | Branch | What it is for |
|---|---|---|
| `tools/lean_replay.py` | `charles/lean-replay` | What the chair would have been asked, on recorded leans, under other settings. Reproduces the logged commands |
| `tools/intent_replay.py` | `charles/option-d-intent` | The same for D's estimator |
| `tools/option_b/` | `charles/option-b-torque` | Wheel and motor model fitted to the logs; the torque loop against it |
| `tools/twin.py`, `tools/twin/` | `charles/chair-twin` | Closed-loop simulator with the firmware's `main.cpp` in the loop; scores a build against the hand targets in seconds. Method and limits in `tools/twin/README.md` |
| `src/options.h`, `tools/options_select.py`, `docs/tuning-options/COMBINATIONS.md` | `charles/options-integrated` | One branch with every option behind its switch; the build stamp and simulator score of each combination |

## What is not known

- Whether any of this feels right. Every prediction is open loop or from a model
  that has no rider in it.
- When the idler broke, and whether a loose idler made the belt springier
  without slipping.
- Why the chair restarted at 18:37.
- Which compensation values the chair holds now (settings writes are logged
  without their values).
- Whether Mason was leaning back at all in two of the three weak back-ups.
- How the settings carry to Brian and Parker.
