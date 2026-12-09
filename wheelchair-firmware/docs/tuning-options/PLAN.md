# Tuning playbook after 2026-12-08

Rewritten 2026-12-09 at Charles's request: "we should be able to iterate in a
couple of hours and land where we want, without the next agent getting tunnel
visioned." This page is a map and a menu, not a script. The team will not follow
it in order, and they shouldn't have to.

Canonical copy: `docs/tuning-options/PLAN.md` on branch `charles/options-integrated`.
A copy sits at `logs/sd/TUNING-PLAN-2026-12-08.md` in the main checkout. Edit the
canonical one and re-copy it.

## For the agent running the session: read this first

**Your job is the loop, not the plan.** The team rides, plugs in, and wants the
next build on the chair within minutes. The win is many fast, well-chosen
flashes, not one perfect one.

1. **Charles's and the rider's words outrank this page.** When a complaint comes
   in, find it in the cheat sheet below and act on it, even if that means
   jumping layers or skipping half the plan. Say in one line what you jumped to
   and why.
2. **Have the next build ready before they plug in.** While they ride, decide
   the next flash and the one after it. When they plug in, the Flash button pulls
   the SD card. Read one or two numbers, write `flash_target.json`, give them the
   stamp. Aim for under 5 minutes from plug-in to stamp.
3. **Two or three changes per flash is fine** if they act in different moments
   (for example one for back-ups and one for spins) and each has its own
   number. Don't stack two changes on the same moment.
4. **Bracket, then narrow.** Make a big move first (switch a whole option on, or
   move a knob 50%), then halve the step back toward what felt best. Small
   cautious steps are how a two-hour session turns into a day.
5. **Two-strikes rule.** If the same complaint survives two flashes on the same
   knob, the problem lives in another layer. Name the layer (the ask, the
   wheels, the turn, or the hardware) and move there.
6. **Every reply after a ride is three lines:** what changed, the number that
   moved (or didn't), and the next flash, plus one alternative that is off the
   path. Always show one road you are not taking, so nobody gets tunnel vision,
   you included.
7. **Feel beats the models.** The simulator is 15-20% off on spins. Every
   prediction here came from the logs, with no rider in the loop. If the rider
   says better and the number says worse, believe the rider and look for the
   number that agrees with them.
8. **Never block the session.** Builds and the simulator go in the background.
   Long analysis goes to a subagent. No chained test, build and upload
   commands.
9. **Keep the ride log** (`logs/sd/RIDE-LOG.md` in the main checkout, local). One
   row per flash: time, stamp, what changed, the number, the rider's words,
   verdict. When the team goes off-plan, this log is how everyone, including the
   next session, knows where the chair stands.

**The fixed rules.** These are Charles's own, not safety paperwork:
- Regen is 7.5 A per side, always.
- New checks only log. Nothing new may disarm or stop the chair.
- No pushing or merging to main without Charles's OK.

Everything else in this page (bench runs, one change per ride, hardware checks)
is advice. Charles decides.

## The loop runs through Pit Wall (from 2026-12-09)

Sessions run on the **Pit Wall** page (http://127.0.0.1:7788, code in
`tools/pitwall/`, skill "pitwall"). It is how Charles wants to iterate: the
team sees live data, taps radio-call marks, writes notes and presses **Send to
AI**. The agent answers on the page and puts each change on a card with three
parts: what changes, how it should feel in the game, and what to test. The team
applies a card with one button: flash over USB, or set over Bluetooth with
read-back. Every press wakes the agent's watcher, and everything lands in one
history aligned with the chair clock. Start it with
`python -X utf8 tools\pitwall\pitwall.py up` and arm `pitwall.py watch` under
Monitor. Everything below still applies; the page is just where it happens.
Prefer cards over writing `flash_target.json` by hand, so the team always sees why.

## The loop, mechanically

All builds come from one folder, the `charles/options-integrated` worktree:
`C:/Users/CharlesFriley/Projects/LEAN-tuning/wheelchair-firmware`

**Switch option combination (about 1 minute):**
`python -X utf8 tools\options_select.py <name>`. It prints the stamp and the
`flash_target.json` contents. Write that file to the main checkout at
`wheelchair-firmware\tools\flash_target.json`, then tell Charles the stamp.

**Change a knob (about 2-3 minutes):** edit the default, run `pio run` in the
background, read the stamp from `src/build_stamp.h`, then write
`flash_target.json`. How a knob reaches the chair depends on where it lives:

| Where the knob lives | Examples | What makes the new value win on the chair |
|---|---|---|
| Compiled constant | Reverse curve `LEAN_REVERSE_EXPONENT`, side-lean smoothing, D's `intent::Params`, C's yaw limits, B's torque gains, `src/options.h` | Just flash |
| Tuning store (settings 112, 113, 120-134) | Pivot lead limit and drift, pivot spin speed 128, reverse brake 133, standstill hold 134, hold brake 112 | **Also change `TUNING_GENERATION`** in `src/main.cpp`, or the chair keeps its stored value. It is computed: 5 with A off, 10+rung with A on. On the first knob change, add a counter (for example `+ 20 * KNOB_REV`, with the result under 177) and bump it every time |
| Saved profile settings | Reach 92-95, compensation 97/123/125, smoothing 70/73/75 | A one-time seed with a new marker byte (see the seed block in `main.cpp`), or a reach calibration on the chair. The save fix in every build on this branch makes it stick |

After a flash, the SD log's `DBG TUNE` and `DBG EVT ... options` lines show what
the chair actually ran. Check them once per flash, not as ceremony. Three builds
on 12/08 ran values nobody intended.

**Any change to `src/` changes the stamp.** The Flash button refuses to upload
a stamp that doesn't match, which is how it should fail. Read the stamp after
every edit.

**Pre-check a knob in seconds (optional, background):**
`python -X utf8 tools\twin.py score --set <knob>=<value>`. Use it to rank two
candidates or catch a sign error. Don't wait on it, and don't argue with the
rider over it.

**What the Flash button does:** it pulls the SD card into `logs/sd`, builds,
checks the stamp, uploads, and appends the result to `logs/flash.log`. Read that
log to see what was flashed. Don't ask.

## Ready-to-flash menu

These already build with known stamps. Swapping between them takes about a
minute. The stamps are only valid while `src/` on the branch is unchanged
(`options_select.py list` re-checks them). Stamps as of 2026-12-09 evening, after `charles/auto-tune-routine` was merged into `charles/options-integrated`: settings 135-139 (Option D's body constants, live) and the `DBG SET` line were added to `src/`, so every stamp moved. The old stamps (off `edf37082`, D `1d3ece7e`, ...) are gone. Built and checked: `LEAN-tuning` builds off = `ce3cc6d8`.

| Name | Stamp | What it is | Simulator says |
|---|---|---|---|
| off | `ce3cc6d8` | mason-fixes-6 + the settings-save fix: reverse curve 1.2, side-lean smoothing, lead limit 30. **The Flash button points here (`ce3cc6d8`)**. Drives exactly like `edf37082`, plus the `DBG SET` line | Big gain on spins and back-up over what was ridden (90 degrees 1.52 -> 0.58 s) |
| A3 | `7f55dd50` | off + pivot drift 10 + smoothing near standstill 0.08 s | Spin start 0.6 -> about 0.4 s |
| D | `733414de` | Reads intent: subtracts the upper body's swing | Best on reversals (time near zero 0.41 -> 0.19 s; zero to 0.5 m/s back 0.76 -> 0.24 s) |
| D+C | `54c1902c` | D + spins driven by yaw rate with gyro feedback | Only combination inside the hand range for a 180 on the spot (0.86 s) |
| C | `c971a2fc` | Yaw-rate turns alone | Faster spins, more throw |
| A3+C | `b9b5ec1d` | A3 under C | |
| D+B | `8f8e21f3` | D + the Teensy closing the wheel loop on current | Stops in 0.52 s (inside the hand range) |
| B | `de01c8ff` | Torque loop alone | Hard stop slower than B's own model predicts (1.88 vs 1.0 s). Unexplained |
| D+B+C | `b0246c4b` | Everything | Untested combination |
| A1 | `2f64dbae` | Lead limit back to 10 | Worse than off on every spin. Only useful if the chair cuts into a defender again |

Full table: `docs/tuning-options/COMBINATIONS.md`.

## A best guess for a two-hour session

This is a sprint, not a ladder. Deviate whenever the rider says something.

| # | Flash | Why | Read | Then |
|---|---|---|---|---|
| 1 | **off** `ce3cc6d8` | Baseline for the day, and the never-ridden fixes 4-6. Power-cycle once and check settings survived | Back-up from rest to 0.5 m/s; first 90 degrees of a spin | Always next: 2 |
| 2 | **D+C** `54c1902c` | The big swing: the simulator's best on both the reversal and the 180. If it's right, the rest of the day is knobs on it | Same two numbers, plus "throws me" from the rider | Better: dial knobs on D+C. Worse: try **D** alone (was it C?), then **A3** if D is also worse |
| 3-6 | Knobs on the winner, 2-3 per flash | Cheat sheet below | The complaint's number | Two strikes, then change layer |
| 7 | **+B** (D+B or D+B+C), only if "slow through zero" still leads | The only layer that speeds the wheels through zero | Time near zero; stop from 1.5 m/s | See the B line under "Things that will bite" |
| 8 | VESC brake limit 24 -> 32 A, if stops still lag | The only route to a harder stop (24 A is about 1.7 m/s2 at 168 kg) | Stop deceleration | Regen trip or fault: back to 24 |

If you only have one hour, run 1, 2, then two knob flashes.

## Option E: auto-tune the compensation (built 2026-12-09, never ridden)

Caleb's idea: the rider repeats one move that isolates one compensation gain,
and the chair tunes that gain until the rocking is gone, then saves it to the
rider's profile. It is **not a flash**. It lives in Pit Wall's **Tune** panel
and works on any build above: 97/123/125 on builds without D, and D's five
body settings (135-139) on D builds. The design, what was built, and the session
recipe are in `docs/AUTO-TUNE-ROUTINE.md`. Read its "How to use the Tune panel"
section before the session.

What it offers, in the order to try them:

| Idea | Where on the page | State | Use it for |
|---|---|---|---|
| **Propose mode**: each rep is scored and the next value goes on a card | Tune panel | Ready. The scorer is **not validated**: on 12/05 free riding it could not tell turn comp 0 from 0.235 | First: turn comp, reps at 0 and at 0.235. Does the score tell them apart? |
| **Auto mode**: Caleb's version, the value changes by itself between reps | Tune panel | Ready, with caps (0.05 a step, roll back on runaway) | Only once Propose has told a bad value from a good one on this rider |
| **Rider profiles + re-apply after power-on** | Tune panel, banner | Ready | Every session: Mason 0.2/0.2/0.235, Brian 0.3/0.35/0.3 (braking/launch/turn) |
| **Fit turn from this ride** (the 12/08 study's free-riding fit) | Tune panel | Ready, rough (±30%) | Is a rider far above the 0.3 cap? (The 12/08 big rider fitted about 1.5) |
| **Chair drives, rider sits still** (REMOTE script, still fit) | Collapsed "MOVES THE CHAIR · NEVER TRIED" section | Built, never tried. A dropped link stops the chair hard | Last, and only if Charles wants it: **wheels off the ground, empty seat first** |

Where it fits in the sprint: after the build of the day is chosen (rows 1-2),
spend one 5-minute turn set in Propose mode as a test of the scorer. If the
rider's feel and the scores agree, carry on with braking and launch, or switch
on Auto. If they disagree, believe the rider, note it in the history, and use
the panel only as a tidy way to log a hand-tuning set. A combination worth one
try if D wins the day: **D + a Tune set on "Intent side gain"**, because D's
lateral gain (0.35) is a guess and the riders' fits run 0.3-1.5.

Complaints that point here: "turns pulse / come and go" (turn), "the stop eases
off / it won't stop" (braking), "it surges / sags when I go" (launch), "a new
rider, nothing feels right" (Option E, all three).

## Complaint cheat sheet

First move for each complaint, per build. Each option's own document has the
full table with how to confirm it in the log: `OPTION-A-refine.md` (ladder),
`OPTION-B-torque.md` ("Iteration ladder"), `OPTION-C-yaw.md` (section 8),
`OPTION-D-intent.md` (complaint table).

| They say | On off / A builds | With D on | With C on | With B on |
|---|---|---|---|---|
| Back-up slow / delayed | Reverse curve 1.2 -> 1.0, or back reach down (saved) | `backMaxCommand` 0.35 -> 0.45, `backFullIn` 1.0 -> 0.85 | - | Motor at limit: `driveMaxA` up. If not: `kpMean` 2.5 -> 3.5 |
| Too eager backward | Curve 1.32 | `backMaxCommand` down | - | - |
| Slow to stop | Hold and reverse brake (112, 133) are already at the 24 A VESC limit: VESC brake 32 A | `holdFlatS` 0.6 -> 0.8, `forwardGainInPerMS2` 0.30 -> 0.40 | - | Regen-limited at -7.5 A: physics |
| Spin starts late | Drift 25 -> 10 (A3); lead 30 -> 40 | - | `accelUpDps2` 900 -> 1100 | - |
| 180 too slow | Pivot spin speed 128 up | - | Setting 128 62 -> 66; check motor current for a limit | - |
| Throws me left/right in pivots | Lead 30 -> 20; side smoothing longer | `yawGainInPerRadS` 0.34 -> 0.45 | `accelUp/DownDps2` 900/1200 -> 600/800 | `obsGain` 0.25 -> 0.15 if a wheel chatters |
| Cuts into the defender | Drift 15, then lead 20 | - | `middleGain` 0.6 -> 0.9, drift settings | - |
| Overshoots turning to the basket | - | - | `accelDownDps2` 1200 -> 1500; rings back: `kp` 0.8 -> 0.4 | - |
| Moves when I shoot | Standstill hold 134 up (0.10 -> 0.13) | `startBack` 0.105 -> 0.15, `startSpeed` 0.10 -> 0.15 | - | `parkRefRpm` 0.5 -> 1.5 |
| Launch surges / rocks | Smoothing near standstill 0.08 -> 0.10 | `forwardGainInPerMS2` +-0.1; `bodyHz` 0.8 -> 1.2 | - | `ffGain` 1.0 -> 0.7 |
| Jittery in slow turns | Filter single-frame wheel glitches before counting jolts. Then lead 20 | Pivot carves forward: `sideSlope` 0.35 -> 0.5 | `lowSpeedFullRpm`/`NoneRpm` 45/60 -> 30/45 | Wheel chatter: `obsGain`, `kpDiff` |
| Brake stays on after I sit up | - | `holdFlatS` 0.6 -> 0.3, `holdTauS` 0.35 -> 0.2 | - | - |

Bold moves that are always on the table:
- **Inverted steering** (`charles/invert-turn`). Brian found it more natural.
  It is parked because the turn feeds itself (lean left turns right, which
  throws the rider further). D's yaw compensation is the piece that could make
  it work. A fair experiment once D is on.
- **A different rider.** Brian rode on 0.3 / 0.35 / 0.3 compensation, with turn
  at the setting's cap. With D on, a new rider needs a short sit-still script
  ride to get their numbers.

## Things that will bite (not gates, just what costs ride time)

- **Settings that silently don't change.** Tuning-store knobs need the
  generation bump. On 12/08 three builds rode values nobody intended. Check the
  `DBG TUNE` line.
- **B's first flash.** A wrong current sign runs a wheel up to full speed. Spend
  30 seconds with the wheels off the ground on the first B flash. Doing it on
  the court costs the session, not just a ride. Also check the B hard-stop
  discrepancy (simulator 1.88 s vs model 1.0 s) before then.
- **B with C:** C leads the motors by 0.10 s, and B's turn axis lags only
  0.04 s, so C turns early. Lower C's lead if the 180 overshoots.
- **Stop-band guard.** B bypasses it while on current. It exists because
  reversed setpoints at speed tripped ABS_OVER_CURRENT on 11/22. A trip faults
  the VESC; re-arm and carry on.
- **B0** (VESC kp 0.03, ki 0.03, min ERPM 100; settings 112 and 133 at 0) is
  settings, not a switch. Any flash that changes the tuning generation resets
  112 and 133 to 24 A.
- **Hardware that ate ride time on 12/08:** left idler pulley (broken), left
  wheel came off, left motor dragging 10-30% more current, VESC
  `foc_openloop_rpm` 1400 right vs 700 left (2 minutes in VESC Tool), and the
  battery dropping off the bus twice (19:27:08, 21:20:18). If the data looks
  weird, suspect these first.
- **Regen starts at 3 A** for about 15 s after power-on, and is raised only in
  DISARM. Wait for it before arming (the firmware now refuses to arm for up to
  20 s).
- **Native tests with D on:** 23/27 is expected (four tests pin the pre-D
  code). The off build must stay 27/27.

## The three-minute drill (use it, or don't)

A consistent drill makes the numbers comparable between flashes. When the team
would rather just play, read free play instead: the tools find back-ups and spins
in any log.

1. Power on, wait 15 s, CAL for neutral.
2. Back up from a standstill x3. Roll at walking pace, then back up x3.
3. 180 on the spot each way x3; left straight into right x3.
4. 180 from a slow roll x3.
5. 30 s of slow turns and spins; 20 s of shooting motions sitting still.
6. Free play. DISARM. Plug in and click Flash (it pulls the card).

Numbers to read: `tools/lowspeed_report.py`, `tools/brake_report.py`, and
`tools/twin.py` for scoring. Hand targets from the 12/08 demos are below.

## Targets (hand demos, 12/08) and where the chair was

| Move | Hand (want) | Chair on 12/08 (fixes 3) |
|---|---|---|
| Stop from 1.5 m/s | 0.45-0.85 s | 1.4-2.1 s |
| Time near zero in a reversal | about 0.1 s (casters cap it at 0.3-0.7 s) | 0.45-1.1 s |
| Zero to 0.5 m/s backward | 0.02-0.4 s | 0.75-1.2 s or never |
| Top reverse | 0.8-1.7 m/s | 0.3-0.75 m/s |
| 180 on the spot | 0.87-1.0 s, peak 230-265 deg/s | 1.4-1.8 s |
| 180 from a roll | 0.95-1.25 s, 0.5-1.6 m travel | carves 1.4-8.6 m |

## What 12/08 taught (so nobody re-learns it)

1. **Back-ups were barely asked, not slow to obey.** A back lean against the
   backrest reaches about a third of the back reach, and the square-law curve
   squashes that further. While stopping, the rider is thrown forward, so the
   reading sits at zero. Strengthening brakes is downstream of this.
2. **Spins start late because drift and lead limit fight.** Drift asks 14 RPM
   backward, and the lead limit holds the outside wheel for 0.17 s.
3. **Pivots throw the rider because nothing corrects for the spin.** And in a
   far side lean, the forward reading is posture, not a command.
4. **Physics floor:** about 168 kg, 24 A brake gives about 1.7 m/s2, and the
   casters swinging round hold the wheels near zero for 0.3-0.7 s.
5. **Corrections:**
   - Single-frame wheel-speed glitches inflate the jolt counts.
   - Min ERPM 150 is 2.6 wheel RPM.
   - `lean_replay.py` matches only 44-70% of the log, so prefer the twin.
   - Settings set by flash or reach calibration were not being saved before
     the save fix, which is in every build on this branch.

Full data brief: `logs/sd/README-2026-12-08.md` (main checkout, local). Session
history: experiments E17/E18 on `charles/session-writeup-1208`.

## Open questions worth a minute when convenient

- What the chair was doing armed at about 44 RPM at 21:39 and 21:42 on 12/08,
  after the pulley was reported broken.
- Gyro at 50 Hz in DISARM (a telemetry-only change). It would let hand demos of
  spins be measured properly.
- A clean "left straight into right" from a rider. The logs have none.
- Merging into main: nothing from 12/08 is on main, including the Flash button
  change in the main checkout's `tools/flash.py`.
