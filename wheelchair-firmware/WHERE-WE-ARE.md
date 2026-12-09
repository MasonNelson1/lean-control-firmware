# Where we are (written 2026-12-03, after the 12/02 court session)

Start here if you are picking up the low-speed tuning. The full record of the
session is **E16** in `../experiments/README.md`; this page is the short version
and the plan. When you finish a session, rewrite this page.

## The goal
A basketball chair: very fast across the court, fine control at low speed under
the hoop, without giving up either. "The chair should feel like an extension of
the body, one to one with the lean." Rider for tuning: Mason. Charles runs the
session.

## What is where

| Thing | State |
|---|---|
| Branch | `main`. `charles/dev-setup` was merged into `main` and deleted on 2026-12-07. Pushes from this laptop go out as FriChaFri through the Windows credential manager (set in this clone's git config); the `gh` login is the Alturas account, which GitHub blocks here. |
| Firmware on the chair | Build `4f2416b7` (commit `40a67c0`). |
| Firmware on the branch | One commit newer in behaviour: the defaults below. **Not flashed.** Check the stamp with `pio run`, then `src/build_stamp.h`. |
| VESC flash, both sides | `s_pid_kp` 0.012, `s_pid_ki` 0.006, `s_pid_min_erpm` 150, `l_current_min` −24 A. Last snapshot `logs/vesc-snapshots/2026-12-02-201057.json` was taken before ki went 0.012 → 0.006. |
| Drivetrain | **Faulty.** It failed twice at the end of the session (22:21–22:34) and ended the night. Nobody has told us what it was, which side, or when it started. Ask before trusting any ride. |

## The chair you get from a power-on

The firmware defaults now match where the session ended, so nothing needs
re-sending over Bluetooth after a flash or a restart. On the chair today (build
`4f2416b7`) two of them are still wrong at power-on and must be sent by hand
until the branch is flashed: `set 124 0.5` and `set 113 false`.

| Setting (id) | Value | Kept where | Note |
|---|---|---|---|
| Regen limit per side | 7.5 A | set by the Teensy at every boot | 3 A is the fallback after a trip. 8.5 A until 2026-12-08: a chair on an older build still boots to 8.5 A, and both VESCs still store −8.5 A |
| Forward curve (30) | 0.5, 0.25 | saved; also the default | a square law |
| Turn curve (31) | 0.35, 0.2 | saved; also the default | a square law here felt "awful" |
| Forward smoothing near standstill (70) | 0.07 s | saved; also the default | 0.15 on the ride Mason liked |
| Braking lean compensation (97) | 0.1 | saved; also the default | 0.3 fed itself; 0.1 has no clean ride |
| Launch lean compensation (123) | 0.3 | default, never saved | 0.2 on the ride Mason liked |
| Turn max rate (121) | 120 RPM/s | default, never saved | 200 and 400 were jerky |
| Turn response time (120) | 0.04 s | default, never saved | |
| Lean filter (122) | off | default, never saved | any filter made the rocking worse |
| Wheel hold brake (112) / gain (124) | 24 A / 0.5 A per RPM | default, never saved | 1.0 was "objectively worse", but not tried alone |
| Reverse steering flip (113) | off | default, never saved | never judged by a rider |
| Lean reach: forward / back / left / right (92–95) | 1.70 / 1.65 / 2.08 / 2.08 in | saved, **rewritten by every reach calibration** | see the trap below |

Settings 112, 113 and 120–124 cannot be saved: the settings storage is full
(408 of 415 bytes). Their only permanent value is the default in the code
(`src/config/DriveSettings.cpp`, `src/drive_constants.h`).

## The trap that cost us last night
Every reach calibration rewrites the lean reach (settings 92–95): how many
inches of lean mean full command. It changed nine times on 12/02 (side
1.57–2.55 in, forward 1.27–2.79 in) between rides we were comparing for feel,
and we blamed the firmware for what the reach did. **Before any ride you will
compare with another, read the reach back and say it.** It is `full` minus
`neutral` in the `DBG CORNER` line, or settings 92–95.

## The ride Mason liked
Build `636027ff` (commit `aa1ac12`), 21:42–21:56 on 12/02: "we are excited about
this build", "the more he rides it the more he likes it". It was never properly
rebuilt afterwards. To rebuild it on the current firmware, in DISARM:

```
python -X utf8 tools\chair_config.py set 92 1.88     # forward reach
python -X utf8 tools\chair_config.py set 93 1.59     # back reach
python -X utf8 tools\chair_config.py set 94 1.90     # left reach
python -X utf8 tools\chair_config.py set 95 1.90     # right reach
python -X utf8 tools\chair_config.py set 70 0.15     # forward smoothing
python -X utf8 tools\chair_config.py set 97 0.2      # braking compensation
python -X utf8 tools\chair_config.py set 123 0.2     # launch compensation
python -X utf8 tools\chair_config.py set 124 0.5     # only needed on build 4f2416b7
python -X utf8 tools\chair_config.py set 113 false   # only needed on build 4f2416b7
```

Then no reach calibration (a plain calibrate press for neutral is fine), and
read everything back before saying "ready".

## Plan, in order
**Next test (Charles, 12/03): the latest configuration, which never got a clean
ride.** That is the branch as it stands: the defaults in the table above. The
drivetrain failed minutes after it was set.

1. Get the drivetrain answers, and a chair that drives.
2. Flash the branch (chair off, USB in). Nothing to send afterwards except the
   reach.
3. Pin the reach before the ride, in DISARM: forward 1.88, back 1.59, left and
   right 1.90 (settings 92–95, the commands above). Those are the values of the
   ride Mason liked, the only reach known to feel good. The reach the latest
   configuration happened to have (side 1.57, forward 1.27) came from a
   calibration, and the side value is the one that "threw him". No reach
   calibration afterwards; read it back; say it.
4. Ride it. What is new against the ride Mason liked, all at once: forward
   smoothing 0.07 s (was 0.15), launch compensation 0.3 (was 0.2), braking
   compensation 0.1 (was 0.2). Ask specifically: side to side at speed (the
   second lean used to be ignored), forward and back, slow turns, S-turns.
5. If it is better than the ride he liked, it is the new baseline. If it is
   worse, go back to that ride's values (above) and bring the three changes in
   one per ride. If forward feels slow to him, forward reach 1.88 → 1.27 is the
   next single change: "forward-back feels much better" was said with 1.27.
6. Reverse steering in its own run, with the rider told it is on.

## To build
- **Braking compensation clamp:** it may take away a false "go" but must never
  turn the lean into "reverse". Today any slowing reads as a back lean, which
  slows the chair more (47 self-braked stops in one 3-minute ride at 0.3).
- **While the Teensy programs the VESCs** (the regen raise after boot): ignore
  the buttons and flash the LEDs. Riders set off early because nothing showed
  it was busy.
- **Print the reach in `chair_status.py`.**
- Not merged, not flashed, both branched before most of 12/02 and will conflict:
  `t3/hard-braking-lean-gate` (`85b2b1b`, compensation only above a deceleration
  threshold) and `t3/regen-baseline-vesc-imu-telemetry` (`fea0f51`, regen limit
  that follows pack voltage, VESC IMU logging, a flip detector that only logs).
  `charles/vesc-imu` cuts the motors on a tip-over and must not be flashed as is.

## Rules that are easy to break
- **No safety shut-offs yet.** New checks only log `would-disarm`; tell Charles
  about every one. Two on 12/02, both the seat really unloading (E16, Flags).
- **Upload** only with the chair off and USB plugged in. Say what a flash
  changes before flashing anything that changes how the chair drives.
- **Settings only change in DISARM.** A write sent in LEAN is refused, and it is
  easy to miss. Ask for DISARM, ask them to stay there, read back, then say
  "ready" in so many words. Until then say "not ready".
- **The Bluetooth settings link drops requests.** Retry until the reply says
  acknowledged or refused. `set 122 0` never gets a reply; use `0.001`.
- **One change per ride.** Several at once lost us the attribution twice.
- **Do not reply to every event on the chair.** Wake when Charles connects or
  asks.
- A Teensy flash does not erase saved settings or the VESCs' flash.

## Known hardware, for later
Speed knob position 2 reads as an open circuit and is treated as 1. The right
VESC logs a `DRV` fault as the pack switches off (six of eight power-downs; the
left never). Sensor electrical noise (E14). Issue #21 still wants the track
width, motor and gearbox labels, masses, and hard stops on a full pack before
the regen limit is trusted (7.5 A per side since 2026-12-08, 8.5 A before).
