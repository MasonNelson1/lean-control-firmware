# Where we are (written 2026-12-08, after the game night)

Start here if you are picking up the tuning. The full records are **E17**
(2026-12-05) and **E18** (2026-12-08) in `../experiments/README.md`; this page
is the short version. When you finish a session, rewrite this page.

**Options branch (2026-12-09):** `charles/options-integrated` holds the four overnight
control options (A tune, B torque loop, C yaw layer, D rider intent) behind switches in
`src/options.h`, all off = mason-fixes-6 + the settings-save fix. Pick a combination with
`python -X utf8 tools\options_select.py <name>`; stamps, the pair rules and twin scores are
in `docs/tuning-options/COMBINATIONS.md`.

## The goal
A basketball chair: very fast across the court, fine control at low speed under
the hoop, without giving up either. "The chair should feel like an extension of
the body, one to one with the lean."

Riders:
- **Mason** tunes the chair. He is able-bodied and braces with his legs.
- **Parker**, the end user, is paralysed from the waist down and leans with the upper body only.
- **Brian** rode on 12/08. He is a much bigger rider, a professional athlete.

Charles runs the sessions.

## The chair right now

| Thing | State |
|---|---|
| Drivetrain | **Left idler pulley broken** (found at the end of 12/08). **Do not ride until it is repaired.** When it broke is being worked out from the data; see E18, Flags. Ask what else was checked: the wheel that came off about 18:20, the wall hit after 21:00, the battery connector (two regen trips on 12/08 look like the pack dropping off the bus, E18). |
| Since the notes were written | The chair was powered on and armed at 21:39 and 21:42 with both wheels turning at about 44 RPM (`logs/live/2026-12-08-204913.csv`). Ask what that was. |
| Firmware on the chair | `d655fff7` = `charles/mason-fixes-3` at `3c19b6b`. Flashed 21:06:38 (`logs/flash.log`). |
| Firmware the Flash button will build | **fixes 6** (`9801e1cb`, never ridden). `tools/flash_target.json` points at the worktree `t3-f29297a9…` on `charles/mason-fixes-6`. See the traps below. |
| VESC flash, both sides | `s_pid_kp` 0.012, `s_pid_ki` 0.006, `s_pid_min_erpm` 150, `l_current_min` −24 A; −8.5 A battery regen still stored (the Teensy overrides it at boot). |
| SD card | In. Files to `LEAN0026` are pulled to `logs/sd/`; the boots at 21:39 and 21:42 wrote at least `LEAN0027–0028` (not pulled yet). The Flash button pulls the card before it uploads. |

## What is where in git

**`main`:**
- It is still at Caleb's `de6a079` ("got remote mode working", 12/07), stamp `7e9627a6`.
- The main checkout has one uncommitted change, to `tools/flash.py`. It adds `flash_target.json`, `logs/flash.log`, and an SD pull before each upload.
- `logs/sd/` is untracked there.

**Everything from 12/08 is on unmerged branches.** Merging needs Charles's say-so.

Stamps marked "computed" were never booted. They come from the same hash as `tools/build_stamp.py`, which matches every stamp the chair reported on 12/05 and 12/08.

| Branch | Holds (one commit each unless noted) | Ridden | Stamp |
|---|---|---|---|
| `charles/regen-7p5` | Regen baseline 7.5 A (`82ad9fe`); the SD log, saving in DISARM (`ced630a`, merged in from `charles/sd-ride-log`); lead-limit default 20 then back to 10 (`5c8b34f`, `ccbcb85`) | yes: the game, the unnamed rider, Brian | `8512b7dc` (`517630f1` at `5c8b34f`) |
| `charles/sd-ride-log` | `ced630a` only | not on its own | — |
| `charles/sd-always-on` | + `7d17a2d`: the SD log saves while riding, on its own thread | not on its own (inside `invert-turn`, where the card never mounted) | — |
| `charles/sd-always-on-2` | + `e0a1ccd`: first mount on the main thread | Mason, 20:54–20:57 | `d6b316b9` |
| `charles/invert-turn` | Inverted steering, corner layout only (`57700f8`), plus a merge of `sd-always-on` | Brian, about 20:17–20:25 | `ce4fd55b` |
| `charles/mason-fixes-1` | Reverse brake (133) and standstill hold (134) (`6b8b010`); tuning store 120 bytes (`a0f9b24`) | not on its own | `92c90708` computed |
| `charles/mason-fixes-2` | The pivot lead limit fades in; reverse brake only when both wheels are asked the same way; no arming until regen is raised (`34ff218`) | Mason, 21:01–21:05 | `a69129e3` |
| `charles/mason-fixes-3` | Reverse brake on the rider's ask; forward smoothing 0.08 s and back reach 1.35 in "set once by this flash" (`3c19b6b`). Neither of those two values survived a power-off (E18, interpretation 4) | Mason; **on the chair** | `d655fff7` |
| `charles/mason-fixes-4` | Forward command smoothed in a far side lean (`08b5a87`) | never | `8e59064c` computed |
| `charles/mason-fixes-5` | Reverse curve exponent 1.2 (`393569b`) | never | `dd6f847c` computed |
| `charles/mason-fixes-6` | Lead limit 30; `TUNING_GENERATION` 5 (`d7a8829`). Top of the stack | never | `9801e1cb` (readied in `flash_target.json`) |
| `charles/auto-lean-comp` | Study `docs/AUTO-LEAN-COMP.md` and `tools/lean_comp_fit.py` (`f7398ee`): can compensation be fitted per rider? | no firmware | — |
| `charles/tuning-routine` | `docs/TUNING-ROUTINE.md` and a guided dashboard page (`fd7a482`): 11 maneuvers, one setting each | no firmware | — |
| `charles/lean-replay` | No commit of its own (it sits at `3c19b6b`). The work is uncommitted in worktree `t3-0d944e05…`: `tools/lean_replay.py`, `tools/lean_replay/`, `tools/tests/test_lean_replay.py` | — | — |
| `charles/session-writeup-1208` | This page, E17, E18, corrections to `docs/CONTROL-SYSTEM.md` | — | — |

The fixes branches are one stack: 1 → 2 → 3 → 4 → 5 → 6. They sit on `sd-always-on-2`, which sits on `regen-7p5`.

`charles/option-a-refine`, `-b-torque`, `-c-yaw` and `-d-intent` belong to tonight's tuning-options work (see the plan below).

Older and still not merged: `t3/hard-braking-lean-gate` and `t3/regen-baseline-vesc-imu-telemetry`. `charles/vesc-imu` cuts the motors on a tip-over; do not flash it as is.

## The chair you get from a power-on with `d655fff7`

Checked against `3c19b6b`. "Kept where" has three answers:
- **Saved:** the settings bank, written about 2 s into DISARM after a Bluetooth change.
- **Store:** the live tuning store, a separate EEPROM block (`main.cpp`, "Live tuning store").
- **RAM:** set fresh at every boot.

| Setting (id) | Value at power-on | Kept where | Note |
|---|---|---|---|
| Regen limit per side (111) | 7.5 A, sent to each VESC at its first read (about 6 s after the Teensy starts, when the VESCs first answer), in any mode, since 2026-12-15. Before that each VESC runs at what it stored (−8.5 A today) | RAM | The 20 s power-on button hold (`34ff218`) is gone with it: arming early no longer leaves the rider at 3 A. After a regen trip, a silent VESC or a read-back mismatch it stays at 3 A. |
| Forward curve (30) | 0.5, 0.25 | Saved; also the code default | A square law. |
| Turn curve (31) | 0.35, 0.2 | Saved; also the default | |
| Forward smoothing near standstill (70) | most likely 0.15 s (the code default) | Saved | Fixes 3 seeded 0.08, which was not saved (Known issue 1). Not printed anywhere; unverified. |
| Lean reach F / B / L / R (92–95) | 1.88 / 1.59 / 1.90 / 1.90 in | Saved | Read from `DBG CORNER` at 21:42 on 12/08. The seeded back 1.35 did not stick. A reach calibration changes 92–95 in RAM only and is lost at power-off (Known issue 1). |
| Braking lean compensation (97) | 0.2 (Mason), or 0.3 if Brian's value is still saved | Saved | Unknown; **read it back**. |
| Wheel hold brake (112) | 24 A | Store | |
| Reverse steering flip (113) | off | Store | |
| Turn response time (120) | 0.04 s | Store | |
| Turn max rate (121) | 120 RPM/s | Store | |
| Lean filter (122) | off | Store | |
| Launch lean compensation (123) | 0.2 (Mason), or 0.35 (Brian) | Store | Unknown; **read it back**. |
| Wheel hold brake gain (124) | 0.75 A per RPM | Store | |
| Turn lean compensation (125) | 0.235 (Mason), or 0.3 (Brian; the cap) | Store | Unknown; **read it back**. |
| Turn carry speed (126) | 0.8 | Store | |
| Crawl pivot speed (127) | 45 RPM | Store | |
| Pivot spin speed (128) | 62 RPM | Store | |
| Pivot turn rate (129) | 300 RPM/s | Store | |
| Pivot lead limit (130) | whatever was last set; code default 10 | Store | Unknown. The default changes of 12/08 never reached the chair (see the tuning store trap). |
| Pivot drift gain / set point (131 / 132) | 25 RPM/in / 0.5 in | Store | |
| Reverse brake (133) | 24 A | code default for now | Not yet in the store (`tuning-loaded n=15`; 17 fields exist). It goes in at the next tuning change. |
| Standstill hold (134) | 0.10 of full | code default for now | As 133. |

There were four rounds of three changes, each followed by saves to both the bank and the store: 19:32, 19:48, 20:01 and 20:51. The last was probably Mason's values going back in. The values themselves are not in any log.

**The tuning store** holds 112, 113 and 120–134. A value there survives restarts and flashes. A changed code default reaches the chair only when `TUNING_GENERATION` changes (`main.cpp`). It is 4 on the chair; fixes 6 makes it 5, so flashing fixes 6 throws away everything stored and every one of these 17 settings takes its code default.

**One-time seed markers** (EEPROM byte 4154; `main.cpp` setup):

| Marker | Meaning |
|---|---|
| not `0xA5` / `0xA6` | First boot of the 12/05 replacement Teensy: seeds reach 1.88 / 1.59 / 1.90 / 1.90 in, empty plate 391 / 406 / 427 / 400, normal-smoother kd 0.5 and max jerk 2500, then writes `0xA5`. |
| `0xA5` | A build from fixes 3 on seeds forward smoothing 0.08 s and back reach 1.35 in, then writes `0xA6`. That happened on 12/08 at 21:06. |
| `0xA6` | Today's value. Builds older than fixes 3 (`main` included) only know `0xA5`, so **flashing one re-runs the 12/05 seed once** (in RAM; see Known issue 1). |

## Traps that cost time on 12/08

- **The Flash button does not build `main`.** It builds the folder named in `tools/flash_target.json` (excluded from git) and refuses to upload if the stamp differs from `expect`. Right now that is fixes 6. Rewrite the file before you click, and check `logs/flash.log` afterwards. Flashes before 20:41 on 12/08 are not in that log.
- **Reach calibrations.** A completed one changes 92–95 in RAM only, until the next power-off. Six completed on 12/08 (four at 18:14–18:16, two at 19:10–19:15). Every time the reach was next read after a power-off, it was back at 1.88 / 1.59 / 1.90 / 1.90. For a rider who cannot lean back 1.2 in it is refused: Brian six times. Read the reach from `DBG CORNER` before any compared ride: forward = full.front − neutral.y, back = neutral.y − full.back, left = neutral.x − full.left, right = full.right − neutral.x.
- **Values "set once by a flash" do not survive the next power-off** (Known issue 1 in `docs/CONTROL-SYSTEM.md`). Fixes 3's back reach was lost this way, so its rides did not test what they were meant to. Set such values over Bluetooth instead; that marks the bank dirty and saves it.
- **Regen at 3 A after a fall-back.** In the 12/08 game Mason armed before the power-on raise and rode 16.5 minutes at 3 A. Fixed 2026-12-15: the raise to 7.5 A no longer waits for DISARM (and the 20 s power-on button hold that worked around it is gone). A regen trip, a silent VESC or a read-back mismatch still drops it to 3 A until the next power-on or a hand raise (now allowed armed, up to 7.5 A); on 12/08 both trips were followed by a power-cycle.
- **Bluetooth settings writes failed while the chair was armed** (team's account). The firmware has accepted writes in LEAN since `af2f394` (12/05), so the cause is not settled. Change settings in DISARM and read them back.
- **The SD card thread could not mount the card.** `sd.begin` never succeeded inside the card thread, so `ce4fd55b` (inverted steering) logged nothing to the card. `e0a1ccd` mounts on the main thread at start-up. Watch for `sd-open st=ok` after each boot.
- **A background capture stops after two hours.** Restart it. Nothing was captured from 20:25:29 to 20:49:13 on 12/08.
- **Code-default changes to 112, 113 and 120–134 do nothing without a `TUNING_GENERATION` bump.** The lead-limit defaults flashed at 18:24 and 18:31 never reached the chair.

## Rules that are easy to break
- **No safety shut-offs yet.** New checks only log `would-disarm`; tell Charles about every one. There were none on 12/08.
- **Upload only with the chair off and USB plugged in.** Say what a flash changes before flashing anything that changes how the chair drives. Changes go in by USB flash, one or two per ride, each with a prediction that can be measured.
- **Settings only change in DISARM.** Ask for DISARM, ask the rider to stay there, read back, then say "ready" in so many words. Until then, say "not ready".
- **The Bluetooth settings link drops requests.** Retry until the reply says acknowledged or refused. `set 122 0` never gets a reply; use `0.001`.
- **One change per ride.** Several at once lost us the attribution twice.
- **Read back the reach and the compensation (97, 123, 125) before any ride you will compare.** Riders change between sessions, and nothing logs the settings in force.
- **Weird data: hardware first.**
- **Do not reply to every event on the chair.** Wake when Charles connects or asks.
- **Agents do not flash or open the Teensy's serial port or the Bluetooth link** unless Charles asks.
- A Teensy flash does not erase saved settings, the tuning store (unless the generation changes) or the VESCs' flash.

## The plan
Tonight, other agents are writing four option documents and an overall plan in `docs/tuning-options/`. Start there. The targets they work to are E18's hand-against-chair table.

Open housekeeping:
- Merging the 12/08 branches into `main` needs Charles's say-so. That includes deciding whether `tools/flash.py` in the main checkout gets committed.
- Fix Known issue 1 (the one-line `refreshDirty()`). Until then, every "set once by a flash" value and every reach calibration is lost at power-off.
- Issue #21 still wants: the motor and gearbox labels, the masses, and hard stops on a full pack before the 7.5 A regen limit is trusted.
- Pull `LEAN0027` onwards off the card.

## Known hardware, for later
- Speed knob position 2 reads as an open circuit and is treated as 1.
- The right VESC logs a `DRV` fault at power-down and power-on (bus 4.9 V; six times on 12/08).
- Sensor electrical noise (E14).
- Early on 12/08 the left motor drew about 84% more current than the right at the same steady speed.
