# Building with Charles: live chair setup

How Claude connects to the chair, reads its data, and runs experiments with the team. Charles's laptop: native Windows (PowerShell), tests included; WSL (Ubuntu) is no longer needed.

## Working rules
- **Live sessions:** Charles records with the `live` skill. Answer from `~/live/current/transcript.md` (it runs ≈6 s behind the data), say who you're responding to, and write findings to `notes/<date>-meeting-findings.md` as you go.
- **Commits:** `charles/dev-setup` was merged into `main` and deleted on 2026-12-07; work happens on `main`. Commit and push to main freely (Charles, 2026-12-15).
- **Uploads:**
  - Telemetry-only firmware: just upload.
  - Anything that changes how the chair behaves: flag it first. A change Charles asked for needs no re-confirmation.
  - Upload only with the chair powered off (e-stopped) and USB plugged in.
- **Weird sensor data:** investigate hardware first (plate, preload, positions, wiring).
- **Every test:** catalogue it in `../experiments/README.md` (setup, protocol with wall times, data file, results, interpretation).
- **Showing data:** interpretation first, a compact raw table (Mason reads raw counts), and a chart that compares on the same axes (Charles).
- **High trust:** for coding agents on this branch.
- **During live tests:** answer first in one line ("yes, it uploaded"), then do longer work. Hand anything over a few minutes to a subagent so the main thread stays free to talk.
- **Odd tuned constants** (e.g. the -0.3 reverse-turn threshold, VESC IDs left=2 / right=26) were set on the real chair. Don't "fix" them unasked. When someone explains one, write the reason as a code comment next to it.
- **No basic electrical warnings.** The team switches the chair off before USB programming; live data comes over Bluetooth.
- **Hip-thrust artifact:** leaning back can pivot the torso on the backrest and lift the hips, moving load onto the front sensors, so a back lean reads as forward. The rider can't use their hips, so a design that relies on hip shifts fails.

## Bluetooth telemetry (the chair's live data)
- **Module:** HC-06 on Teensy `Serial1`; shows in Windows as **"LEANReciever"**, PIN **8976**.
  - Windows lists it twice. Pair the **classic** entry, the one that asks for the PIN, to get a COM port. The BLE entry gets none; the tap then connects straight over RFCOMM instead.
  - "Connected → not connected" flicker is normal until a program opens the port.
  - It takes **one connection at a time**: either the dashboard or the tap.
- **Tap:** Windows Python, always with `-X utf8` (Windows Python defaults to cp1252; an encoding error once crashed the tap).
  ```powershell
  cd wheelchair-firmware; python -X utf8 tools\chair_tap.py   # run in background
  ```
  - Picks the paired HC-06's Bluetooth COM port by itself. With none (often only the BLE pairing exists), it connects straight over RFCOMM to the module's MAC. `--bt` forces that, `--port COMx` picks a port, `--list` shows them.
  - Writes `logs/live/<stamp>.csv` and `logs/live/current.csv` (laptop time + every line).
  - Reconnects by itself after e-stops and logs `TAP link up/down`.
  - Background jobs stop at 2 h; restart it.
- **What the firmware sends:**
  - The telemetry CSV row at 20 Hz (post-gain values; the dashboard parses it).
  - `DBG R <ms> F B L R`: raw ADC counts, 20 Hz.
  - `DBG COP <ms> x y dx dy total`: centre of pressure in inches and its offset from the calibrated (upright) neutral, 20 Hz, corner layout only (`chair_sql.py` table `cop`).
  - `DBG BLC <ms> a shift y yc alat x level`: braking lean compensation and braking turn fade, 20 Hz, only in LEAN on the corner layout while rolling (mean wheel speed over 0.2 m/s either way). `a` = acceleration from the wheel speeds (m/s², negative = slowing, 90 ms low-pass), `shift` = inches taken off the CoP's forward coordinate, `y` = CoP y as measured, `yc` = the y the lean command used (`y - shift`). Sent with the settings at 0 too (`shift` 0), so `a` against `y` gives the gain before switching it on. Table `blc`.
    - `alat` = the chair's lateral acceleration, m/s²: forward speed × yaw rate, yaw rate = (right − left wheel speed) / track width. **Positive = the chair accelerates toward the rider's left** (rolling forward, turning left), which throws the upper body to the **right**, so the CoP's `x` goes up. Negative = turning right, body thrown left. The track width is an **estimate, 0.60 m, not measured** (`TrackWidthEstimateM` in `src/brake_lean_comp.h`); `alat` scales as 1/track.
    - `x` = CoP x as measured, inches, positive right (`nan` when the load is too small to locate, like `y`).
    - `level` = how hard the chair is braking, 0–1 (see the braking turn fade below). It runs with the setting at 0 too.
    - Firmware from before the turn fade sends only the first four; `alat`, `x`, `level` are then NULL in the table.
  - `DBG SLIP <ms> yawWheels yawGyroL yawGyroR ageL ageR accL accR curL curR`: the wheel-slip log (2026-12-05, `src/gyro_yaw.h`), 20 Hz, only in LEAN while rolling (same condition as `DBG BLC`, either sensor layout). **Log only: nothing in it reaches a motor.** Every other speed in the telemetry comes from the motors, so a slipping wheel reports its own speed; this puts a gyro's turn rate next to the one the wheels imply. Table `slip`.
    - `yawWheels` = turn rate from the wheel speeds, rad/s: (right − left wheel speed) / track width (the same **0.60 m estimate, not measured**, as `alat`). **Positive = turning toward the rider's left.**
    - `yawGyroL` / `yawGyroR` = turn rate about the vertical from the left / right VESC's IMU, rad/s, meant to have the same sign. Each VESC's gyro vector is projected onto the vertical that its own accelerometer showed while the chair last stood still (both wheels under 2 RPM for 0.5 s; the gyro's standstill offset is taken off too), so the mounting does not matter. `nan` until the chair has stood still for 1.5 s since power-on, and whenever the sample is over 100 ms old.
    - **Not yet checked on the chair:** each VESC's sign (spin left on the spot: `yawWheels` and both gyros should be positive; a VESC that reads the other way round needs its sign flipped in the analysis, and noting here), and whether the IMUs are switched on in the VESCs at all.
    - `ageL` / `ageR` = ms since that VESC's IMU sample. Normal: 0–20 (each VESC is asked 50 times a second in LEAN, 5 outside it). `-1` = that VESC has never answered an IMU request. `nan` with an age climbing to 2000 and starting over = it answers with all zeros: its IMU is switched off in the VESC's app settings (VESC Tool, App Settings → IMU).
    - `accL` / `accR` = each wheel's own acceleration, m/s² (the per-wheel halves of `DBG BLC`'s `a`, 90 ms low-pass). A wheel that breaks loose speeds up or slows down on its own.
    - `curL` / `curR` = motor current, A (as in `DBG M`, repeated so one clipped line does not cost the pairing).
    - Reading it: `yawWheels − yawGyro` is the slip. Outside wheel spinning up in a left turn: `yawWheels` jumps above the gyro and `accR` spikes. Compare the two gyros first on a gentle turn with no slip: they should agree with each other and with `yawWheels` (if both differ from it by the same factor, that is the track width estimate being wrong).
    - It is the line that gives way: sent last in each tick and skipped when the Bluetooth buffer is full, so it never costs a telemetry row. Rolling in LEAN the link is at about 10 of 11.5 kB/s; this adds about 1.1 kB/s, and `DBG BTN` glitch lines hold back sooner because of it (`bd=`). A missing 50 ms step in `time_ms` is a skipped line.
  - `DBG M <ms> curL curR dutyL dutyR iinL iinR pidL pidR accL accR rateL rateR intL intR lim vinL vinR`, 20 Hz: VESC motor current, battery (input) current and duty, plus the RPM smoother's internals (`pid` is its RPM before the clamp to measured ± `MAX_RPM_COMMAND_DIFF`; `lim` is the slewed speed cap). `vin` = battery voltage, the highest STATUS_5 value since the previous line, so a regen surge into a tripped battery shows between samples. Table `motor`.
  - `DBG VFAULT id= code= name= ...` the moment a VESC's fault code changes, including back to `NONE`. It carries the currents, erpm, duty and voltage from that poll. Table `vfault`.
  - `DBG EVT <ms> <kind> ...` on every qualified button press/release (`btn <line> down|up`), mode or selection change (`why=seat-empty|selected`), rail or CoP-jump disarm, calibration press/end, profile and settings change. Table `evt`.
    - `cal-hold-start held_ms= rpmL= rpmR=`: CAL held 1 s with the chair stopped; calibration starts now.
    - `cal-ignored why=short|moving|stale held_ms= rpmL= rpmR=` (LEAN only): released before 1 s, a wheel or command at 2 RPM or more at the 1 s mark, or no VESC status under 200 ms old to prove the chair is stopped.
  - `DBG BTN <ms> src=<lean|remote|disarm|cal> us=<µs LOW> q=<0|1> k=<p|b|g> mode= imL= imR= iinL= iinR= rpmL= rpmR= vin=`: one line per LOW pulse on a button line, when it ends (`src/button_guard.h`). `<ms>` = when it started; the currents (motor `im`, battery `iin`), RPM and battery voltage are the latest VESC status at that moment. `q=1` is the qualified press itself; `k` = press, bounce (within 50 ms of a press, or chatter while held) or glitch (anything else). At most ~20 lines/s; the rest are counted (`DBG IO bd=`). Table `btn`.
  - `DBG EVT <ms> stop-guard <L|R> on|off meas= cmd= n=`: the stop-band guard (`src/stop_band_guard.h`) replaced a near-zero or reversed RPM command on a wheel still rolling with ±8 RPM in its own direction (`on`), or let go below 11 RPM (`off`). `cmd` = the command before the guard, `n` = engagements since boot. At most one line per wheel per 100 ms.
  - Once a second (each on its own 20 Hz tick, so no burst overruns the HC-06):
    - `DBG SENSORS`: raw, floors, W, seat load, seated/calibrated/railed flags, `layout=PLUS|CORNER`.
    - `DBG CORNER` (corner layout): neutral, relaxed posture, the no-output box and full-lean box (left/right/back/front, inches), `reachCal`, the empty-plate baseline in use and `auto=1` when the empty-seat zero set it (`chair_sql.py` table `corner`).
    - `DBG VESC`: per VESC (`side=L|R`), every CAN status frame (1–5): age, frames, ERPM, current, duty, MOSFET and motor temperature, voltage, input current, current peaks since the last line (`ipk`, `iinpk`), Ah/Wh used/charged, tachometer, and per-type age `ages=s1/../s5` (`-1` = never sent). Rates (appconf): STATUS_1-4 at 50 Hz (`can_status_rate_1`, `can_status_msgs_r1` = 15), STATUS_5 (voltage) at 5 Hz (`can_status_rate_2`, `msgs_r2` = 16) until `msgs_r1` = 31 moves it to 50 Hz.
    - `DBG VVAL`: per VESC, `COMM_GET_VALUES` (polled 10 Hz alternating, so each VESC every 200 ms; a VESC holds a fault for only 500 ms): fault code, averaged currents, temperatures, `n=asked/replies/lost`, `lat` (slowest reply ms).
    - `DBG SYS`: loop time, control-tick spacing, CPU temperature, CAN rx/tx-fail/error counters, Bluetooth bytes and lines sent and dropped (`drop=`), least TX space.
    - `DBG SD`: the SD card ride log's health (see "SD card ride log" below).
    - `DBG IO`: knobs (position/raw/state), buttons held, pending/active profile, selected/current mode, seated, then per button line since boot, each `lean/remote/disarm/cal`: `gl` glitches, `glMaxUs` longest glitch (µs), `pr` qualified presses, `bn` bounce pulses, `bd` pulses with no `DBG BTN` line, and `bl` pulses lost before the loop saw them (all lines). Firmware before 2026-12-01 evening sent `glE`/`glL` instead (loop samples, not pulses: a single press added thousands).
    - `DYNAMIC_GAINS`.
  - The dashboard hides `DBG` lines from its console. Its **Motor controllers** cards show each VESC's health (temps, voltage, currents, last fault, frame ages); the **VESC settings** page decodes the `DBG VCONF` dumps into every setting, side by side. Read-only: it never changes VESC settings. On the corner layout it moves the channel tiles to their corners and draws the plate: live CoP with a 2 s trail, neutral (+), relaxed posture (○), the no-output box and the full-lean box.

## SD card ride log (`src/sd_log.h`, written 2026-12-05, saving all the time since 2026-12-08)
Bluetooth lost whole rides (it drops for seconds to minutes and clips 3-6% of lines), so the chair also logs to a microSD card in the Teensy 4.1's own slot. **Log only: nothing in it reaches a motor, a mode or a setting.** **Written without the chair: the always-on version has not run on hardware. Run "Wheels-off check after flashing" at the end of this section before anyone rides.**

- **It saves all the time, armed and riding included.** The control loop never calls the card: it copies each record into a RAM buffer, and a separate thread (TeensyThreads) makes every card call. A hardware timer takes the processor back from that thread after at most **100 µs**, once per millisecond, whatever the card does, so a slow, full, missing, failing or pulled card cannot hold up a control tick or a button (`sd_store.cpp`, top, has the reasoning). Until 2026-12-08 the card was only written in DISARM with the wheels stopped, and an armed stretch kept only its last two minutes; that is gone.

- **Getting the data:** USB cable in, chair in **DISARM and standing still** (battery on or off), nothing else on the Teensy's USB port:
  ```powershell
  python -X utf8 tools\sd_pull.py              # every log not yet in logs\sd\, checked, decoded. Ends: PULL OK: n files, x MB
  python -X utf8 tools\sd_pull.py --list       # what is on the card
  python -X utf8 tools\sd_pull.py --delete     # ...and delete each from the card once it is here and checked
  python -X utf8 tools\chair_sql.py --file logs\sd\LEAN0007.BIN "SELECT ..."   # reads the .BIN directly
  python -X utf8 tools\brake_report.py --file logs\sd\LEAN0007.BIN             # so do lowspeed_report.py and drag_asym.py
  python -X utf8 tools\sd_decode.py logs\sd\LEAN0007.BIN                       # LEAN0007.csv (one row per sample) + LEAN0007.tap.csv
  ```
  - `LEAN0007.tap.csv` is the log written the way the tap writes Bluetooth logs, so every tool with `--file` reads it. `host_time` in it is the Teensy's **uptime**, not the time of day: line a ride up with the tap log through `time_ms`.
  - Tables an SD log fills: `t` (**50 Hz**, not 20; F/B/L/R/total/userWeight/boost are NULL), `raw`, `cop`, `motor` (currents, duty, voltage; the smoother's internals are NULL), `slip` (gyro as logged; `yawWheels`, `accL/R` recomputed by the decoder), `evt`, `vfault`, `sys`, `batt`, `sd`, `msg`. Not in an SD log: `blc`, `sens`, `corner`, `vesc`, `vval`, `io`, `btn` (the 1 Hz dumps and `DBG BTN` are not stored; adding one is one line in `sdlog::keepLine`, at the cost of buffer time).
  - The file being written is fetched as far as it has got, every time, and cannot be deleted while it is being written.
- **What is logged:**
  - About **50 samples a second** (on each new pair of VESC STATUS_1 frames; 40/s with a VESC silent): millis, mode, lean speed and turn, target / sent / measured RPM per wheel and the age of each measurement, motor and battery current, bus voltage and duty per side, centre of pressure x/y and its offset from neutral, the four raw sensor counts, each VESC's gyro yaw (`gyro_yaw.h`), pivot weight, braking level, and flags (stop guard L/R, seated, safety brake, stopped).
  - As text, when they happen: every `DBG EVT`, `DBG VFAULT`, `DBG REGEN`, `DBG BENCH`, `DBG VWRITE`, the plain messages (`Mode: LEAN`, ...), `DBG BOOT` with the build stamp every 5 s; and once a second `DBG SYS`, `DBG BATT`, `DBG SD`.
  - **About 3.6 kB/s** into RAM (3.2 kB/s of samples). The buffer is 448 kB of RAM2: **about two minutes** of a card that cannot keep up (stalled, missing, being mounted again). Past that the **oldest** records are dropped, counted (`DBG SD drop=`), and the gap is marked in the file (`SD DROP` in the decoded log).
- **When the card is used** (all of it from the card thread):
  1. **Sectors, continuously:** a 512-byte sector as soon as one is full (about every 0.14 s), a part-filled one after 250 ms. Into a pre-allocated file, by sector number: **no file-system write while riding**.
  2. **A commit every 500 ms** (the card puts what it holds into flash). `cmtUs=` = the slowest.
  3. **File-system work** only at: power-on (mount, cut the previous file to length, open a new one), after a card failure (mounted again, new file), when a file fills (64 MB, about 4.5 h; one in its last eighth is swapped at the first DISARM standstill), and `SD RM`. **When the card has no room for the next file, the oldest `LEAN*.BIN` files are deleted until it has** (`del=`); nothing else on the card is ever deleted.
  4. **USB commands** (list / fetch / delete): only in DISARM with the wheels stopped; arming or rolling ends the transfer.
- **`DBG SD <ms> st= file= kb= buf= peak= drop= wr= maxUs= slow= cmtUs= err= openMs= age= cmt= totKb= stall= errs= last= mounts= del= rew= hung=`**, once a second (`chair_sql.py` table `sd`): `st` = `ok`, or what is wrong; `kb` written to this file, `totKb` since power-on; **`age`/`cmt` = ms since the last sector / commit: the "is it saving right now" numbers**; `buf`/`peak` = bytes waiting in RAM now / most this second; `drop` = records/bytes lost because RAM filled; `wr` = sectors written; `maxUs`/`slow`/`stall` = slowest sector write, writes over 2 ms, card calls over 100 ms (wall time: a write the loop interrupted reads about 1000 µs, which is the design working, not a slow card); `errs`/`last` = failures since power-on and the last one; `mounts`; `rew` = sectors written again into a new file after a failure; `hung` = card-thread restarts.
- **When something is wrong** the chair drives exactly as before, records keep going into RAM (about two minutes of it), and the card is tried again after 1 s, then 2, 4, ... up to once a minute. `DBG EVT sd-error why=` each time.
  | `st=` | Meaning |
  |---|---|
  | `starting` | power-on, the card not mounted yet (normally well under a second) |
  | `no-card` | no card, or it does not answer. **A card put in later is found** (within a minute) |
  | `bad-format` | a card with no FAT32/exFAT volume |
  | `no-space` | no room for even a 4 MB file after deleting every old log |
  | `write-error` | a write, commit or file operation failed; mounted again, new file. Sectors not yet committed go again into it (`rew=`) |
  | `stalled` | the card said busy for 5 s straight; mounted again |
  | `hung` | a card call never came back (60 s); the thread was restarted (`DBG EVT sd-hung`, at most 5 times) |
  | `off` | `SD_LOG_ENABLED` is false in `main.cpp` |
- **Power cut / e-stop:** the file system is not written while riding, so a cut cannot damage it or any earlier sector. **Lost: about the last 0.75 s** (under one sector in RAM, plus what was written since the last commit; the native test cuts the power at every sector of a ride and loses at most 0.58 s). If the card was stalling when the power went, what was waiting in RAM is lost too (`buf=`). The next power-on cuts the file to its last whole sector. A cut during file-system work (power-on, a new file) cannot touch earlier files' data, but is only as safe as the card and FAT/exFAT make it.
- **Files:** `LEAN0001.BIN`, `LEAN0002.BIN`, ... one per power-on, plus one per full file or card failure (the number is kept in `LEANSEQ.TXT`; the Teensy has no clock); the header's `part` counts the files of one power-on. Pre-allocated at 64 MB (a PC shows 64 MB until the card is next mounted). Format unchanged (version 1): `src/sd_log.h`. Any FAT32 or exFAT card works.
- **USB protocol** (USB serial only, never Bluetooth; `src/sd_store.cpp`): `SD LS`, `SD GET <name> [offset]`, `SD RM <name>`, `SD STOP`, each a line. Replies are lines starting with `SD ` among the telemetry: `SD FILE <name> <bytes> <0|1 being written>`, `SD LS OK n=`, `SD GET OK <name> <bytes> <offset>`, `SD DATA <offset> <length> <crc32>` + that many raw bytes, `SD END <name> <bytes> <crc32>`, `SD RM OK <name>`, `SD ERR <verb> why=<reason>`. Only names of the form `LEAN<digits>.BIN` are accepted. The card thread reads 2 kB at a time and the loop sends it; speed **not measured**.
- **Wheels-off check after flashing** (before anyone rides; chair on blocks, seat empty, tap running). Before flashing, note `DBG SYS loopMax=` and `ctrl=` on the current firmware (12/05: `loopMax` about 255-300 µs, `ctrl=5/5`).
  1. Card in, power on, DISARM: `DBG EVT sd-open st=ok` within a few seconds; `DBG SD st=ok`, `wr=` climbing about 7 a second, `age=` under 400, `cmt=` under 700, `buf=` under 3000.
  2. LEAN (or REMOTE), wheels spinning, 2 minutes: `DBG SD` stays `st=ok`, `age=` and `cmt=` under 1000, `drop=0/0`. **`DBG SYS ctrl=` reads `5/5` on every line and `loopMax=` stays under about 450. STOP if `ctrl` max is 7 or more, `loopMax` goes over 1000, or a wheel jerks or brakes by itself.**
  3. Still armed and spinning, pull the card out: `DBG EVT sd-error`, then `st=no-card`, `buf=` climbing; same STOP rule; press DISARM and check it answers at once. Card back in: within a minute `sd-open` again, `st=ok`, `buf=` drains, `rew=` above 0.
  4. Armed and spinning, e-stop. Power on, DISARM, `sd_pull.py`: the files decode and the last one ends within about a second of the cut (`time_ms` against the Bluetooth log).
  - On a STOP, or `hung=` above 0: set `SD_LOG_ENABLED = false` in `main.cpp`, flash, and bring Claude the numbers.

## Changing firmware settings live (`chair_config.py`)
- Talks to the chair through the tap's bridge (the tap must be running), so it works alongside the dashboard. Windows Python, stdlib only:
  ```powershell
  python -X utf8 tools\chair_config.py list [--json]              # id, group, name, value, default, limits, units
  python -X utf8 tools\chair_config.py get "forward" 92           # case-insensitive substring or id
  python -X utf8 tools\chair_config.py set "full lean left" 1.8 "deadzone" 0.3   # RAM only (dashboard Apply)
  python -X utf8 tools\chair_config.py save                       # persist (dashboard Save); revert drops RAM edits
  ```
- `set` checks every value against the firmware's min/max before sending anything, prints `old -> new` as acknowledged by the chair, and refuses ambiguous names (use `Group / Name` or the id). Set/save/revert work only in **DISARM**: the firmware refuses otherwise (exit code 3). Writes are never retried; on a missing ACK, `get` to check.

## Changing VESC settings over Bluetooth (`vesc_set.py`)
- **SET_MCCONF/SET_APPCONF store to the VESC's flash.** A change stays across power cycles until it is changed back. Every write first saves a snapshot to `logs/vesc-snapshots/<time>.json`; `revert` puts one back.
- Through the tap's bridge, like `chair_config.py`:
  ```powershell
  python -X utf8 tools\vesc_set.py show [field ...]            # both sides, from the latest DBG VCONF dump in the tap log
  python -X utf8 tools\vesc_set.py show --live                 # asks the VESCs instead (a lost radio line can't mislead it)
  python -X utf8 tools\vesc_set.py set s_pid_kp=0.005          # dry run: live old -> new per side (--both is the default)
  python -X utf8 tools\vesc_set.py set --left l_current_min=-18 --yes
  python -X utf8 tools\vesc_set.py set can_status_msgs_r1=31 --yes   # battery voltage (STATUS_5) at 50 Hz instead of 5 Hz
  python -X utf8 tools\vesc_set.py snapshot
  python -X utf8 tools\vesc_set.py revert logs\vesc-snapshots\<time>.json --yes
  ```
- **Writable fields only**, each with bounds (reasons in `tools/vesc_set.py` `ALLOW`, same table in `src/vesc_patch.h`): speed PID (`s_pid_kp/ki/kd/kd_filter/min_erpm/ramp_erpms_s/allow_braking`), `l_current_max/min`, `l_in_current_max/min` (regen ≤ 10 A), `foc_hall_interp_erpm`, `timeout_msec`, `timeout_brake_current`, `can_status_rate_1/2`, `can_status_msgs_r1/r2`. Never motor parameters. Cross-field: `|l_current_min| ≤ l_abs_current_max / 2`, `l_current_max ≤ l_abs_current_max / 1.5`, `msgs_r1` keeps STATUS_1. For a live, non-stored regen limit use the regen-limit setting instead.
- **The Teensy refuses unless** DISARM with the safety brake off, both wheels under 3 RPM, both VESCs reporting (STATUS_1 < 200 ms), no other VESC job and no bench test. It then reads the live config, writes only if every field still holds the value the tool read (compare-and-swap; otherwise `stale`, nothing written), sends the whole config, reads it back and checks it. Arming or rolling before the write goes out aborts it unwritten. The mode LEDs blink when a write lands. Exit codes: 0 done, 3 refused, 4 failed (stale, verify, no reply), 2 link trouble.
- Lines: `DBG VWRITE <ms> tok=<n> L|R mc|app start id= n= <off>:<old hex>><new hex>,...`, then `cas-ok`, `send`, `acked`, `stale at=`, `retry`, `set-unacked`, `verify-diff at=`, and `done result=<ok|stale|aborted|no-reply|VERIFY-FAILED|...> why=...`. Refusals: `DBG VWRITE <ms> L|R mc|app refused why=<moving|not-disarmed|...>`. Reads (`show --live`, and every `set` reads first) log `read` instead of `start`. The config it read is also streamed as `DBG VCONF`, so `show` is fresh afterwards.
- The boot-time apply job (`src/vesc_apply.h`, 2026-11-22) is retired: both VESCs already hold its values, and with Bluetooth changes it would only log a misleading abort at every power-on.

## Wheels-off bench test (`src/bench_test.h`)
- **Wheels off the ground, nobody in the chair, DISARM** (DISARM LED steady, not blinking: a blinking safety brake refuses it; press DISARM to clear). Then:
  ```powershell
  python -X utf8 tools\chair_config.py set "bench" 1      # RUN; "bench" 0 aborts
  python -X utf8 tools\bench_report.py                    # after it ends: table + chart in ../experiments/
  ```
- About 65 s, both wheels on the same command: creep 3/5/8 RPM (3 s each; 300 min ERPM ≈ 5.2 wheel RPM), 15/30/60/90 RPM forward then reverse (5 s each, stats over the last 2 s), brake to still, 0→60→0 steps twice (3 s each), spin to 90 RPM, 15 A brake.
- **Starts only if** DISARM, seat empty, safety brake off, no VESC settings write running, both VESCs' STATUS_1 under 200 ms old and no fault code, both wheels under 3 RPM. Otherwise logs `DBG BENCH ... refused why=...` and sets the field back to OFF.
- **Aborts** on the seat becoming occupied, a VESC silent for 200 ms or reporting a fault (a new fault episode counts too), the field set to OFF, a stop/spin-up/brake step timing out (6 s), the safety brake latching, or a VESC settings write starting (it can't start during a run anyway): 15 A brake until both wheels are under 3 RPM (at most 4 s), then zero current. Leaving DISARM stops it at once (the new mode owns the motors). Manual stops: `set "bench" 0` or the e-stop.
- **Buttons don't stop it** (2026-12-01: noise on the CAL line kept aborting runs with nobody touching the chair). Each pulse is logged as `DBG BENCH <ms> btn src=<line> us=<dur> q=<0|1> step=<step>` (plus the normal `DBG BTN`). A qualified press that changes the mode (REMOTE, LEAN, a DISARM hold into ASSIST) still ends it as `why=mode`.
- While it runs the CAL LED blinks fast.
- The field is **RAM only**: never in EEPROM or a profile, OFF at power-on, OFF when the routine ends, and setting it doesn't trigger the 2 s auto-save.
- Lines: `DBG BENCH <ms> begin|refused|abort|released|done ...` and per step `step=<name> start|sum|end`. `sum` carries per side `i`/`isd` (motor current mean/sd, A), `rpm`/`rsd`, `ok` (reached the setpoint within 10% or 1.5 RPM); steps add `t90` (ms), `ovs` (% overshoot), `setl` (ms to stay within 5%, -1 never); brake adds `stopL/stopR` (ms to < 3 RPM). Raw data: the 20 Hz CSV (actual RPM) and `DBG M` (currents).
- `bench_report.py` flags current asymmetry > 25% (holds above 0.5 A), RPM ripple > 10% of the setpoint, and missed setpoints. `--list`, `--run N`, `--file`, `--no-html`.

## Regen limit test (`src/regen_limit.h`)
- Finds where the battery's protection board trips on regen. Up to the 7.5 A baseline a raise goes in any mode; above it, **DISARM**. Step up by at most 2.5 A per set (lowering is unlimited, 3–10 A):
  ```powershell
  python -X utf8 tools\chair_config.py set "regen" 5      # then 7.5; "regen" 3 goes straight back
  python -X utf8 tools\chair_config.py get "regen"        # 3.0 again means it fell back by itself
  ```
- Sends CAN `CONF_CURRENT_LIMITS_IN` (23, not stored) to both VESCs: `l_in_current_min` = −setting, `l_in_current_max` as read from the VESC. RAM only on both ends: a Teensy or VESC power cycle is back at 3 A / −3 A. Raises wait while a Bluetooth VESC write runs, until both VESCs are read back, and (above 7.5 A only) for DISARM; a raise the controller is handed early is refused (`DBG REGEN refused why=`).
- **Falls back to 3 A on its own** (both VESCs and the setting): an `OVER_VOLTAGE` fault, the bus over 56.5 V, or 1.5 V above its 2 s minimum during regen (`DBG EVT <ms> regen-trip vin= iin= limit= why=fault|over|rise`); a VESC silent for 500 ms; a read-back that disagrees (`regen-reset why=`). Thresholds: `drive_constants.h`.
- Lines: `DBG REGEN send|read|refused ...`, `DBG REGEN set=<A> id=<vesc> readback=<A> ok=<0|1> max=<A>` after every send, and 1 Hz `DBG BATT lim= rbL= rbR= iinMinL= iinMinR= vinMaxL= vinMaxR= vmin2s= trips=` (per-side peak regen current and peak voltage each second; `vmin2s` is the trip reference, the 2 s bus minimum at rest or in regen, so discharge sag never counts; `chair_sql.py` table `batt`).

## Braking and low-speed test reports
Numbers within seconds of a run, from the tap log (live `current.csv` by default; `--file` takes `.csv` or `.csv.gz`). All three build on `chair_sql.load()` through `tools/drive_log.py`, and take `--since HH:MM[:SS]` or `--last N` (minutes; faster on long logs) and `--html` (charts on one time axis in `../experiments/`).
```powershell
python -X utf8 tools\brake_report.py --last 5 --html     # one row per stop + summary per regen limit
python -X utf8 tools\lowspeed_report.py --since 18:50    # starts, low-speed stops, creep/spin segments
python -X utf8 tools\drag_asym.py                         # left/right drag at matched steady speed
```
- **`brake_report.py`**: per stop: start speed, time to 5% and to standstill (spec B: 5% within 0.5 s), distance, peak/mean deceleration, L/R swerve, peak motor current, peak battery (regen) current per side and total with `pin` when it reached the regen limit in force, bus voltage min/max and rise over rest, stop-guard, faults, disarms, and `TRIP` (bus ≥ 56 V or +3 V over rest, an OVER_VOLTAGE fault, or the firmware's `regen-trip`) / `trip?` (both wheels let go, or the log going silent). It warns when bus voltage is too slow to see a spike (today ~1.5 Hz per side) and uses `DBG BAT` / `DBG BATT` lines when the firmware sends them. Stops under 1 m/s and re-leaned slowdowns are hidden unless something happened (`--all`). Docstring lists every column.
- **`lowspeed_report.py`**: dead band = 300 ERPM = 5.2 wheel RPM. Starts (delay until the command leaves the dead band, first motion, past 5.2 RPM, overshoot, jerk), stops from under 25 RPM (time to still, roll-back), and segments with a target under 15 RPM (error vs target and vs command, lag, ripple, jerk p95, time stuck in the dead band, L/R in spins).
- **`drag_asym.py`** (also at the end of both reports, or alone with `--asym`): motor current L vs R at matched, steady speed (no turning, starts or stops), binned 5-12/12-24/24-45/45-75/75+ RPM, with a 95% block-bootstrap interval, split into bench runs and driving. VESC motor current is signed by power, so forward and reverse compare directly.

## Watching a live test (`chair_status.py`, `chair_watch.py`)
Read these instead of grepping `current.csv`. Both repair lines the radio ran together or clipped, and share their event logic (`tools/chair_lines.py`).
```powershell
python -X utf8 tools\chair_status.py                      # one screen: the last 30 s (--last N, --since HH:MM:SS [--until], --json)
python -X utf8 tools\chair_watch.py --quiet-bench         # run in background: one line per event
python -X utf8 tools\chair_watch.py --replay --since 19:28 --until 19:30   # the same lines for a past stretch
```
- **`chair_status.py`**: ALERTS first (faults, regen trips, safety brake, sensor disarms and, on a testing build, the `would-disarm` lines (rail, cop-jump, seat-empty) that did not disarm, link drops, battery off, a VESC not reporting, new firmware, failed VESC writes, bench aborts, button glitches per line with bench step and speed band, CAN TX failures, Teensy drops, hot FETs, bus outside 48–57 V, clipped lines > 6%), then one line each for link, firmware, mode, VESC L/R, VESC settings (latest `DBG VCONF` dump, L≠R flagged), regen, buttons, sensors (with CoP jumps that did not disarm, `cop-jump-live`), drive and activity (bench run with `bench_report.py`'s verdict, VESC writes). Under 1 s on a 5-hour log: it seeks to the window (plus 5 min of context) instead of reading the file.
- **`chair_watch.py`**: follows `current.csv` through tap restarts. Prints immediately: VESC faults, regen trip/reset/refusal, link down/up (flapping folded into one line), boots and restarts with the firmware stamp and battery state, battery on/off, a VESC that stops reporting, mode changes (with the brake and sensor-fault disarms of the same second), CoP jumps with every channel live (`cop-jump-live`, no disarm), `would-disarm` lines (first at once, repeats within 10 s counted), VESC writes, bench start/end. Button glitches: at most one line per 10 s per button line (count, bench step, RPM, motor current); `--quiet-bench` holds them to the end of a bench run. Clipped lines and stale data: at most one line a minute, only when worse than normal.
- Things it knows about this chair: the HC-06 clips 2–4% of lines all the time; with the battery off the right VESC sits at ≈4.8 V on standby (and logs a DRV fault), the left goes silent; switching the battery on restarts the Teensy, so a "restart while the link was down" is found from the uptime.

## Reading the data
- **SQL:** `python -X utf8 tools\chair_sql.py "SELECT ..."` (also `--schema`, `--trend N`, `--file <csv>`; `--file` also takes an SD card log, `logs\sd\LEANnnnn.BIN`).
  - Tables: `t` (telemetry rows), `raw` (20 Hz raw), `sens`, `corner`, `cop`, `blc`, `slip`, `vesc`, `vval`, `vfault`, `motor`, `sys`, `sd`, `io`, `btn`, `evt`, `msg` (text lines; `kind` `TAP`/`CORRUPT`/...). `--schema` lists the columns.
  - VESC settings: `python -X utf8 tools\vesc_conf.py [log] [--all] [field ...]`.
- **Quick look:** `python -X utf8 tools\chair_status.py` (see above), or `tools\chair_summary.py [secs]`.
- **Experiment tools** in `../experiments/tools/`:
  - `auto_sweeps.py`: finds lean sweeps automatically and gives range and curve.
  - `cop_inches.py`: centre of pressure in plate inches.
  - `compare_math.py`: compares lean-math versions on the same sweeps.
  - `replay_cop.py`: runs a log through the firmware's corner-layout math (constants read from the firmware source) and prints speed/turn per hold. `--hold NAME=HH:MM:SS-HH:MM:SS` for any log's holds (default E9), `--passive HOLD` for the relaxed posture, `--trace` for the whole sweep, `--jumps` for tick-to-tick CoP change and dead-channel jumps.
  - `sweep_analysis.py`
- **Facts:**
  - Zero force ≈ **372** raw on every sensor (amplifier offset).
  - Centre of pressure = Σ(force·position)/Σforce, using raw − 372.
  - Riders: Mason ≈ the rider's size; Charles is heavier.

## Uploading firmware
- `pio run` builds; `pio run -t upload` uploads (native Windows `pio`, a uv tool).
- `powershell -ExecutionPolicy Bypass -File tools\upload_on_plug.ps1` (run in background) waits for the Teensy on USB (VID 16C0) and uploads the current build once, if it differs from the last one uploaded. `-Watch` keeps going: every plug-in gets the latest build.
- Teensy USB shows as COM3.
- WSL leftovers, kept for anyone still on Linux/WSL: `tools/upload_on_plug.sh [--watch]` does the same under WSL (it asks Windows through `powershell.exe`), and `wsl_upload.py` makes `pio run -t upload` under WSL hand off to the Windows Teensy tools. On Windows and plain Linux `wsl_upload.py` does nothing.

## Tests
- Native on Windows, no WSL: `python -X utf8 tools\run_tests.py [native|tools|viewer|all] [--changed] [-j N]`. About 6 s warm, 16 s cold. One line per test, a summary, exit code 1 on any failure.
- Compiler: zig's bundled clang. One-time install, no admin, ~400 MB under `%APPDATA%\uv\tools`: `uv tool install ziglang`.
- A test recompiles only when its sources or any header it includes change (content hash; cache in `.pio/native-tests-win/`). All tests compile and run in parallel.
- `--changed` runs only what uncommitted edits touch: `src/` and `tests/native/` edits rerun the native tests that include the edited file; `tools/` edits rerun the tools tests; `debugViewer/` edits rerun the dashboard tests. `--since origin/main` also counts commits after that ref.
- Dashboard Python tests use `debugViewer/.venv-win` (the runner creates it with `uv` from `requirements.txt` on first use; `VIEWER_PYTHON` overrides).
- Windows-only differences from g++ (all in the runner, none in firmware code): `-fno-sanitize=undefined` and `-ffp-contract=off`, plus `tests/native/host_libm/glibc_logf_powf.cpp`, glibc's exact `logf`/`powf`, so `plus_golden` matches bit for bit. One dashboard test (wired USB monitoring, which needs Linux's `pty`) is skipped on Windows.
- Linux/WSL (Mason): `./run-tests.sh` still works as before (g++).

## Plate and sensors (as of 2026-11-22: rectangle)
- **Rectangle layout** since 2026-11-22, one sensor per corner. Channels keep their pin names: **F = front-left, B = back-left, L = back-right, R = front-right** (re-mapped 2026-12-01 after a rewire; before that F = back-left, B = back-right, L = front-left). Positions (inches from the old plus centre) live in `src/driveModes/lean_layout.h`.
- **Firmware setting `Sensor layout`** (dashboard, Lean control): `CORNER` (default) steers from the centre of pressure; `PLUS` is the old math, kept intact. Changing it needs a recalibration.
- **Buttons (2026-12-01):** a press counts once its line has been LOW without a break for 20 ms (DISARM 5 ms); release needs 20 ms HIGH. A spike on a line does nothing (`DBG BTN k=g`).
- **Corner calibration (every LEAN entry):** every CAL press is a **1 s hold**, and only with the chair stopped (both wheels and commands under 2 RPM); calibration starts at the 1 s mark, not on release. Shorter, or while moving: `DBG EVT cal-ignored`.
  1. Sit upright and engaged (**active neutral**), hold CAL 1 s: sets neutral. The calibrate LED then blinks slowly for 10 s.
  2. Optional, within those 10 s: relax (**passive**), hold CAL 1 s again: records the relaxed posture, so slumping doesn't creep forward. Forward reach is then measured from the relaxed point.
  3. Optional: keep either hold going past **4 s** (the CAL LED blinks fast), lean forward, back, left, right, then release: sets this rider's full-lean reach (each ≥ 1.2"). It ends in DISARM (issue #12). The reach is kept until a reach setting changes, the seat is empty for 3 s (new rider), or the profile changes.
  - A press with any corner carrying almost nothing (< 50 counts or < 5% of the load) is rejected: check that sensor. The LED stays on.
- **Braking lean compensation (2026-12-01, `src/brake_lean_comp.h`):** setting `Braking lean compensation` (id 97, Lean control / Corner layout reach), inches per m/s², 0–3, **default 0 = off**. Slowing down throws the rider's upper body forward; the CoP moves forward and the chair eases off the brake (logged: target 155 → 46 RPM on the lean-back, then back up to 118 RPM during the stop). With a gain set, the firmware takes `gain × deceleration` (at most 3") off the CoP's y before the lean command, only while rolling forward and slowing; it fades out between 0.5 and 0.2 m/s and is zero in reverse, with wheel speeds over 100 ms old, and outside LEAN. The jump check, `DBG COP` and calibration keep the measured CoP.
  - Tuning: log stops with the setting at 0, read the forward CoP lurch per m/s² off `DBG BLC` (`y` against `a`), set a gain below that, then step up. Too high feeds back: slowing reads as a back lean and brakes harder.
  - `python -X utf8 tools\chair_config.py set "braking lean" 0.3` (DISARM only), `0` switches it off.
  - **Tested only on straight full-speed stops, one rider (E15, 2026-12-01).** 0.3 felt good there. 0.5 was right for the hard stops but dragged at 0.5–1.0 m/s² while the rider leaned forward: any slowdown shifts the lean back, which slows the chair further. Nothing is known about turns, gentle slowing, slopes, reverse or game play (Charles: "just because we got that feeling good doesn't mean it will feel good everywhere else"). Planned: no shift below about 1 m/s² of deceleration. Treat any gain as untested outside hard stops and keep the default at 0 until it has been ridden across ordinary use.
- **After every restart the regen limit goes to 7.5 A by itself** (`REGEN_LIMIT_BASELINE_A` in `src/drive_constants.h`; 8.5 A from the 2026-12-02 build until the team moved it to 7.5 A on 2026-12-08, so a chair on an older build still goes to 8.5 A). The chair sends it to both VESCs within a second or two of power-on, in any mode (armed included, since 2026-12-15), and logs `DBG REGEN send set=7.5` for each (no `regen-raise` line at power-on any more). Both VESCs still store −8.5 A, so the first read-backs after power-on say 8.5; the Teensy sends 7.5 A at once. Before riders go, still check the read-back: `chair_status.py` must show `Regen limit 7.5 A (read-back L/R 7.5/7.5)`. It falls back to 3 A, and stays there until the next power-on, on a suspected battery trip, a silent VESC or a read-back mismatch. With the motor limit at −24 A, riding at 3 A makes the braking current surge to about −30 A as the chair slows (E15), so treat a fallback as "stop and fix": `set "regen" 5.5`, then `7.5` (DISARM is no longer needed up to 7.5). A Bluetooth VESC write (`vesc_set.py set`) stores the live limit on the one VESC it goes to: −7.5 A while the chair holds 7.5 A, replacing the −8.5 A stored there; that is intended. A write is refused (`regen-raised`) while a VESC holds more than 7.5 A. Only tested on a mid-charge pack, and at 8.5 A.
  - The old `Button debounce` setting (id 41, unused) was retired to make room: a dashboard profile upload was at 413 of 415 bytes.
- **Braking turn fade (2026-12-01, `src/brake_lean_comp.h`):** setting `Braking turn fade` (id 98, Lean control / Corner layout reach), no units, 0–0.9, **default 0 = off**. In a hard stop the rider throws their upper body back; a small left/right imbalance turns the chair, the turn flings them the other way, and it oscillates. With the setting on, the turn is multiplied by `1 − setting × level`: 0.6 leaves 40% of the turn at full braking, 0.9 (the limit) leaves 10%. The speed command is not touched.
  - `level` (0–1, in `DBG BLC`): 0 at or below 0.5 m/s² of deceleration, 1 from 2.0 m/s², a smooth S-curve between. Only while rolling forward and slowing; it fades out between 0.5 and 0.2 m/s like the lean compensation. It rises as fast as the deceleration estimate (90 ms) and falls slowly (0.4 s time constant), so steering comes back over about a second after a stop instead of snapping back. Zero at once outside LEAN and with wheel speeds over 100 ms old.
  - Tuning: log hard stops with the setting at 0 and look at `level`, `x` and `alat` in the `blc` table (does `x` swing with `alat`?), then try 0.3–0.5 and step up.
  - `python -X utf8 tools\chair_config.py set "braking turn" 0.5` (DISARM only), `0` switches it off.
  - Storage: no setting was retired for it. The dashboard's profile upload now has its own limit (480 bytes; it is at 421) instead of sharing the 415 a profile slot stores. The EEPROM layout is unchanged, so saved settings and profiles load as before and give this setting 0. A stored profile is now 408 of 415 bytes: **the next float (8 bytes) will not fit** without a storage-format change or retiring a field. Use the dashboard from this commit with this firmware: an older dashboard page refuses to save a profile ("exceeds the profile slot capacity").
- **Sensor faults disarm LEAN:** a raw reading ≤ 340 or ≥ 4000 on any channel (both layouts), or, on the corner layout, the CoP stepping more than 0.75" between control ticks (a sensor dropping out).
- **Empty-plate baseline:** configured under "Corner layout sensors" (with per-channel gains, all 1.0). While DISARMED with the seat empty and steady for 3 s, the firmware re-zeroes it in RAM (logs "Empty plate re-zeroed"), if within 30 counts of the configured value. Reseating the plate moved it ≈10 counts (391/406/427/400 → 383/396/420/404).
- **Accuracy (E12, plate on):** 28.2 lb at four known spots located within 0.4" (typically 0.25") with gains 1.0. See `../experiments/README.md`.

## Plate and sensors (as of 2026-11-21, plus layout)
- **Sensors:** FlexiForce A502 force sensors in a plus, each through an MCP6004 transimpedance amp. Readings depend strongly on contact area.
- **Top plate:** sits on 1/4" hollow rubber stoppers. Tightening bolts are off; they made no difference.
- **Coordinates:** (0,0) is the plus centre. First hole 2.5" out, then 1" apart. Front/back holes 1–6, left/right 1–5. Current config **F5 B6 L5 R5**; B5 is equivalent.
- **Lean names** to call out: `passive-neutral`, `active-neutral`, `forward`, `back-min`, `back-touch`, `back-pivot`, `left`, `right`, `reseat`. Riders keep their hips passive (the rider is paralyzed from the waist down).
- **Planned:** a square (corner) layout centred ≈1.2" behind the current centre. Do a plate-on known-weight test first. Record footrest and backrest-strap heights in every test: both shift the rider's weight.

## Other context
- PCB (KiCad, plain text): `../pcb/` (README has the pin/net table).
- Design doc text (partly stale, rider and sponsor names redacted): `../docs/cdr/critical-design-review.txt`.
- VESC firmware source excerpts (CAN, FOC): `../docs/vesc-firmware-ref/`.
- Meeting notes: `../notes/` (`2026-11-21-meeting-detailed.md` is the full chronological summary of the 11/21-22 sessions).
- Full chair telemetry from every session (gzipped tap logs): `logs/sessions/`, indexed in its README.
- Issues: `MasonNelson1/lean-control-firmware`, filed as FriChaFri (`GH_TOKEN=$(gh auth token --user FriChaFri) gh ...`; the default gh account is enterprise-blocked).
