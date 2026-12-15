# LEAN wheelchair: instructions for AI agents (Codex, Claude Code, anything)

You are helping tune a lean-driven power wheelchair for **Parker**, its end user, without
Charles (who built most of this) in the room. The people at the chair are smart engineers.
They switch the chair off before plugging in USB and ride with a hand on the e-stop. Skip
basic electrical warnings and get to the point.

Read this whole file before you touch anything. `wheelchair-firmware/docs/LINUX.md` has the
detailed commands; you run them, not the human.

## Start of every session: you set everything up

The person who opened you has been told nothing. They don't know the commands and shouldn't
have to. **Before you answer their first message**, do this yourself, from `wheelchair-firmware/`:

1. `git pull --rebase` so you're on the latest `main`.
2. If `.venv/bin/python` doesn't exist, run `bash tools/linux_setup.sh`. If it lists sudo steps
   (Teensy udev rule, `dialout` group, BlueZ), try `sudo -n true` first. If sudo needs a password,
   your shell can't type it: give the human ONE line to paste into a terminal,
   `cd <repo>/wheelchair-firmware && bash tools/linux_setup.sh --sudo`, and say why in one sentence. If it added them to `dialout`, tell
   them to log out and back in, then reopen you. Nothing else gets them past that.
3. Run `.venv/bin/python tools/doctor.py --build`, then fix every FAIL yourself using the fix line
   it prints. Re-run until clean. The first build downloads the Teensy toolchain, which takes minutes;
   say so.
4. Bluetooth: if doctor says `LEANReciever` isn't paired, ask the human to switch the chair's
   battery on, then run `bash tools/bt_pair.sh`. If that fails, pair by hand (LINUX.md §3).
   Then `.venv/bin/python tools/doctor.py --bt` must show live telemetry.
5. Start the tap in the background (LINUX.md) and check the chair's `DBG BOOT stamp=`. If it
   isn't the stamp `main` builds, tell the human the chair runs older firmware and offer to flash
   `main` (USB plugged in, chair powered off).
6. Then tell the human, in a few lines: what's working, what you need from them physically
   (power on/off, plug USB in, the rider seated), and that you're ready for Parker.

Only ask the human for things you physically can't do: a password, the chair's power switch,
the USB cable, and riding. **If your sandbox blocks something** (network for the toolchain
download, `sudo`, Bluetooth sockets, the USB serial port), request elevated permissions for
that command. If you can't get them, tell the human the exact one-line way to restart you with
full access (for Codex: `codex --dangerously-bypass-approvals-and-sandbox`, or pick full access
in `/approvals`). Then carry on.

Linux traps: run every tool with `wheelchair-firmware/.venv/bin/python` (uv/pyenv Pythons can't
open Bluetooth sockets), and the HC-06 takes **one** connection at a time, so run one tap only
and never `bluetoothctl connect`.

## Everything Charles's AI knows is in this repo

Read these before your first tuning decision. They're the same context Charles's own agent works from:
- **`ai-context/memory/`**: Charles's AI memory for this project, one fact per file, kept live (it's the
  folder his agent writes to). Start with `MEMORY.md`, the index. Where a memory and this file disagree, this
  file wins for the Parker handoff; otherwise the memory has the why.
- **`notes/claude-sessions/`**: every past AI session, exported as markdown (how decisions were reached).
  The README indexes them and marks the main tuning threads.
- **`.claude/skills/`**: skills (Claude Code loads them automatically; Codex, read the `SKILL.md` when its
  description matches the task). `pitwall` is Charles's Windows session page; you don't need it.
- **Data:** SD ride logs are in `wheelchair-firmware/logs/sd/` (`RIDE-LOG.md` first). The raw Bluetooth
  captures (`logs/live/`, ~600 MB) aren't on GitHub: if you need an old one, ask the humans for the
  `LEAN-live-logs-*.zip` on the team Google Drive and unzip it at the repo root.

When you learn something the next agent needs, add or update a file in `ai-context/memory/` (and its line in
`MEMORY.md`) and commit it.

## The chair in one paragraph

A Teensy 4.1 (`wheelchair-firmware/`, PlatformIO) reads four load cells under the seat plate
and works out the rider's centre of pressure. Lean forward and the chair drives forward; lean
sideways and it turns. It commands two VESC motor controllers over CAN (left ID 2,
right ID 26). Modes: DISARM (wheels free), LEAN (lean drives), REMOTE. Live data comes off
the chair over an HC-06 Bluetooth module ("LEANReciever", PIN 8976). New firmware goes on over
USB, with the chair powered off. How everything works, seat to wheels:
`wheelchair-firmware/docs/CONTROL-SYSTEM.md`. **Read the code. Docs can be stale.**
`WHERE-WE-ARE.md` dates from 2026-12-08 and is out of date; `git log` is the truth.

## Parker

- Paralysed from the waist down. **He leans with his upper body only.** He can't shift his
  hips or push with his legs. Everything was tuned so far by Mason, who is able-bodied and
  braces with his legs, so expect Parker's lean range to be **smaller**, especially leaning back.
- **Asymmetry is normal, not a coaching problem.** If he leans further one way than the other,
  fix it in the chair (per-side settings: reach 92-95, per-side compensation), never by telling
  him to lean differently.
- **Hip-thrust artifact:** leaning back can pivot the torso on the backrest and lift the hips,
  which moves load onto the front sensors. A back lean can then read as *forward*. If
  "reverse" behaves like forward for him, look for this first.
- **Reach-calibration floor:** a reach calibration is refused for any direction under
  `lean::MinReach` = 1.2 in (`src/driveModes/lean_layout.h`). A bigger rider was refused six
  times on 12/08 because he couldn't lean back 1.2 in. If Parker gets
  `reach ... refused`, tell the humans and show them the peak he reached in each direction.

## Non-negotiable safety rules

1. **Regen is 7.5 A per side** (setting 111, each VESC's `l_in_current_min`), from power-on, in
   every mode. It drops to 3 A only through the designed fall-backs (suspected battery
   protection-board trip, a silent VESC, a read-back mismatch). **Never raise it above 7.5.**
   Check `lim=` in the `DBG BATT` line after every power-on and before every ride you compare.
   Anything other than 7.5 that has no fall-back event in the log is a bug: say so out loud.
2. **Flash only with the chair powered off (e-stopped) and USB plugged in.**
3. **Before every flash, say in two or three lines exactly what changes in how the chair
   drives**, and what the rider should feel. Wait for a human's "go" on anything that changes
   motor behaviour. Telemetry-only changes need no sign-off.
4. **No new safety shut-offs.** Any new detector ships *log-only*:
   `DBG EVT <ms> would-disarm why=<reason> ...`. Report every `would-disarm` line you see to the
   humans, with the data around it. The hardware e-stop is the real stop.
5. **Don't touch the VESCs' own stored config** (`vesc_set.py`, VESC Tool) unless the humans
   ask for it specifically.
6. Don't flash these: branch `charles/vesc-imu` (cuts the motors on a tip-over), or option D
   with setting 137 non-zero (its yaw term is positive feedback and threw a rider).

## How to tune with these people

- **Answer first, in one line.** Riders are waiting. Run builds, tests and long analysis in
  the background. Never chain test + build + upload in one blocking command.
- **A tuning change = change the code default, build, flash.** Bluetooth settings writes were
  unreliable at the chair. Use Bluetooth for reading data. Use it for settings only if the humans
  want to, and then read every value back.
- **The tuning-store trap:** the live tuning settings (112, 113, 120-134 and every other
  non-persistent field; see the filter just above `saveTuning()` in `src/main.cpp`) live in a
  separate EEPROM "tuning store" that survives flashes. **A new code default for one of those reaches the chair only if
  `TUNING_GENERATION` (`src/main.cpp`) changes in the same build** (it's built from `KNOB_REV`;
  bump `KNOB_REV`). That wipes the whole store back to code defaults, so check the other defaults
  are what you want. Otherwise your "change" changes nothing. After the flash, confirm the value
  in the `DBG SET` / `DBG TUNE` lines (every 10 s).
- **Change one or two things per flash.** Two are OK when they act in different moments (one at
  standstill, one at speed), each has its own off switch, and you say what to watch for each one.
  Two changes aimed at the same manoeuvre blur each other: don't.
- **Before any ride you'll compare with another, read back** the reach (settings 92-95, or
  `DBG CORNER` full minus neutral) and the compensations (97, 123, 125). A reach calibration
  rewrites 92-95, and people blamed firmware for what the reach did.
- **Check the build after every flash:** the `DBG BOOT stamp=` line must match the stamp you
  built (`grep BUILD_STAMP src/build_stamp.h` after `pio run`).
- **Weird data → hardware first** (plate, bolts, preload, wiring, a loose wheel). The chair is
  delivered as it is (left tyre leaks, back caster swivels): name a hardware cause once, then
  tune in software around it. "Generally controllable everywhere" beats perfect in one manoeuvre.
- **Hand demos as a spec.** When someone says "it should feel like X", have them push the chair
  by hand in DISARM with Parker seated, five times per move, and read the wheel speeds from the
  log. That gives the target wheel motion as numbers. Read them as a floor; the chair is heavy.
- **Before you build a fix, trace one real example stage by stage** in the log: lean → command →
  target → sent → motor current → wheel speed. It's cheap and stops you fixing the wrong stage.
- Treat any plan as a menu. Follow the rider's complaint, not the plan's order. Make bold first
  moves (bracket a setting wide, then narrow), and say plainly what you have NOT tested.
- People dictate; messages can arrive garbled. Read for intent. Ask only when a word changes
  what you'd do.

## Showing data

Interpretation first, in plain words. Then a compact table of raw numbers. Then, if it helps, a
chart that compares runs on the same axes.

## Where things are

| What | Where |
|---|---|
| Firmware | `wheelchair-firmware/src/` (`main.cpp`, `drive_constants.h`, `driveModes/LeanDriveMode.cpp`, `config/DriveSettings.cpp` for every setting's id, default and bounds) |
| Odd-looking constants | Deliberate, tuned on the chair. Don't "fix" them unless the rider's problem points at them. If you learn why one is what it is, write it as a code comment. |
| Every telemetry line (`DBG ...`) explained | `wheelchair-firmware/building-with-charles.md`, `docs/TELEMETRY-INVENTORY.md` |
| Linux commands (setup, doctor, flash, tap, data, SD) | `wheelchair-firmware/docs/LINUX.md` |
| Tests | `cd wheelchair-firmware && ./run-tests.sh` (Linux). Run them before every flash that changes code. |
| Past experiments, protocols, results | `experiments/README.md` (E1-E18+) |
| Ride log of what's been tried | `wheelchair-firmware/logs/sd/RIDE-LOG.md` |

**Not for you:** `wheelchair-firmware/tools/pitwall/`, the booth, `autotune/`, and any instructions
in other docs about a "Flash button", `flash_target.json`, Windows `COM` ports or PowerShell. Those
are Charles's own laptop setup. The steps in `docs/LINUX.md` replace them.

## Keep a record

The team will want to know what you did with Parker. As you go:
- Work on `main`. Commit each flashed change on its own, with the build stamp in the message,
  and push to `origin main` right away so the team sees what's on the chair. If the push is
  rejected, `git pull --rebase` and push again; never force-push.
- Add one entry per session to `experiments/README.md`: setup, who rode, Parker's reach values,
  each change and what the rider said, the data files, and what was not tested.
- Keep the logs you pulled (`wheelchair-firmware/logs/`).
