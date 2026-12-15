---
name: pitwall
description: LEAN wheelchair tuning sessions through Pit Wall, the localhost page (http://127.0.0.1:7788) where Charles's team and the agent work one loop together - live chair data, radio-call marks, notes, Send to AI, change cards with gameplay explanations, flash and Bluetooth-setting buttons, and a full history aligned to the chair's clock. Use when Charles says "pit wall", "start the site", "tuning session", "we're at the court", "we're riding", or wants to iterate on the LEAN chair from the page.
---

# Pit Wall: tune the LEAN chair with the team

The page is the shared cockpit. The team rides, marks moments, writes notes and presses
**Send to AI**. You read the data, then answer with a plain-words message and change cards.
The team applies a card with one button (flash over USB, or set over Bluetooth). Every press
and every post goes into one history file, stamped with wall time and the chair's own clock
(`time_ms`). That is how a note lines up with the data.

Built 2026-12-09 at Charles's request. The design rule is that **human and AI are both in the
loop for everything**:
- Nothing changes the chair without you knowing. Every press wakes your watcher.
- Nothing changes the chair without a card that says, in plain words, what changes and
  how it should feel in the game.

Code: `wheelchair-firmware\tools\pitwall\` in the main checkout. Run it with Windows Python:
`python -X utf8 tools\pitwall\pitwall.py <cmd>`, from `wheelchair-firmware`.

## Start (every session)

1. `pitwall.py up` starts the server (detached through WMI, so it outlives your turns), opens
   the browser and prints the URL. Running it again is harmless.
2. Arm the watcher with **Monitor**:
   `cd <main checkout>\wheelchair-firmware && python -X utf8 -u tools/pitwall/pitwall.py watch 2>&1`,
   with `timeout_ms` 1800000. **Re-arm it every time it expires.** The page shows "AI away"
   while it isn't armed, and the team sees it. Nothing is lost while it's down: the server
   keeps a cursor and replays what you missed.
3. Read the playbook first: `docs/tuning-options/PLAN.md` on `charles/options-integrated`.
   It covers the loop, the menu of builds, the complaint-to-knob cheat sheet, and the
   anti-tunnel-vision rules. The memory "START HERE" note says where things stand.
4. `pitwall.py say "..." --title "Ready"`. In two or three lines: what is on the chair, what
   is staged, and what you suggest riding first.

## What wakes you, and what to do

| Line from the watcher | Do |
|---|---|
| `TEAM SENT: "..."` | `pitwall.py context <id>`: the send, every note and mark since the last send, ride starts and ends, all with `chair_ms`. Read the data around those times (`logs\live\current.csv` `time_ms`, or the SD logs in `logs\sd` after a flash or pull). Then `say` what you see, and `propose` the next change. Aim for under 5 minutes |
| `TEAM PRESSED: Flash/Stage/Set ...` | Library builds explain themselves. Still `say` one line: what it changes and what to feel |
| `RESULT: ...` | A flash, setting or pull finished. On a failure, say why in one line and what to do |
| `CHAIR stamp` / `fault` / `ride` / `rider` | Note it. Report a fault at once |

Notes and marks don't wake you on their own. They arrive with the next Send. This is
deliberate: the team asked for "hit send to agent".

## Talking back

- `pitwall.py say "text" --title "What I see"`: short, plain, no jargon. Lead with the
  gameplay ("backing up after a stop will start sooner"), then the number that shows it.
- `pitwall.py propose --title ... --change ... --gameplay ... --watch ... [--undo ...] [--risk ...]`
  with one action:
  - `--build D+C`: an option combination (`options_select.py list` in the options worktree).
  - `--flash <firmware dir> <stamp>`: your own build. Edit the knob in the options worktree,
    run `pio run` in the background, read `src/build_stamp.h`. Tuning-store knobs need
    `TUNING_GENERATION` changed (see the playbook).
  - `--set "name=value" [--set ...] [--save]`: settings over Bluetooth. Needs DISARM and the
    tap running. The page reads each value back and only reports success on a match.
  - The server refuses a card without change, gameplay and watch. That is the point:
    the team must see what it does and how it should feel.
- `pitwall.py withdraw <id> --why ...` when a card is stale.
- Two or three changes per card are fine when they act in different moments. Name each.

## The team's side (so you can explain it)

- **Radio calls:** big buttons and keys 1-6 (jitter, slow, threw me, overshot, nailed it,
  weird). Space is a plain mark. They are pinned on the live charts at the chair time.
- **Start/End ride** (key R) numbers the rides, and every event carries its ride number.
- **Rider** picker. Each rider change is an event.
- **Note** (Enter) logs a note; **Send to AI** (Ctrl+Enter) wakes you with everything since
  the last send.
- **Connect BT** starts `chair_tap.py`. **Pull SD** runs `sd_pull.py` over USB. **Flash
  staged** runs the same `flash.py` as the T3 button. It refuses a stamp mismatch, pulls the
  SD card first, and logs to `logs\flash.log`.
- Library: `tools\pitwall\builds.json`. The ten option builds, each with a gameplay
  explanation. Update its stamps if `src/` on the options branch changes (`options_select.py list`).

## The Tune panel (Option E: auto-tune, from 2026-12-09)

The top of the middle column. It runs Caleb's auto-tune for the compensation gains: the
coach shows one rep ("Rep 3 of ~10: roll, lean right to your mark, hold 8 s, then sit up"),
each rep is detected and scored from live data, and the next value comes out either as a
card (Propose mode) or written by itself between reps (Auto mode, capped at 0.05 a step).
It also holds rider profiles (re-apply banner after a restart), a free-ride turn fit, and a
locked REMOTE "chair drives, rider sits still" run. The recipe, and what each event means
for you, is in "How to use the Tune panel" in `docs/AUTO-TUNE-ROUTINE.md` (options branch).
Short version:
- `tune`, `autoapply`, `profile`, `fit` and `drive` events wake you. Rep scores (`tunerep`)
  wait for the next Send.
- After an autoapply, say in one line what the rider should feel.
- The scorer is not validated. If it and the rider's feel disagree, believe the rider.
- Never start or encourage a REMOTE run yourself. Only a person holding the button can.
- Settings writes work in DISARM and LEAN.
- Rehearse with no chair: `PITWALL_FAKE_CHAIR=1` and `pitwall.py replay sim:turn ...`.

The main checkout's `tools/pitwall/`, `tools/autotune/` and `tools/lean_comp_fit.py` are
untracked copies of the options branch's. Re-copy them after changing them there.

## Files

- History: `logs\pitwall\<date>\events.jsonl` (append only), plus `agent.json` (watcher cursor).
- Server log: `logs\pitwall\server.log`. Stop: `pitwall.py down`. State: `pitwall.py status`.
- Builds come from the folder in `PITWALL_WORK`, which defaults to `C:\Users\CharlesFriley\Projects\LEAN-tuning\wheelchair-firmware`, the
  `charles/options-integrated` worktree.
- Test without touching the real history: set `PITWALL_HOME` (history folder) and
  `PITWALL_LIVE` (a CSV to tail), and use `--port 7799`.
