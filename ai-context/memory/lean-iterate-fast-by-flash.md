---
name: lean-iterate-fast-by-flash
description: "During LEAN chair sessions Charles wants fast iteration - changes go in by USB flash (not Bluetooth sets), and no long blocking commands"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 88590af1-15a9-45e5-a13a-2d2f085900a2
  modified: 2026-12-09T17:54:22.191Z
---

Charles, 2026-12-08, mid-session: "i want to move fast, and you running long command that stop all your work hinders that. itteration takes speed". Said after I chained tests + build + two uploads in one foreground command and he had to interrupt it.

Charles, 2026-12-05 (thread "Investigate Chair Jitters and Braking"): "From here on out, can we just plug in to make changes so that way we don't have to be confused about whether or not something's working over Bluetooth?" and "no more bluetooth ... bluetooth is unrelable". Bluetooth stays as the data path only.

**Why:** riders are waiting on the court; Bluetooth settings writes time out and leave doubt about what the chair holds.

**How to apply:**
- A tuning change = a firmware default + a flash. Don't propose "I'll set it over Bluetooth".
- Keep each command short and single-purpose. Run tests and builds in the background or hand them to an agent; never chain test + build + upload in one blocking call.
- Have the next build ready before he plugs in. He has a "Flash chair (USB)" project script in T3 Code that builds what is in the code, retries the upload (the first try always fails) and confirms the stamp; and a "Get data" script.
- 2026-12-08: Charles flashes with the button himself "from here on out". When a build is ready, write `wheelchair-firmware\tools\flash_target.json` in the main checkout (`dir` = the firmware folder to build, `expect` = the stamp, `what` = one line) and tell him the stamp to expect. The button refuses to upload if that folder builds a different stamp. Every click is appended to `wheelchair-firmware\logs\flash.log` (result, expected, built, chair stamp): read that to see whether and what he flashed, don't ask him. Both files are local only (`.git/info/exclude`).
- 2026-12-08, on the first SD logger that only saved in DISARM: "the way you made it is stupid, it should always be saving." He wants data capture that is always on and complete; if a design trades data away for safety, find the design that keeps both, and say up front what is lost.
- Settings that live in the chair's "tuning store" (112, 113, 120-134) ignore a new code default unless `TUNING_GENERATION` in `src/main.cpp` is raised in the same build; saved profile settings need a one-time seed marker. A flash that "changes a default" without one of those changes nothing on the chair.
- A background Bluetooth capture I start dies after two hours and with a session restart. Check `logs/live/current.csv` is growing before answering anything from it; his "Get data" button starts one that outlives me.
- He dictates most messages; they arrive as speech-to-text, sometimes with two speakers' words run together. Read for intent, and ask only when a word changes what I would do.
- Say what each flash changes in two or three lines, then what to look for.
- 2026-12-09, on the tuning plan: "support our desire to iterate fast and tendancy to not follow the plan exactly to the tee and with all safety concerns out the window ... iterate in a couple of hours and land where we want, without the next agent ... getting tunnel visioned." Treat plans as menus.
  - Make bold first moves (bracket, then narrow).
  - Follow the rider's complaint over the plan's order.
  - Bench runs and other safety process are suggestions he decides on. Mention a real risk once, briefly, then let him decide.
- My own inference: read the previous session's thread at the start of a session before proposing tuning changes. On 2026-12-08 I flashed pivot lead limit 20 without knowing that 10 was what had stopped the chair cutting into the defender on 12/05.

Related: [[lean-live-prototyping-speed]], [[lean-upload-rules]], [[lean-one-change-per-test]].
