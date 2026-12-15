---
name: lean-pitwall
description: "LEAN tuning sessions run through Pit Wall (localhost:7788), a page shared by the team and the agent - start it, arm the watcher, answer on cards with gameplay explanations"
metadata:
  node_type: memory
  type: project
  originSessionId: 88590af1-15a9-45e5-a13a-2d2f085900a2
  modified: 2026-12-09T18:11:55.185Z
---

Charles asked for Pit Wall on 2026-12-09: "this tool is meant to help humans and AI collaborate, so the human and AI needs to be in the loop for everything that happens, we shouldnt be able to do stuff the AI doesnt know about, and the AI should clearly explain the changes it is making on a high level and how we expect it to affect gameplay". He also wanted it "cool and fun to interact with".

- What it is: a localhost page at http://127.0.0.1:7788. It shows live Bluetooth data, radio-call marks, notes, Send to AI, change cards, flash and Bluetooth-set buttons, and a history aligned to the chair clock.
- Where it lives:
  - Code: `wheelchair-firmware\tools\pitwall\` in the main checkout. Committed on main since 2026-12-11. Option builds and flashes use this checkout too (`WORK` = main; `PITWALL_WORK` overrides).
  - Skill: "pitwall" in `~/.claude-hub/skills/pitwall/SKILL.md`. It has the full loop.
- Each session: `pitwall.py up`, then Monitor `pitwall.py watch` with a 30-minute timeout, re-armed on every expiry. When a send arrives, run `pitwall.py context <id>`, then `say` and `propose`.
- Changes reach the chair through cards. A card must state what changes, how it should feel in the game, and what to test; the server refuses one without them.
- `up` starts the server through WMI because T3 stops an agent's child processes at the end of a turn.

**Why:** Charles wants the team and the AI to iterate fast in the same place, with a history that correlates presses with data.

**How to apply:** at the start of a LEAN riding session, open Pit Wall before anything else, and talk to the team through the page as well as the chat. Related: [[lean-iterate-fast-by-flash]], [[lean-start-here-after-2026-12-08]].
