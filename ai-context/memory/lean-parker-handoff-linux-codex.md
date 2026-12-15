---
name: lean-parker-handoff-linux-codex
description: Chair handed off for Parker tuning on Wed 2026-12-16 without Charles or his laptop; a friend tunes from Linux with Codex CLI; Pit Wall is out of scope
metadata:
  node_type: memory
  type: project
  originSessionId: d701ef86-9c5a-43c1-9cbd-967971080c2a
  modified: 2026-12-15T19:40:34.480Z
---

Charles, 2026-12-15: the handoff to tune the chair for Parker ([[lean-end-user-parker]]) is Wednesday 2026-12-16 and Charles (and this laptop) can't be there. A friend runs it on **Linux** with **Codex CLI** (already set up to flash Teensys). Mac is out of scope. Pit Wall is not needed for them ("we can honestly get rid of that").

**Why:** the agent at the chair must behave like Charles's threads do, from repo files alone (Fleet skills and these memories don't travel).

**How to apply:** agent rules for outsiders live in root `AGENTS.md` (root `CLAUDE.md` imports it); Linux commands in `wheelchair-firmware/docs/LINUX.md`. When a lesson from a session matters for anyone tuning the chair, put it in AGENTS.md, not only in memory. Related: [[lean-regen-7p5-per-side]], [[lean-tune-as-delivered]].

**Status 2026-12-15 evening:** all on main at 885ef4d and pushed: AGENTS.md, regen 7.5 A from power-on (never flashed/ridden), Linux tools (linux_setup.sh, doctor.py, bt_pair.sh, docs/LINUX.md). Verified only in WSL; Bluetooth pairing, udev and USB upload on real Linux untested. Charles said leave MinReach (1.2 in) alone.

**Charles, 2026-12-15:** "I shouldn't have to communicate anything with my friend." The friend just opens the agent in the repo; AGENTS.md makes the agent run setup + doctor + pairing + stamp check itself at session start (f52f675). Never put setup steps in a message to Charles for him to relay.
