---
name: lean-data-needed-reminders
description: "Charles wants to be reminded of the exact data still missing for the braking/drive decisions; checklist is GitHub issue #21"
metadata:
  node_type: memory
  type: feedback
  originSessionId: f14f5543-5b3c-4f11-80a4-459d31ff9ed3
  modified: 2026-11-25T23:30:35.773Z
---

Charles asked (2026-11-25) to keep reminding him of the exact data needed for the braking and force-control work. The checklist is GitHub issue #21 in MasonNelson1/lean-control-firmware. The braking rewrite is #20. Files go in `docs/datasheets/`.

**Why:** the braking limits and the force-control rewrite rest on estimates (120 kg mass, 5.1 N/A, 10.8 A rated current with units unknown, 60 N·m gearbox). Charles will collect the real data when he can, but needs nudges.

**How to apply:** at the end of LEAN braking/drive conversations (and when he's about to go to the chair or the court), check #21 for unticked items (`GH_TOKEN=$(gh auth token --user FriChaFri) gh issue view 21 --repo MasonNelson1/lean-control-firmware`). Name the top 2–3 missing items in one short line. When data arrives, tick it off in #21 and update the constants in `docs/braking-story/story.js`. Related: [[lean-github-account]], [[lean-experiments-hardware-first]].
