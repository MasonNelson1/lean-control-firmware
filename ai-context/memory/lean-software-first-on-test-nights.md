---
name: lean-software-first-on-test-nights
description: "During live chair sessions with no time for hardware work, fix in software and flag likely hardware causes for later; only call a stop if it's a genuine safety blocker"
metadata:
  node_type: memory
  type: feedback
  originSessionId: bd780485-9401-4ce1-88d8-c5c7f12b3f58
  modified: 2026-12-02T02:59:50.661Z
---

Charles (2026-12-01, evening chair session): "If we can make this a fix in software, then let's do it. And let's flag things that might be hardware related. But we can't fix anything hardware related tonight." He wants to be told plainly if an issue is serious enough that testing shouldn't continue.

**Why:** test sessions are short. Hardware fixes (filters, plate rework, rewiring) can't happen mid-session, so stalling on them wastes the night.

**How to apply:** this refines [[lean-experiments-hardware-first]] for live sessions. Still name the likely hardware cause and log it for later (experiments/README.md or an issue), but ship a software mitigation that keeps testing safe. Say explicitly "this is a blocker, stop" only for real safety risks. Related: [[lean-upload-rules]].
