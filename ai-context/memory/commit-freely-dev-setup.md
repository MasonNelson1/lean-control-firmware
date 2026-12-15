---
name: commit-freely-dev-setup
description: "Commit and push to LEAN main freely, without asking (Charles, 2026-12-15)"
metadata:
  node_type: memory
  type: feedback
  originSessionId: d701ef86-9c5a-43c1-9cbd-967971080c2a
  modified: 2026-12-15T19:47:00.812Z
---

Commit to `main` and push it to origin whenever it makes sense, without asking. Charles, 2026-12-15: "you can push to main. Don't know why the heck you're asking me that." He also had every ask-before-commit/push rule removed from the repo docs (AGENTS.md, building-with-charles.md, WHERE-WE-ARE.md).

**Why:** asking slowed him down; main is the one working branch ([[lean-main-is-the-chair-branch]]). Before 2026-12-15 this only covered the old `charles/dev-setup` branch.

**How to apply:** commit and push your own work on main straight away. Stage only your own files and leave other people's uncommitted work alone. Flashing behaviour changes still follows [[lean-upload-rules]]; that's a separate rule.
