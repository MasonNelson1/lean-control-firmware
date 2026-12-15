---
name: lean-hardcoded-numbers-deliberate
description: "Odd-looking tuned constants in the LEAN firmware are deliberate; explain them in code comments, never in CLAUDE.md"
metadata:
  node_type: memory
  type: feedback
  originSessionId: aeb9fa31-d8f2-4e83-b6e2-58de0898830f
  modified: 2026-11-22T03:05:16.113Z
---

Odd-looking hard-coded numbers in the wheelchair firmware (e.g. the -0.3 reverse-turn threshold in LeanDriveMode.cpp, VESC IDs left=2 / right=26) were set on the real chair, after earlier AI models kept "fixing" them. Don't change them unless asked. When someone explains one, write the reason as a code comment next to it, not in CLAUDE.md (Charles, 2026-11-21).

**Why:** CLAUDE.md drifted badly out of date. Comments stay next to the value they explain.
**How to apply:** flag a suspicious constant in a review, but don't edit it. Related: [[commit-freely-dev-setup]].
