---
name: lean-live-prototyping-speed
description: "During live chair testing, answer first and fast; push long work (tests, merges, analysis) to subagents so the main thread stays responsive"
metadata:
  node_type: memory
  type: feedback
  originSessionId: aeb9fa31-d8f2-4e83-b6e2-58de0898830f
  modified: 2026-11-23T00:34:59.900Z
---

When Charles and Mason are testing the chair live (court, bench), reply immediately with the short answer (e.g. "yes, it uploaded"), then do longer work. Hand multi-step jobs (test suites, refactors, merges, deep analysis) to subagents instead of doing them inline in the main thread.

**Why:** 2026-11-22 at the court Charles waited minutes while I fixed and tested things inline: "I'm trying to rapidly prototype here... have a sub-agent do it so you're not locked up so I can talk to you."

**How to apply:** first message = the answer/status; keep inline tool work to quick checks; delegate anything over a few minutes. Related: [[lean-upload-rules]], [[lean-high-trust-agents]].
