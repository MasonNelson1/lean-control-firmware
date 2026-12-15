---
name: lean-upload-rules
description: When Claude may upload firmware to the LEAN chair without asking vs must flag first
metadata:
  type: feedback
---

Charles, 2026-11-21: uploads that only change what Claude can SEE (telemetry/debug output) are always fine, so just do them. Anything that changes how the chair actively behaves (control, modes, faults, tuning) must be flagged to him first. This refines "Ask before uploading code that commands a motor" in CLAUDE.md.

**How to apply:** before an upload, list exactly which behaviour changes are in the build. If any exist, flag them and wait. Upload over USB only with the chair powered off (e-stopped); the team always powers off first. Related: [[lean-team-expertise]], [[lean-high-trust-agents]].
