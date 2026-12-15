---
name: lean-one-change-per-test
description: "On chair test nights change one thing per run, and never let riders start before the settings Claude said were live are verified"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 510a7586-e0f9-48b3-9eea-aabfa103f692
  modified: 2026-12-09T04:41:13.519Z
---

Charles, 2026-12-01 (court braking session, E15): "i want to do one thing at a time", said when Claude proposed testing the lurch compensation and the brake-onset change together. He was fine with one flash carrying several features as long as each ships switched off and is turned on in its own run.

Same night Claude changed the motor limit and the regen limit in one step several times, and once let Mason ride four full-speed stops at 3 A regen because a restart had reset it and the raise was refused while the chair was already in LEAN. Charles's reaction: "Breaking felt really bad during that time. Were the VESCs at the proper setting?"

Update, Charles 2026-12-08 (short on time before the project deadline): "if we can change two or three things at a time that would be great but if it would be better to do one at a time that's okay too ... we have to iterate wisely." So several changes per flash are welcome when they act in different moments of riding (for example one on reversing, one at a standstill), each with its own off switch and its own number to watch, and when I say plainly which ones cannot be told apart. Changes aimed at the same manoeuvre still blur each other; say so when bundling them.

**Why:** two changes in one run make the result unreadable, and a silently reset setting wastes court time and the rider's trust.

**How to apply:**
- One variable per set. If a second setting has to move only to keep the first from being masked, say so before the run.
- After any restart or flash, re-check the RAM-only settings (regen limit, compensation) and tell the riders to wait until the read-back is confirmed. Say "not ready yet" explicitly.
- Charles also noted that a setting tuned on one manoeuvre is not proven elsewhere: flag what was not tested. (Claude's interpretation: he wants the untested cases written into the catalogue, not only mentioned in chat.)

Related: [[lean-live-prototyping-speed]], [[lean-upload-rules]], [[lean-experiments-hardware-first]].
