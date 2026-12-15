---
name: quiet-on-monitor-events
description: "During chair sessions wake only when the chair connects over Bluetooth or the Teensy is plugged in; never reply to other watcher events, Charles prompts when he wants something"
metadata:
  node_type: memory
  type: feedback
  originSessionId: bd780485-9401-4ce1-88d8-c5c7f12b3f58
  modified: 2026-12-03T03:08:16.746Z
---

Charles (2026-12-01): don't auto-respond to monitor events ("watching…", "released", each single press). It clutters the thread.

Charles (2026-12-02, stricter, after Claude replied to mode changes, glitch summaries and link drops all evening): "you should not be checking in every time something on the chair happens, only if i connect over bluetooth or plug into the teensy should you wake up, i will prompt you when I want you".

**Why:** during live chair tests the thread is the team's working surface, and one-line acks bury the results that matter.

**How to apply:**
- Arm the chair watcher filtered to connection events only (link up / chair booted, Teensy on USB). Do not arm an unfiltered `chair_watch.py` Monitor.
- Mode changes, glitch summaries, stalls, link drops: no reply and no wake-up. Read them from `chair_status.py` when Charles prompts.
- `would-disarm` lines and faults: check for them at every prompt and report them then (see [[lean-no-safety-shutoffs-yet]]). Claude's interpretation: a real VESC fault or regen trip mid-ride is still worth one line, since it changes what the riders should do.
- When Charles says "we are disarmed", that is the prompt: analysis and changes then.

Related: [[lean-live-prototyping-speed]].
