---
name: lean-no-safety-shutoffs-yet
description: "LEAN chair: new safety checks only read and log (would-disarm), never shut the chair off, until they show zero false positives; tell Charles about every would-disarm"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 8dc8fa6e-dcab-4bf9-9e15-ba2d3296d278
  modified: 2026-12-03T02:11:55.529Z
---

Charles, 2026-12-02 (low-speed tuning session, about the VESC IMU work): "right now we want the chair to only READ data and never do a safety shutoff since we have been getting false shutoffs. if the chair flags a moment where it would have shut itself off you need to tell me so we can figure out why and get no false positives. we will bring the safety stuff in when we can show that we get no false positives."

**Why:** false shutoffs (rail, cop-jump, seat-empty) interrupted testing on 2026-12-01; the team rides seatbelted with an e-stop in hand.

**How to apply:**
- Any new detector (IMU flip/tilt, sensor faults, anything else) ships log-only: `DBG EVT <ms> would-disarm why=<reason> ...`, with the motor cut off or compiled out. Put this in every subagent brief for chair firmware.
- The existing branch `charles/vesc-imu` (68893cf, "Flip stop") cuts the motors on a tip-over; it must not be merged or flashed as is.
- Every `would-disarm` in the live log gets reported to Charles with the reason and the data around it. This is an exception to [[quiet-on-monitor-events]].
- Turning a shutoff back on is Charles's call, after data shows no false positives. (Claude's interpretation: that needs a stated amount of riding with zero would-disarm lines, not a guess.)

Related: [[lean-experiments-hardware-first]], [[lean-upload-rules]].
