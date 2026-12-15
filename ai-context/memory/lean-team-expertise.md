---
name: lean-team-expertise
description: "The LEAN team already knows the chair's electrical basics; don't explain or quiz them on fundamentals"
metadata:
  node_type: memory
  type: feedback
  originSessionId: aeb9fa31-d8f2-4e83-b6e2-58de0898830f
  modified: 2026-11-22T03:12:07.476Z
---

The LEAN team (Charles, Mason, Caleb) has done a lot of hardware work already. Don't raise basic electrical warnings as open questions (e.g. USB back-feed from VESC 5 V: they always switch the chair off before programming). Charles, 2026-11-21: "please don't say anything that insults our intelligence."

**Why:** basic warnings waste meeting time and come across as condescending.
**How to apply:** ask only about facts you can't find out yourself (which port, a PIN, a preference). Assume USB is used only with the chair powered off, so live telemetry comes over Bluetooth (HC-06, shows up as "LEAN Receiver"). Related: [[lean-hardcoded-numbers-deliberate]].
