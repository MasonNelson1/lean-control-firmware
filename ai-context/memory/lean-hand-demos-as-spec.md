---
name: lean-hand-demos-as-spec
description: Charles likes showing the wanted chair motion by pushing it by hand in DISARM and having Claude read it from the SD log - offer a demo routine when a feel is hard to describe
metadata:
  node_type: memory
  type: feedback
  originSessionId: 88590af1-15a9-45e5-a13a-2d2f085900a2
  modified: 2026-12-09T04:41:10.314Z
---

Charles, 2026-12-08: his own idea, "we can control it with the hands about what we want from the chair. And we can use that data to kind of get expectations." After the first one he offered more: "we can get hand data from other things that you want to see our intended design ... Just give me the routine that you want us to test."

**Why:** riders describe feel in words ("delayed", "zip back"); a hand-pushed chair in DISARM gives numbers for the motion they want (the SD card logs wheel speeds in every mode), and it showed in ten minutes that three builds had been aimed at the wrong stage.

**How to apply:**
- When feedback is about how a motion should feel, give a short numbered routine: chair in DISARM, rider seated, each move five times with a couple of seconds between, and ask for the time each set started. Then pull the SD card and report hand against chair in one table.
- His caveats, keep them: the rider is not leaning the way he would to drive, so the demo shows the wanted WHEEL MOTION, not the lean; and the chair is heavy to pull, so read the numbers as a floor ("you might want to amplify").
- Simple moves come out clean (straight back-ups, spins on the spot, 180 from a roll). Precise ones did not (quarter turn to a target, defensive slide): redesign those before asking again.
- The 2026-12-08 targets are in `wheelchair-firmware\logs\sd\README-2026-12-08.md` and experiments entry E18.
- My own lesson from that night, not his words: before building a fix, trace one real example stage by stage (lean, command, target, sent, current, wheel) in the SD log. I skipped that and strengthened brakes when the chair was barely being asked to reverse.

Related: [[lean-data-presentation]], [[lean-see-all-data]], [[lean-iterate-fast-by-flash]].
