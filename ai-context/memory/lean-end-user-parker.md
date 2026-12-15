---
name: lean-end-user-parker
description: "The LEAN chair is for Parker, paralyzed from the waist down; control and calibration must work from upper-body lean only"
metadata:
  node_type: memory
  type: project
  originSessionId: aeb9fa31-d8f2-4e83-b6e2-58de0898830f
  modified: 2026-11-22T04:11:10.124Z
---

The end user is Parker, who has lower-limb paralysis (paralyzed from the waist down). He can only shift his center of mass with his upper body; he can't shift his hips or push with his legs (Charles and Mason, 2026-11-21).

**Why:** testers who use their lower body (Caleb does) get results Parker can't reproduce. A design that only works with hip shifts is a failure.
**How to apply:** design calibration and lean detection for upper-body lean only. In test sessions, tell riders to keep their hips passive. Watch for the "hip thrust" artifact: leaning back pivots the torso on the backrest, the hips lift, and load moves onto the front sensor, so backward lean can read as forward (seen with Charles, a larger rider). Related: [[lean-team-expertise]].
