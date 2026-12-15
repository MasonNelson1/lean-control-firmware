# Claude Code sessions

Every Claude Code session run on LEAN from 11/21 to 12/15, exported so that anyone's AI assistant can see how decisions were reached, not just the results. Times are UTC (local time + 7 h), so an evening session shows up under the next day's date.

- **What's in them:** what was typed (Charles, or the brief when one Claude thread delegated to another), Claude's replies, and a one-line note for each tool call. Subagent files (`-agent-`) hold the brief a thread gave a helper agent and the helper's work and report.
- **Left out:** tool output (file dumps, logs), Claude's internal reasoning and system messages.
- **Privacy:** local paths show up as `<repo>`, `<worktree>`, `~`, `<claude-project-dir>` and `<claude-memory-dir>`. People outside the team are `[a contact]` or `[teammate]`; the employer, other projects and email addresses are removed. The team (Charles, Mason, Caleb, Brian, Dan) and the rider Parker are named, as in `AGENTS.md`. The 11/21–11/25 files were scrubbed by hand earlier and also hide the rider's and sponsor's names.
- **Re-export:** `python -X utf8 export_sessions.py <out_dir> --since YYYY-MM-DD` reads the transcripts on Charles's laptop and applies the same scrubbing; the names it hides are in a private list on that laptop, not in the repo. Check the output for new names before committing.

## Where to start

The **bold** rows are the main tuning threads, one per court night. Read those first; most other rows are firmware or tool work they delegated, and their titles say what.

- **11/21–22:** `2026-11-22-main-aeb9fa31.md`, the live meeting, the first court ride and the follow-up. The council threads that day are independent firmware reviews (Opus 5.5 and Fable 5.2) and their fix rounds.
- **12/01–12/02:** `2026-12-02-main-bd780485.md` (reconnect after the move to Windows, sensor rewire check, test plan), then `2026-12-02-main-510a7586.md` (low-speed calibration and braking) and `2026-12-03-main-8dc8fa6e.md` (low-speed tuning with Mason).
- **12/05:** `2026-12-05-main-6d91de45.md`: jitter, braking, the battery protection-board trip and its 3 A fall-back, cold packs, playing with a second rider.
- **12/08:** `2026-12-09-main-88590af1.md`: jitter hunt, a bigger rider and the reach refusals, hand demos, then the plan that spawned options A–E (the 12/09 04:xx rows).
- **12/09:** `2026-12-10-main-9f0b75d0.md`: Mason rides the options, the pivot-lead "knob" builds, the Bluetooth ride log and "all the data" telemetry.
- **12/10:** `2026-12-10-main-abb01f2a.md`: showcase prep and the booth screen.
- **12/15:** `2026-12-15-main-d701ef86.md`: the Parker handoff, a tuning workflow for teammates on Linux with Codex or Claude Code.

**Snapshots and forks:** the 11/25 sessions and the 12/15 sessions were exported while still running. A "side chat" row starts as a copy of the thread it branched from, so skip ahead to where it diverges.

| Started (UTC) | Session | File | Words |
|---|---|---|---|
| 2026-11-22 02:19 | Teensy 4.1 Upload Fails on WSL | [`2026-11-22-main-87bbfde3.md`](2026-11-22-main-87bbfde3.md) | 788 |
| 2026-11-22 02:39 | **Main thread: live meeting 11/21–22, court ride, follow-up** | [`2026-11-22-main-aeb9fa31.md`](2026-11-22-main-aeb9fa31.md) | 62,727 |
| 2026-11-22 03:06 | Council: Fable firmware audit | [`2026-11-22-main-c0a829dd.md`](2026-11-22-main-c0a829dd.md) | 2,429 |
| 2026-11-22 03:06 | Council: Opus firmware audit | [`2026-11-22-main-24d717b9.md`](2026-11-22-main-24d717b9.md) | 3,000 |
| 2026-11-22 03:23 | Fix: disarm button + sensor rail fault | [`2026-11-22-main-3354c004.md`](2026-11-22-main-3354c004.md) | 1,275 |
| 2026-11-22 03:32 | Council loop: firmware to 9/10 | [`2026-11-22-main-00be580f.md`](2026-11-22-main-00be580f.md) | 19,064 |
| 2026-11-22 03:46 | Dashboard: LEAN_RANGES + HEALTH lines | [`2026-11-22-main-b076c39f.md`](2026-11-22-main-b076c39f.md) | 1,919 |
| 2026-11-22 04:05 | Council round 1: firmware review (Opus 5.5) | [`2026-11-22-main-37f42a25.md`](2026-11-22-main-37f42a25.md) | 3,861 |
| 2026-11-22 04:31 | Council round 2: firmware review (Opus 5.5) | [`2026-11-22-main-3836e13d.md`](2026-11-22-main-3836e13d.md) | 2,976 |
| 2026-11-22 04:52 | Council round 3: firmware review (Opus 5.5) | [`2026-11-22-main-df87a0a1.md`](2026-11-22-main-df87a0a1.md) | 3,310 |
| 2026-11-22 05:12 | Council round 4: firmware review (Opus 5.5) | [`2026-11-22-main-f1747f86.md`](2026-11-22-main-f1747f86.md) | 3,387 |
| 2026-11-22 05:28 | Council round 5: firmware review (Opus 5.5) | [`2026-11-22-main-7fa18858.md`](2026-11-22-main-7fa18858.md) | 2,981 |
| 2026-11-22 05:41 | Council one-off: firmware review (Fable 5.2) | [`2026-11-22-main-6abc11d6.md`](2026-11-22-main-6abc11d6.md) | 3,664 |
| 2026-11-22 06:11 | Council round 7: firmware review (Opus 5.5) | [`2026-11-22-main-14648d70.md`](2026-11-22-main-14648d70.md) | 3,019 |
| 2026-11-22 06:35 | Visual explainer: council branch changes | [`2026-11-22-main-21a61847.md`](2026-11-22-main-21a61847.md) | 1,390 |
| 2026-11-22 21:48 | Corner-layout lean math (Opus) | [`2026-11-22-main-6f6bbc5a.md`](2026-11-22-main-6f6bbc5a.md) | 5,311 |
| 2026-11-22 22:06 | Fable review: corner-layout math | [`2026-11-22-main-6ea7d0e9.md`](2026-11-22-main-6ea7d0e9.md) | 2,286 |
| 2026-11-22 23:02 | Log everything + VESC panel | [`2026-11-22-main-67b0e001.md`](2026-11-22-main-67b0e001.md) | 2,678 |
| 2026-11-23 00:15 | Claude-side config CLI | [`2026-11-23-main-5dfba198.md`](2026-11-23-main-5dfba198.md) | 1,468 |
| 2026-11-23 00:16 | Council drive code + corner sensors | [`2026-11-23-main-2f75feb6.md`](2026-11-23-main-2f75feb6.md) | 5,082 |
| 2026-11-23 00:51 | Update reach lifetime tests | [`2026-11-23-main-50921841.md`](2026-11-23-main-50921841.md) | 569 |
| 2026-11-23 00:58 | Fix tests for reverse-flip latch | [`2026-11-23-main-9921236f.md`](2026-11-23-main-9921236f.md) | 721 |
| 2026-11-23 01:05 | Update reverse latch test (shaped speed) | [`2026-11-23-main-de2de856.md`](2026-11-23-main-de2de856.md) | 778 |
| 2026-11-23 04:20 | Wheels-off bench test routine | [`2026-11-23-main-e85d5cf3.md`](2026-11-23-main-e85d5cf3.md) | 2,308 |
| 2026-11-25 20:25 | GitHub Repo Gaps and Transcripts | [`2026-11-25-main-058f908b.md`](2026-11-25-main-058f908b.md) | 1,542 |
| 2026-11-25 20:48 | Live meeting 11/25: braking resistor, battery, regen | [`2026-11-25-main-f14f5543.md`](2026-11-25-main-f14f5543.md) | 4,521 |
| 2026-11-27 22:09 | Windows smoke test after moving off WSL | [`2026-11-27-main-10f541cd.md`](2026-11-27-main-10f541cd.md) | 328 |
| 2026-12-01 03:13 | Final poster: objectives, design and impact sections, checked against the CDR | [`2026-12-01-main-47046da9.md`](2026-12-01-main-47046da9.md) | 9,190 |
| 2026-12-01 07:12 | Subagent: four options for the poster's Impact section | [`2026-12-01-agent-a93b8708.md`](2026-12-01-agent-a93b8708.md) | 693 |
| 2026-12-02 01:22 | **Court night 12/01:** reconnect, sensor rewire check, test plan, flashes | [`2026-12-02-main-bd780485.md`](2026-12-02-main-bd780485.md) | 23,263 |
| 2026-12-02 01:24 | Subagent: docs and tool text for the Windows setup | [`2026-12-02-agent-af1dbce3.md`](2026-12-02-agent-af1dbce3.md) | 1,564 |
| 2026-12-02 01:36 | Subagent: find and file motor and gearbox datasheets | [`2026-12-02-agent-a5ec3980.md`](2026-12-02-agent-a5ec3980.md) | 2,092 |
| 2026-12-02 01:38 | Subagent: regen step feature | [`2026-12-02-agent-a7c172ea.md`](2026-12-02-agent-a7c172ea.md) | 2,748 |
| 2026-12-02 01:44 | Subagent: tests after the seat-sensor corner remap | [`2026-12-02-agent-a7f175d9.md`](2026-12-02-agent-a7f175d9.md) | 1,210 |
| 2026-12-02 01:47 | Subagent: change VESC settings over Bluetooth | [`2026-12-02-agent-ad024d5b.md`](2026-12-02-agent-ad024d5b.md) | 2,776 |
| 2026-12-02 01:47 | Subagent: laptop test-report tools | [`2026-12-02-agent-a03ad1c3.md`](2026-12-02-agent-a03ad1c3.md) | 2,807 |
| 2026-12-02 02:14 | Subagent: brake-guard firmware | [`2026-12-02-agent-a718169f.md`](2026-12-02-agent-a718169f.md) | 2,293 |
| 2026-12-02 02:34 | Subagent: chair_status / chair_watch tools for live sessions | [`2026-12-02-agent-a7cc9f0d.md`](2026-12-02-agent-a7cc9f0d.md) | 2,930 |
| 2026-12-02 02:34 | Subagent: fast native test suite on Windows | [`2026-12-02-agent-a137dd02.md`](2026-12-02-agent-a137dd02.md) | 2,287 |
| 2026-12-02 02:37 | Subagent: finish the button-guard merge | [`2026-12-02-agent-a75c31ad.md`](2026-12-02-agent-a75c31ad.md) | 1,057 |
| 2026-12-02 02:48 | Subagent: fix a regen-trip detector false positive | [`2026-12-02-agent-af0aedce.md`](2026-12-02-agent-af0aedce.md) | 1,099 |
| 2026-12-02 03:08 | Subagent: merge chair-status into dev-setup | [`2026-12-02-agent-a66c5eae.md`](2026-12-02-agent-a66c5eae.md) | 1,847 |
| 2026-12-02 03:13 | Subagent: VESC IMU read + tip-over cut-off (branch `charles/vesc-imu`, not to be flashed) | [`2026-12-02-agent-a4f8f6ec.md`](2026-12-02-agent-a4f8f6ec.md) | 2,860 |
| 2026-12-02 03:41 | Audit of the 12/01 thread's conclusions | [`2026-12-02-main-0a4f1ffc.md`](2026-12-02-main-0a4f1ffc.md) | 3,139 |
| 2026-12-02 04:40 | **Court night 12/01 (late):** low-speed calibration and braking tests | [`2026-12-02-main-510a7586.md`](2026-12-02-main-510a7586.md) | 13,756 |
| 2026-12-02 04:40 | Side chat off the low-speed thread: regen step size, battery limits | [`2026-12-02-main-78c1d20b.md`](2026-12-02-main-78c1d20b.md) | 4,821 |
| 2026-12-02 05:22 | Braking lean compensation firmware | [`2026-12-02-main-60bc194a.md`](2026-12-02-main-60bc194a.md) | 2,444 |
| 2026-12-02 05:36 | Braking turn fade + lateral logging | [`2026-12-02-main-8a3fdc63.md`](2026-12-02-main-8a3fdc63.md) | 2,453 |
| 2026-12-03 01:50 | **Court night 12/02 (Mason):** low-speed tuning | [`2026-12-03-main-8dc8fa6e.md`](2026-12-03-main-8dc8fa6e.md) | 23,417 |
| 2026-12-03 01:57 | Regen 8.5 A default + VESC IMU telemetry | [`2026-12-03-main-919e37a4.md`](2026-12-03-main-919e37a4.md) | 5,583 |
| 2026-12-03 02:12 | Lean compensation only in hard braking | [`2026-12-03-main-44f6f599.md`](2026-12-03-main-44f6f599.md) | 2,792 |
| 2026-12-03 02:24 | LEAN logo on a blue background | [`2026-12-03-main-678c4ce6.md`](2026-12-03-main-678c4ce6.md) | 524 |
| 2026-12-03 02:45 | Stop-band guard holds the wheels too long | [`2026-12-03-main-7d6f1b85.md`](2026-12-03-main-7d6f1b85.md) | 1,053 |
| 2026-12-03 04:24 | Review of the 12/02 low-speed tuning thread | [`2026-12-03-main-897d436a.md`](2026-12-03-main-897d436a.md) | 1,924 |
| 2026-12-03 04:36 | Idea: IMU-guided neural-network tuning | [`2026-12-03-main-3defc835.md`](2026-12-03-main-3defc835.md) | 578 |
| 2026-12-05 17:31 | **Court day 12/05:** jitter, braking, battery-trip fall-back, cold-pack question, play with a second rider | [`2026-12-05-main-6d91de45.md`](2026-12-05-main-6d91de45.md) | 49,925 |
| 2026-12-05 17:31 | Side chat off 12/05: battery use and run time (repeats the 12/05 thread up to the fork) | [`2026-12-05-main-ef6edd94.md`](2026-12-05-main-ef6edd94.md) | 34,446 |
| 2026-12-05 17:38 | HTML report: branch changes and the control algorithm | [`2026-12-05-main-eb560c6c.md`](2026-12-05-main-eb560c6c.md) | 648 |
| 2026-12-05 19:08 | VESC gyro + wheel-slip telemetry (log only) | [`2026-12-05-main-5910c77b.md`](2026-12-05-main-5910c77b.md) | 2,142 |
| 2026-12-05 19:50 | HTML explainer: how lean compensation works | [`2026-12-05-main-4726c8fb.md`](2026-12-05-main-4726c8fb.md) | 310 |
| 2026-12-06 03:40 | On-chair SD card logging | [`2026-12-06-main-f248c6c6.md`](2026-12-06-main-f248c6c6.md) | 1,923 |
| 2026-12-07 16:38 | Write CONTROL-SYSTEM.md (the whole control system) | [`2026-12-07-main-8465c3a6.md`](2026-12-07-main-8465c3a6.md) | 1,354 |
| 2026-12-07 16:38 | Subagent: control-system reference, part 1 | [`2026-12-07-agent-a06054fd.md`](2026-12-07-agent-a06054fd.md) | 1,263 |
| 2026-12-07 16:38 | Subagent: control-system reference, part 2 | [`2026-12-07-agent-ae2a6d69.md`](2026-12-07-agent-ae2a6d69.md) | 1,280 |
| 2026-12-07 16:38 | Subagent: control-system reference, part 3 | [`2026-12-07-agent-a75694fa.md`](2026-12-07-agent-a75694fa.md) | 1,103 |
| 2026-12-09 01:00 | **Court night 12/08:** jitter, a bigger rider (Brian), reach refusals, hand demos, options A–D planned | [`2026-12-09-main-88590af1.md`](2026-12-09-main-88590af1.md) | 46,243 |
| 2026-12-09 01:07 | Regen baseline 8.5 → 7.5 A per side | [`2026-12-09-main-6070c27d.md`](2026-12-09-main-6070c27d.md) | 1,917 |
| 2026-12-09 01:07 | Port the SD ride logger onto main | [`2026-12-09-main-d46be981.md`](2026-12-09-main-d46be981.md) | 2,336 |
| 2026-12-09 02:22 | Guided rider tuning routine (dashboard) | [`2026-12-09-main-c04ecedc.md`](2026-12-09-main-c04ecedc.md) | 3,210 |
| 2026-12-09 02:22 | Study: automatic lean-compensation fit per rider | [`2026-12-09-main-42e4fade.md`](2026-12-09-main-42e4fade.md) | 2,802 |
| 2026-12-09 02:26 | SD log: always saving, rolling | [`2026-12-09-main-88651d33.md`](2026-12-09-main-88651d33.md) | 2,737 |
| 2026-12-09 03:36 | Find the jitter in Mason's game | [`2026-12-09-main-31198e3a.md`](2026-12-09-main-31198e3a.md) | 3,086 |
| 2026-12-09 04:18 | Replay Mason's leans through candidate settings | [`2026-12-09-main-d93422e8.md`](2026-12-09-main-d93422e8.md) | 2,362 |
| 2026-12-09 04:33 | Left drivetrain: when the idler pulley failed | [`2026-12-09-main-dfaecc28.md`](2026-12-09-main-dfaecc28.md) | 3,048 |
| 2026-12-09 04:34 | Chair twin: a simulator fitted to the 12/08 logs | [`2026-12-09-main-9b2154b0.md`](2026-12-09-main-9b2154b0.md) | 3,907 |
| 2026-12-09 04:34 | Option A: latency budget and best settings | [`2026-12-09-main-a68dc41e.md`](2026-12-09-main-a68dc41e.md) | 3,595 |
| 2026-12-09 04:34 | Option B: torque control through zero | [`2026-12-09-main-c9d5a8d6.md`](2026-12-09-main-c9d5a8d6.md) | 3,602 |
| 2026-12-09 04:35 | Option C: yaw-rate pivots that follow the hand profiles | [`2026-12-09-main-9247796f.md`](2026-12-09-main-9247796f.md) | 3,216 |
| 2026-12-09 04:35 | Option D: reading intent from the seat | [`2026-12-09-main-435f1954.md`](2026-12-09-main-435f1954.md) | 3,708 |
| 2026-12-09 04:36 | Write up the 12/05 and 12/08 sessions (E17, E18) | [`2026-12-09-main-57b16511.md`](2026-12-09-main-57b16511.md) | 2,297 |
| 2026-12-09 04:36 | Fork: evidence digest for E17 (12/05) | [`2026-12-09-agent-ab896d16.md`](2026-12-09-agent-ab896d16.md) | 2,918 |
| 2026-12-09 06:21 | One branch holding options A–D behind switches | [`2026-12-09-main-52aa3428.md`](2026-12-09-main-52aa3428.md) | 2,960 |
| 2026-12-09 21:04 | Option E: Caleb's auto-tune idea | [`2026-12-09-main-b054215c.md`](2026-12-09-main-b054215c.md) | 2,770 |
| 2026-12-09 21:17 | Subagent: Option E firmware half | [`2026-12-09-agent-a4e6aea1.md`](2026-12-09-agent-a4e6aea1.md) | 2,323 |
| 2026-12-09 21:18 | Subagent: Option E Pit Wall panel | [`2026-12-09-agent-a2920db8.md`](2026-12-09-agent-a2920db8.md) | 4,001 |
| 2026-12-10 00:44 | **Court night 12/09 (Mason):** options on the chair, knob builds, Bluetooth ride log | [`2026-12-10-main-9f0b75d0.md`](2026-12-10-main-9f0b75d0.md) | 17,813 |
| 2026-12-10 01:31 | Subagent: why build D+C was uncontrollable | [`2026-12-10-agent-a78f35d8.md`](2026-12-10-agent-a78f35d8.md) | 843 |
| 2026-12-10 01:44 | Subagent: pivot lead-limit build | [`2026-12-10-agent-a1b95afd.md`](2026-12-10-agent-a1b95afd.md) | 1,427 |
| 2026-12-10 01:44 | Subagent: live read-only analysis (build e4ece866) | [`2026-12-10-agent-a4722e6b.md`](2026-12-10-agent-a4722e6b.md) | 1,080 |
| 2026-12-10 01:48 | Subagent: Bluetooth-only ride log | [`2026-12-10-agent-aa6ae2a0.md`](2026-12-10-agent-aa6ae2a0.md) | 2,696 |
| 2026-12-10 01:59 | Subagent: 180s from standstill overshoot (build 9a3976a1) | [`2026-12-10-agent-ac45dab5.md`](2026-12-10-agent-ac45dab5.md) | 950 |
| 2026-12-10 02:02 | Subagent: live build fix (knob-lead20) | [`2026-12-10-agent-a41a06e9.md`](2026-12-10-agent-a41a06e9.md) | 1,017 |
| 2026-12-10 02:17 | Subagent: live build fix (build 7ce9b83d) | [`2026-12-10-agent-a3a0001a.md`](2026-12-10-agent-a3a0001a.md) | 867 |
| 2026-12-10 02:49 | Subagent: Bluetooth ride-log fix | [`2026-12-10-agent-acfdf0ea.md`](2026-12-10-agent-acfdf0ea.md) | 1,310 |
| 2026-12-10 02:51 | Subagent: "all the data" telemetry | [`2026-12-10-agent-a8a84852.md`](2026-12-10-agent-a8a84852.md) | 1,959 |
| 2026-12-10 03:17 | Is the chair ready for a second rider? | [`2026-12-10-main-27040ea6.md`](2026-12-10-main-27040ea6.md) | 944 |
| 2026-12-10 21:13 | **Showcase 12/10:** demo prep and the booth screen | [`2026-12-10-main-abb01f2a.md`](2026-12-10-main-abb01f2a.md) | 13,050 |
| 2026-12-10 21:38 | Build the LEAN booth screen | [`2026-12-10-main-e3ae8e54.md`](2026-12-10-main-e3ae8e54.md) | 2,757 |
| 2026-12-10 21:55 | Could the chair pair with a remote over Bluetooth? | [`2026-12-10-main-b45bad67.md`](2026-12-10-main-b45bad67.md) | 691 |
| 2026-12-11 02:05 | Lines of code count | [`2026-12-11-main-b66670dd.md`](2026-12-11-main-b66670dd.md) | 517 |
| 2026-12-11 17:05 | Open the booth video page | [`2026-12-11-main-b7e3488c.md`](2026-12-11-main-b7e3488c.md) | 129 |
| 2026-12-11 22:51 | Push everything to GitHub (main becomes the chair branch) | [`2026-12-11-main-00e642bc.md`](2026-12-11-main-00e642bc.md) | 1,515 |
| 2026-12-12 17:32 | Orientation website view; miles and hours ridden; LOC; porting to Rust? | [`2026-12-12-main-21b3348d.md`](2026-12-12-main-21b3348d.md) | 1,487 |
| 2026-12-12 22:31 | Acceleration test over Bluetooth | [`2026-12-12-main-1c2cd6ae.md`](2026-12-12-main-1c2cd6ae.md) | 1,822 |
| 2026-12-15 19:32 | **Parker handoff 12/15:** portable tuning workflow for Linux + Codex | [`2026-12-15-main-d701ef86.md`](2026-12-15-main-d701ef86.md) | 5,689 |
| 2026-12-15 19:39 | Regen 7.5 A from power-on | [`2026-12-15-main-556c5ad7.md`](2026-12-15-main-556c5ad7.md) | 1,670 |
| 2026-12-15 19:39 | Linux handoff tooling (setup, doctor, pairing) | [`2026-12-15-main-c1f784a2.md`](2026-12-15-main-c1f784a2.md) | 2,202 |
| 2026-12-15 22:52 | Export these sessions to the repo (snapshot) | [`2026-12-15-main-16593c99.md`](2026-12-15-main-16593c99.md) | 714 |
