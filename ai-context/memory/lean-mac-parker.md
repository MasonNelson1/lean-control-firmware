# Mason's Mac, 2026-12-15

December 16 update. Replacement 4.1 verified 3767aec0. Native IOBluetooth RFCOMM channel 1 worked via /tmp/lean-small, /tmp/lean-pty and chair_tap.py. Use one tap. Profile writes verified byte for byte with 8-byte Bluetooth chunks. No Parker calibration yet.
Run from wheelchair-firmware with .venv/bin/python. Use tools/run_tests.py on Mac
for Clang, exact float regression checks and viewer dependencies. Historical replay
of the three known December 8 stamps requires git commit 31ca12c in local history.

For the agent at the chair

1. Check for an existing tap or mac_capture process. Only one receiver client and
   one writer to logs/live/current.csv. Pair LEANReciever in macOS Bluetooth if needed.
2. For guided tuning use LEAN Session.command (tools/mac_capture.py). In Chrome
   choose Connect receiver and select LEANReciever. It records current.csv and
   timestamped CSV and JSONL. No 8766 bridge. Inspect fresh data directly.
   Match rider and active slot before tuning. Verify every write.
3. If Chrome fails, close the tab and stop the server. Try .venv/bin/python
   tools/doctor.py --bt then .venv/bin/python tools/chair_tap.py for telemetry.
4. Check stamp against src/build_stamp.h and follow AGENTS.md before any ride or flash.
   Chrome remains unverified on the chair.

December 10 clue for the first check with Parker

See notes/claude-sessions/2026-12-10-main-abb01f2a.md lines 894–923. The session
reports six neutral calibration refusals with front-right R raw 380–381 (empty
400, cutoff <382) at 17:59–18:01. Rider unconfirmed. The chat called Parker
the latest rider, but Mason clarified that many people rode that day, including
him several times. No independent rider tag was shown for these events.
Treat this as a possible failure mode only, never as Parker's baseline or a
diagnosis. Label fresh captures by rider and time, including empty seat.
Mason reports similar body weights and that he drove right
afterward without changes. Do not infer body weight from the counts. Check plate
contact, preload, wiring and four raw readings empty and seated before tuning.
Confirmed mapping 1 Parker, 2 empty, 3 Caleb, 4 Mason. Check DBG IO act before calibration. Reach persists per
profile, loadTuning restores shared settings. Do not assume a knob turn succeeded.

Use LEAN Practice.html offline with no Bluetooth. Rebuild it after dashboard
changes with .venv/bin/python tools/build_practice.py and run node tools/tests/practice.test.cjs.
The live Seat check collects 3 seconds in DISARM for each operator-labeled pose.
Settle first. Capture Parker at rest on the same profile and build as the leans.
The comparison uses medians of absolute DBG COP coordinates relative to Parker's
resting sample. It does not set calibration, establish a safe reach, or diagnose
a bad sensor. Use Download seat report for a CSV. DEMO reports are synthetic.

Ride review and restore (offline simulation only)

Keep current reaches snapshots the four active rider reach values for this tab and build.
Review restore stages one changed direction at a time through the normal confirmed
write and read-back path. Values are recorded in the text report. Shared tuning
and calibration are outside the checkpoint. Use the same rider, maneuver, build,
profile and speed dial with fresh DBG SET and BATT when comparing scores.
The launch and stop timings use telemetry thresholds, not a diagnosis. Rider
feedback buttons only annotate the attempt. The live launcher writes a text
report beside the CSV and JSONL. Practice reports are synthetic.
