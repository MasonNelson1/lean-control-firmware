---
name: lean-windows-setup
description: "LEAN moved from WSL to native Windows on 2026-11-27; how building, flashing, the tap and tests work now"
metadata:
  node_type: memory
  type: project
  originSessionId: 88590af1-15a9-45e5-a13a-2d2f085900a2
  modified: 2026-12-09T04:41:59.135Z
---

On 2026-11-27 LEAN moved from WSL (`~/LEAN`, now deleted) to a native Windows clone at `C:\Users\CharlesFriley\Projects\LEAN-Codebase`. It was cloned with `core.autocrlf=false` because the repo has no `.gitattributes`.

- **PlatformIO:** 6.2.0 installed with `uv tool install platformio==6.2.0` (`pio` is in `~\.local\bin`). Teensy platform pinned globally to `teensy@6.0.0`. The ESP32 toolchain was skipped on purpose to save about 4 GB on C:, and PlatformIO downloads it if `controller-firmware` is ever built.
- **Upload:** `pio run -t upload` works natively; `wsl_upload.py` does nothing on Windows. The plug watcher is the untracked `wheelchair-firmware\tools\upload_on_plug.ps1`. Run it with `powershell -ExecutionPolicy Bypass -File tools\upload_on_plug.ps1 [-Watch]`. The old `.sh` version is WSL-only.
- **Tap:** `python -X utf8 tools\chair_tap.py` (2026-12-01: Windows only had the HC-06's BLE pairing, so no COM port; the tap now falls back to a direct RFCOMM socket to the MAC, or force it with `--bt`). Start it detached (`... &` from Bash) so it outlives the tool call. The fleet rule is that Windows Python is cp1252 by default, and an encoding error crashed the tap on 2026-11-22.
- **Hex differs from WSL:** a Windows build is not byte-identical to a WSL build of the same commit. The only difference is two newlib assert path strings inside the prebuilt Windows toolchain. Without the proposed `build_stamp.py` fix, the Windows `BUILD_STAMP` also differs, because the hash uses backslash paths. That is harmless, since the stamp stays consistent between Windows builds.
- **Native g++ tests** still run in WSL against the Windows clone: `wsl -e bash -c 'source ~/.nvm/nvm.sh && cd /mnt/c/Users/CharlesFriley/Projects/LEAN-Codebase/wheelchair-firmware && ./run-tests.sh'`. Charles decided this on 2026-11-27, and Windows has no g++. Without the nvm source the viewer tests fail (no node); a full run over /mnt/c takes several minutes.
- **Committed 2026-12-01** (Charles said to make the project work fully on Windows): the setup patch is `75ccf57` on charles/dev-setup (`.gitattributes`, pins, `build_stamp` `/` fix, `.ps1`, export script). The build stamp is now OS-independent: `0x9ac7678e` = the 11/25 brake-guard source.

**Why:** C: is tight, and flashing over USB works better from native Windows.

**How to apply:** use Windows paths and tools for this project. Don't suggest WSL for anything except the native tests. Related: [[lean-github-account]], [[lean-upload-rules]].

- 2026-12-08: the native tests no longer need WSL. `python -X utf8 tools/run_tests.py [native|tools|viewer]` builds them with zig on Windows (about 15 s cached); `pio run` builds the firmware. The Flash button and its log are described in [[lean-iterate-fast-by-flash]].
