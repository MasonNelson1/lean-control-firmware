---
name: lean-showcase-booth
description: "Public booth screen built 2026-12-10 for the showcase: Pit Wall /booth page, launch command, where the reel and media live"
metadata:
  node_type: memory
  type: project
  originSessionId: abb01f2a-cb57-48e2-bcf8-bf8a529426c3
  modified: 2026-12-10T23:16:45.908Z
---

Built 2026-12-10 for the public showcase. Visitors ride at speed 1-2 in a 15x15 ft area; the chair is power-cycled constantly, and the laptop's Bluetooth goes off for controller demos.

- **Page:** `pitwall.py up --booth` serves http://127.0.0.1:7788/booth. `--no-pull` turns off the auto BT ride pull on LEAN->DISARM; that pull had never completed on the chair, so `--no-pull` was the recommended setting. Run `pitwall.py down` first if a plain Pit Wall is up. Code is untracked in the main checkout: `tools/pitwall/page/booth.*`, `booth_extract.py`.
- **Layout (Charles, later 12/10):** the reel ALWAYS plays on the left. The right panel shows live chair data (red pulsing "LIVE" dot) whenever the chair is sending, in any mode, and the labelled recorded ride when it isn't. No full-screen takeovers, because people ride nonstop while others watch the screen. The old full-screen live and recap layers are still in the code but unused.
- **Middle-click stop:** firmware `f0f38cf7` (on main since 2026-12-11, commit 0687d89) takes 0x0E 'STOP' as an automatic disarm with the safety brake. Pit Wall's `/api/stop` sends it through the tap bridge. Red edge = delivered; amber = chair not linked. Verified on the chair 15:43: DISARM about 40 ms after the packet.
- **Middle-click from anywhere:** `tools/pitwall/stop_hotkey.py` (pythonw, low-level mouse hook, one copy only) posts `/api/stop` for any middle-click on the laptop. One high beep = delivered; two low beeps = not delivered. `booth_browser.ps1` starts it. Start it with the real `sys.executable` pythonw: WMI cannot start the WindowsApps `python` alias. The server ignores a second stop within 0.8 s, because the page and the hook both see a click on the booth window.
- **Reel:** the rotations have no title card. Each ends on `endcard.png` (real logo, rendered from `endcard.html` by headless Brave). The how-it-works card shows after every rotation, for 9 s.
- **Seeing the screen:** the booth runs in a dedicated Brave (`tools/pitwall/booth_browser.ps1`, CDP port 9334). `node tools/pitwall/booth_shot.cjs [--reload]` screenshots it. Check screenshots: T3 preview text alone missed a fully blank page once.
- **Media:** the team OneDrive `LEAN\Media\` folder holds `build\`, `chair-in-use\` and `showcase-reel\` (three ~1 min rotation files, the full reel, and the scripts `make_reel.py`/`make_rotations.py`). Copies of the rotations are in `tools/pitwall/booth-media/`. No audio, by Charles's choice. The game clips arrive already trimmed by the team; only the build footage gets cut.
- ffmpeg was installed with winget 2026-12-10.

Related: [[lean-pitwall]], [[lean-start-here-after-2026-12-08]].
