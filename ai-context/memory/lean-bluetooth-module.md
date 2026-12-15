---
name: lean-bluetooth-module
description: "Chair Bluetooth module \"LEANReciever\" — PIN 8976, MAC 98:DA:60:0A:41:3C, shows twice in Windows (classic + BLE)"
metadata:
  node_type: memory
  type: reference
  originSessionId: aeb9fa31-d8f2-4e83-b6e2-58de0898830f
  modified: 2026-11-22T03:17:08.666Z
---

The chair's Bluetooth module on Teensy Serial1 appears in Windows as **"LEANReciever"** (that's how it's spelled). **PIN 8976** (Charles said explicitly on 2026-11-21 that it isn't sensitive and should be remembered). MAC 98:DA:60:0A:41:3C.

It shows up as TWO entries in Windows "Add device". The BLE entry (pairs as `BTHLE\DEV_98DA600A413C`) gets no COM port and is useless for the serial tap. Pair the classic entry instead: it asks for the PIN and creates a "Standard Serial over Bluetooth link (COMx)" port. Windows showing "connected", then "not connected", is normal for classic serial: the link holds only while a program has the COM port open. The module LED blinks while searching and stays solid when connected. It doesn't work with Macs.

Tap script: `wheelchair-firmware/tools/chair_tap.py` (Windows python.exe). Teensy USB = COM3 (VID 16C0 PID 0483). Related: [[lean-team-expertise]].
