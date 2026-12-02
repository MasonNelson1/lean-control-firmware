# Drive motor and gearbox datasheets

Each wheel is driven by a Nanotec DB87 brushless motor, then a Nanotec GPLE60-1S-8-F87 planetary gearbox (8:1), then a 44T/80T belt. Overall ratio: 8 × 80/44 = **14.545:1**.

Short version:

- **Motor = DB87M01-S, electrically.** The label code `DB87-K3V53193` isn't in any public Nanotec document. The VESC's measured resistance and inductance match the DB87M01-S to within 3 %, and match neither the S nor the L length.
- **8 poles = 4 pole pairs.** The firmware (`VESC_ERPM_PER_WHEEL_RPM = 14.5454 × 4`) and `story.js` are right. The VESC's own `si_motor_poles = 4` is wrong and should be 8.
- **The gearbox is not rated 60 N·m.** It's 18 N·m rated and 29 N·m max at the gearbox output shaft, which is 32.7 and 52.7 N·m at the wheel. In VESC amps that's about 21 A rated and **34 A max**. Neugart's catalogue adds an 80 N·m emergency-stop torque, allowed 1000 times.
- **No temperature sensor in the motor.** The motor has 8 wires: 3 phases plus 5 Hall wires.

## Files

| File | What it is | Source |
|---|---|---|
| `nanotec-DB87M01-S-datasheet.pdf` | Datasheet (drawing + specs) for the DB87 variant that matches our motor. 1 page, Rev 08. | https://www.nanotec.com/fileadmin/files/Datenblaetter/BLDC/DB87/DB87M01-S.pdf (product page: https://www.nanotec.com/us/en/products/650-db87m01-s) |
| `nanotec-DB87S01-S-datasheet.pdf` | Short DB87, kept to show it doesn't match | https://www.nanotec.com/fileadmin/files/Datenblaetter/BLDC/DB87/DB87S01-S.pdf |
| `nanotec-DB87L01-S-datasheet.pdf` | Long DB87, kept to show it doesn't match | https://www.nanotec.com/fileadmin/files/Datenblaetter/BLDC/DB87/DB87L01-S.pdf |
| `nanotec-GPLE60-product-overview.pdf` | Nanotec GPLE60 catalogue spread (catalogue pp. 248–249, one PDF page). The only Nanotec document with the 1S-8 numbers. | https://www.nanotec.com/fileadmin/files/Baureihenuebersichten/Getriebe/Product_Overview_GPLE60.pdf (product page: https://www.nanotec.com/us/en/products/873-gple60-1s-8-f87) |
| `nanotec-GPLE-mounting-instructions.pdf` | Motor-to-gearbox mounting steps. GPLE60 clamping ring: 4.5 N·m. | https://www.nanotec.com/fileadmin/files/Datenblaetter/Getriebe/Planetengetriebe_GPLE22/Anbauanleitung_GPLE.pdf |
| `neugart-PLE-catalog-2021-EN.pdf` | Neugart PLE catalogue chapter, 2021 edition. Its PLE060 numbers match Nanotec's GPLE60 table exactly. Source for emergency-stop torque. | https://www.neugart.com/fileadmin/user_upload/Downloads/Catalog_Chapters/Neugart_PLE_EN.pdf |
| `neugart-PLE-catalog-2026-05-EN.pdf` | Current Neugart PLE catalogue chapter (05/2026). Uses new torque names (T2Z/T2max/T2D). | https://cdn.neugart.com/fileadmin/user_upload/Downloads/Catalog_Chapters/05_2026/PLE/PLE_2026_05_EN.pdf |
| `labels/motor-label.jpg` | Motor label: `DB87-K3V53193`, S/N FA7166651, 37/26-0001 | photo |
| `labels/gearbox-label-1.jpg` | Gearbox label: GPLE60-1S-8-F87, Art-No. 100254687, S/N MFXWCEBJCWQ / B969683, 01/2026, Made in Germany | photo |
| `labels/gearbox-label-2.jpg` | Same label, another angle | photo |

Why Neugart: the GPLE60 appears to be a rebadged Neugart PLE60. Nanotec's GPLE60 rated and max torques for every ratio (3, 4, 5, 8, 10, 2-stage…) are identical to the Neugart PLE060 T2N/T2max rows in the 2021 catalogue, and the gearbox says "Made in Germany". That's an inference, not something Nanotec states. Nanotec publishes no emergency-stop torque, so that one number comes from Neugart.

Also cited but not filed: Nanotec CSL3 Technical Manual V1.1.0, p. 17, https://www.nanotec.com/fileadmin/files/Handbuecher/Motorsteuerungen/CSL3/CSL3_Technical-Manual_V1.1.0.pdf. It covers how Nanotec reads its own current ratings; see the motor notes.

## Which DB87 is it?

`K3V5` (or `K3V53193`) appears in no Nanotec datasheet, catalogue or product page. It is probably an internal or configured-article code. Only Nanotec can decode it; send them the serial FA7166651. Until then, **DB87M01-S is the closest catalogue variant, and the evidence is strong:**

| | VESC measured (L / R motor) | DB87S01-S | **DB87M01-S** | DB87L01-S |
|---|---|---|---|---|
| Phase resistance (= line-to-line ÷ 2) | 0.0749 / 0.0770 Ω | 0.17 Ω | **0.075 Ω** | 0.049 Ω |
| Phase inductance (= line-to-line ÷ 2) | 0.240 / 0.239 mH | 0.535 mH | **0.235 mH** | 0.15 mH |
| Body length, flange to rear (no shafts) | (measure it) | 86 mm | **112 mm** | 139 mm |

The CDR's Table 8 (440 W, 10.77 A, 1.4 N·m, 3500 rpm) is also the DB87M01-S row. A tape measure on the motor body (112 ± 1 mm) would settle it.

## Motor key numbers (DB87M01-S)

All from `nanotec-DB87M01-S-datasheet.pdf`, page 1, unless noted.

| Quantity | Value | Source / note |
|---|---|---|
| Rated voltage | 48 V DC | p. 1 |
| Rated / no-load speed | 3000 / 3500 rpm (±10 %) | p. 1 |
| Rated power | 440 W | p. 1 |
| Rated current | 10.77 A | p. 1. **The sheet doesn't say RMS or peak.** See notes. |
| Peak current | 32.31 A (exactly 3 × rated) | p. 1 |
| How long peak is allowed | **Not published.** | Not on the datasheet or the product page. Nanotec's controller manual only suggests 100 ms as a *starting* I²t setting for its own drives (CSL3 manual p. 17). That's not a motor rating. |
| Rated / peak torque | 1.4 / 4.2 N·m | p. 1 |
| Torque constant | 0.13 N·m/A | p. 1 (product page says 13 Ncm/A). No tolerance given. |
| Back-EMF constant | **Not published.** | Derived from the VESC flux: 12.9 V/krpm line-to-line peak (9.1 V/krpm line-to-line RMS) |
| Resistance, line to line | 0.15 Ω ±15 % | p. 1 (product page says 0.16) |
| Inductance, line to line (1 kHz) | 0.47 mH ±20 % | p. 1 (product page says 0.48) |
| Poles | **8 → 4 pole pairs** | p. 1 "No. of Poles 8"; Hall "24 Impl. per Rev." = 6 states × 4 pole pairs |
| Rotor inertia | 160 × 10⁻⁶ kg·m² (1600 g·cm²) | p. 1 |
| Thermal time constant | **Not published.** | Not on the datasheet or the product page |
| Max winding temperature | Insulation class B (130 °C); max temperature rise 80 K (standstill, 2 phases energised); ambient −10 to 50 °C | p. 1. 50 °C + 80 K = 130 °C, the class B limit. |
| Temperature sensor | **None.** | p. 1 wiring diagram lists 8 leads: 3 phases + 5 Hall. No NTC/PTC/KTY. |
| Phase leads (AWG16, 300 mm flying leads) | U = yellow, V = red, W = black | p. 1 |
| Hall leads (AWG22) | +5 V = red, GND = black, H1 = blue, H2 = white, H3 = green | p. 1. No connector, just flying leads. |
| Shaft loads | 60 N axial, 220 N radial (at 20 mm) | p. 1 |
| Weight | ~2.6 kg | p. 1 |

**Is the current RMS or peak?** The datasheet doesn't say, and the two clues disagree:

1. Nanotec's controller manual tells users to enter the "rated current of the motor (rms value) … (see motor data sheet)" (CSL3 manual p. 17). On that reading, 10.77 A RMS = **15.2 A in VESC units**. The VESC reports the peak of the phase sine.
2. The datasheet's own numbers only fit together if it was measured with block (6-step) commutation, where the current is the DC link current. With Kt = 0.13 N·m per DC amp, the implied no-load speed at 48 V is 3526 rpm, matching the listed 3500. With 0.13 N·m per *RMS* amp, the implied no-load speed would be ~4300 rpm, outside the ±10 % tolerance. On this reading, 10.77 A block current heats the copper as much as 8.8 A RMS sine, which is **12.4 A in VESC units**.

So the continuous rating in VESC units is **12.4–15.2 A**. Use 12.4 A for anything that protects the motor.

## Gearbox key numbers (GPLE60-1S-8-F87)

| Quantity | Value | Source |
|---|---|---|
| Ratio | 8 (nominal) | Nanotec overview, p. 249. **Exact tooth ratio isn't published** in either catalogue (Neugart puts exact ratios in its online Tec Data Finder). Check on the chair, see below. |
| Stages | 1 | part number "1S"; Nanotec overview p. 249 |
| Rated output torque | **18 N·m** | Nanotec overview p. 249. Neugart 2021 p. 21 (T2N) and 2026 p. 21 (T2Z "cyclic torque") agree. |
| Continuous output torque | 15 N·m | Neugart 2026 p. 22 (T2D). Not in the Nanotec doc. |
| Max output torque | **29 N·m** | Nanotec overview p. 249. Neugart 2021 p. 21: T2max 29 N·m, "30,000 rotations of the output shaft permitted". The 2026 catalogue p. 21 lists 28 N·m. |
| Emergency-stop / shock torque | **80 N·m, permitted 1000 times** | Neugart 2021 p. 22 and 2026 p. 23 (T2Stop). Not in any Nanotec doc. |
| Backlash | ≤ 10 arcmin | Nanotec overview p. 249 |
| Efficiency | 97 % | Nanotec overview p. 249. Neugart 2021 p. 20 says 98 % at full load for 1-stage. |
| Max input speed | 13000 rpm (mechanical limit) | Nanotec overview p. 248. Neugart's continuous/thermal input speed for PLE060 is 4500 rpm (2021 p. 22, 2026 p. 22), above the motor's 3500 rpm no-load speed. |
| Moment of inertia (input side) | 6.5 kg·mm² | Nanotec overview p. 249 |
| Shaft loads (output) | 450 N axial, 340 N radial | Nanotec overview p. 248 |
| Service life | 30,000 h at rated torque, 30 °C | Nanotec overview p. 248 |
| Weight | 0.9 kg | Nanotec overview p. 249 |

## Gearbox limits in the units we use

The VESC model gives 1.5 × 4 pole pairs × 0.01778 Wb = 0.1067 N·m per VESC amp at the motor, so 0.853 N·m per VESC amp at the gearbox output. The belt multiplies by 80/44 on the way to the wheel; wheel radius is 0.305 m. The last column uses the datasheet Kt read as RMS instead.

| Gearbox limit | At gearbox shaft | At the wheel | Push per wheel | VESC amps (VESC flux) | VESC amps (datasheet Kt as RMS) |
|---|---|---|---|---|---|
| Continuous (T2D) | 15 N·m | 27.3 N·m | 89 N | 17.6 A | 20.4 A |
| Rated (T2N/T2Z) | 18 N·m | 32.7 N·m | 107 N | 21.1 A | 24.5 A |
| Max (T2max), limited count | 29 N·m | 52.7 N·m | 173 N | **34.0 A** | 39.4 A |
| Emergency stop, 1000× | 80 N·m | 145 N·m | 477 N | 94 A | 109 A |

The motor's 4.2 N·m peak × 8 = 33.6 N·m at the gearbox shaft, **more than the 29 N·m max**. The gearbox, not the motor, sets the peak torque.

## Compared with what we measured and what our docs assume

| Item | Ours | Datasheet | Verdict |
|---|---|---|---|
| Pole pairs in firmware (`vesc_can.h`, `vesc-panel.js`, `story.js`) | 4 | 4 (8 poles) | **OK** |
| VESC `si_motor_poles` | 4 (means 2 pole pairs) | should be **8** | **Wrong.** It only affects the VESC's own SI readouts (speed, distance). Together with `si_gear_ratio = 3.5` (should be 14.545), VESC Tool's km/h is 8.3× too high. Motor control is unaffected. |
| VESC `foc_motor_r` | 0.0749 / 0.0770 Ω | 0.075 Ω (0.15 ÷ 2) | OK, within 3 % |
| VESC `foc_motor_l` | 0.240 / 0.239 mH | 0.235 mH (0.47 ÷ 2) | OK, within 2 % |
| VESC flux linkage | 0.01769 / 0.01778 Wb | No-load 3500 rpm ±10 % implies ~0.0172–0.0210 Wb (sine) | OK. Predicts 3720 rpm no-load, inside tolerance. |
| Torque constant | 0.1067 N·m per VESC amp | 0.13 N·m/A, units unstated | 10–16 % apart depending on the units (see the motor notes). Plausible, unresolved. |
| `N_PER_A` = 5.1 N/A per wheel | 1.5 × 4 × 0.0177 × 14.55 ÷ 0.305 = 5.09 | — | OK as a model value. The datasheet Kt gives 4.4 (RMS reading) to 5.6 (block reading). Gearbox and belt losses cut it ~3–5 % when driving; when braking, losses add to the stopping force. |
| Overall ratio 14.55:1 | 8 × 80/44 | 8:1 nominal | OK, assuming the gearbox is exactly 8.000:1 (unconfirmed) |
| Rated current "10.8 A, unknown units" | plotted as 10.8 VESC amps | 10.77 A, **RMS per Nanotec's manual** | **Units were wrong.** In VESC units it's 12.4–15.2 A (see the motor notes). The motors have more thermal margin than the chart shows. |
| Gearbox "60 N·m" (CDR §12.2, `05-limits.html`, `12b-context.html`) | 60 N·m | **18 N·m rated / 29 N·m max at the gearbox shaft** (32.7 / 52.7 N·m at the wheel) | **Wrong.** No Nanotec or Neugart document gives 60 N·m for this gearbox. The CDR's own Table 8 lists 18 / 29. |
| "~68.8 N·m peak" (CDR) | 4.30 N·m × 16 | 4.2 N·m × 14.545 = 61.1 N·m at the wheel, capped by the gearbox at **52.7 N·m** | **Wrong.** 68.8 comes from the CDR Appendix C script: the old PEACO motor's 4.30 N·m with `gear_ratio = 16.0`. |
| Gearbox current ceiling "~32–39 A" (`05-limits.html`) | from 60 N·m at the wheel | 34 A (VESC flux) to 39 A (datasheet RMS) from 29 N·m | Range happens to survive (two errors cancel), but the reason changes. That ceiling is the *max* torque, allowed only for a limited count. The repeatable rating is ~21 A. |
| VESC `l_current_max` | 32.68 A (L) / 34.81 A (R) | 29 N·m max ≈ 34 A | At the gearbox max. The right side is just over it (29.7 N·m). |
| Highest logged motor current | 42 A (11/22, 17:03) | 29 N·m max ≈ 34 A | **Exceeded T2max** (≈ 36 N·m at the gearbox), well under the 80 N·m emergency-stop rating. |
| Braking limit `l_current_min` −20 A | ≈ 17 N·m at the gearbox | 18 N·m rated | At the rated torque. More braking than ~21 A eats into the limited-count max. |
| Motor temperature input (VESC NTC 10 kΩ configured, reads −77 °C) | expecting a sensor | **The motor has no sensor** | Nothing to connect. Turn the VESC motor-temp sensor off (or fit an external NTC). Otherwise the Teensy has to estimate heat from current (I²t). |

## What would change in `docs/braking-story/story.js` (not edited)

- `N_PER_A: 5.1` can stay. Change its comment: the 4 pole pairs and 14.55 gear are now datasheet-confirmed, and Kt is the measured VESC flux, with the datasheet agreeing to within roughly ±15 %.
- Add gearbox constants so the charts stop using 60 N·m:
  - `GB_RATED_NM: 18`, `GB_MAX_NM: 29`, `GB_ESTOP_NM: 80` (at the gearbox shaft)
  - `BELT: 80 / 44`
  - derived amps: 18 / 29 / 80 N·m ÷ (8 × 1.5 × 4 × 0.01778) ≈ **21 / 34 / 94 A**
- Add `MOTOR_RATED_A_VESC: 12.4` (conservative; 15.2 if RMS is right) to replace the hard-coded `10.8` in the `10b-motor-heat.html` and `05-limits.html` charts.
- Sections that cite the old numbers: `05-limits.html` (60 N·m, 10.8 A, the "~32–39 A" bar), `10b-motor-heat.html` (10.8 A line, "32 A peak torque rating", "if the DB87 has a temperature sensor wire"), `10c-redesign.html` ("about 32 A, to be confirmed"), `12b-context.html` (datasheet asks are now answered).

## Still open

- **What `K3V5` means.** Ask Nanotec with the serial FA7166651. Measure the motor body (112 mm means M length).
- **How long the 32.31 A peak is allowed, and the thermal time constant.** Neither is published; Nanotec would have to supply them.
- **Whether the gearbox ratio is exactly 8:1.** Check on the chair: lift the wheel, zero the VESC tachometer, and turn the wheel exactly 10 times. At 6 counts per electrical revolution × 4 pole pairs × 14.545, expect **3491 counts** if the overall ratio is exactly 14.545.
- **Whether rated current is RMS or block-commutation DC.** Ask Nanotec. Until then use 12.4 A (VESC units) as the continuous limit.
