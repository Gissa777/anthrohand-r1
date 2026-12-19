# HandCtl: 24-channel tendon motor controller

HandCtl is the controller board for ANTHROHAND-R1. It runs 24 brushed DC gearmotors with quadrature encoders from a 12 V supply.

The board is built to [../CONTRACT.md](../CONTRACT.md): 160 × 70 mm, 4 layers, 4 × M3 holes, parts on the top side only, nothing taller than 12 mm. It has 12 motor connectors along each long edge (channels 1-12 at the bottom, 13-24 at the top, numbered left to right), USB-C on the left, and XT30 power plus the E-stop on the right.

## Status

| Item | State |
|---|---|
| Schematic (`gen_schematic.py` → `handctl.kicad_sch`) | Done. 291 parts. KiCad ERC: **0 violations**. Chudware ERC: 0 errors. Chudware lint: clean. |
| Placement, stackup and planes (`gen_layout.py`, then Chudware) | Done. KiCad DRC: 0 courtyard overlaps. All parts inside the 160 × 70 outline (USB-C and XT30 mouths overhang the edge on purpose). The 24 JST ZH motor connectors were swapped in, placed and rotated in Chudware (`ecad_update_from_sch`, `apply_ascii_edits`). The bottom row is at 0°, the top row at 180°. |
| Routing | **Not done.** Read [Routing](#routing) before ordering. |
| BOM and CPL, JLCPCB format (Chudware `ecad_export` → `fab/handctl-bom.csv`, `fab/handctl-cpl.csv`) | Done. 287 placed parts, an LCSC number on every line. 49 BOM lines, one per LCSC part. |
| Gerbers and drill | **Not exported on purpose.** An unrouted board must not be ordered. |
| `handctl.step` | Chudware `ecad_to_3d` builds the drilled board plus one envelope box per component (288 bodies). KiCad's own 3D models are not installed here, so it falls back to its native build. |

Regenerate everything with:

```
python3 gen_schematic.py && python3 gen_layout.py
```

Then, in Chudware:

- `ecad_update_from_sch(pcb, sch, net_names="kicad")` builds the footprints and net bindings from the schematic, with KiCad's `/NET` names, so schematic parity is clean.
- `ecad_run_drc` checks the board.
- `ecad_export(kind="bom"|"cpl", opts={"format":"jlcpcb"}, path="fab/")` writes the assembly files.
- `ecad_fill_zones` refills the pours after any part moves.
- `ecad_to_3d` writes `handctl.step`.

`gen_layout.py` sets the stackup, the outline, the design rules and the zones, and places every part.

The CPL uses KiCad's absolute coordinates, with Y negative. Export the Gerbers in the same frame, without an aux origin.

## Block diagram

```
 12 V XT30 ─► 10 A mini-blade fuse ─► AOD4185 P-FET (reverse polarity) ─► SMBJ15CA TVS ─► 5 mΩ shunt ─► VM plane (In2)
                                                                              │INA180A2 (0.25 V/A) → IBUS_SENSE (GPIO44)
   VM ─┬─ 10k/2.2k → VM_SENSE (GPIO43)       2 × 470 µF bulk, 10 µF + 100 nF at each driver
       └─ B5819W ─┐
 USB VBUS ─ B5819W ┴─► VIN_LOGIC ─► AP63203 buck ─► 3V3 (In2 under the logic band and MCU)

 USB-C ─ USBLC6 ─ RP2350B (QFN-80) ── W25Q128 flash, 12 MHz crystal, BOOTSEL, RESET, SWD (JST SH), AUX UART, Qwiic
           │
           ├─ GPIO0-15, 32-39 ─────────────► EN (PWM) of DRV8876 #1-24
           ├─ DIR_DATA/CLK/LATCH/OE ─► 3 × 74HC595 ─► PH of DRV8876 #1-24
           ├─ ENC_DATA/CLK/LOAD ◄── 6 × 74HC165 ◄── 48 encoder lines (10k pull-ups)
           ├─ IMUX_S0-2 ─► 3 × 74HC4051 ◄── 24 × IPROPI ; COM → IMUX0-2 (GPIO40-42, ADC)
           ├─ SLEEP_CMD (GPIO26) ─1k─► DRV_SLEEP_N (100k pull-down) ◄── 2N7002 pulled low by ESTOP_N
           └─ DRV_FAULT_N (GPIO27, wired-OR of 24 nFAULT, 10k pull-up), ESTOP_N (GPIO30)

 Each channel: DRV8876PWP (PH/EN, PMODE=GND, IMODE=GND) → JST ZH 1.5 mm 6-pin (B6B-ZR, the Waveshare motor's own connector): 1 M1, 2 GND, 3 ENC_A, 4 ENC_B, 5 3V3, 6 M2
```

**E-stop is enforced in hardware.** J_ESTOP takes a normally closed switch to GND.

- If the switch opens, or the cable is unplugged, the 10k pull-up drives ESTOP_N high.
- That turns on Q2 (2N7002), which pulls DRV_SLEEP_N to GND and puts all 24 drivers to sleep (outputs Hi-Z).
- The MCU's SLEEP_CMD drives DRV_SLEEP_N through 1 kΩ, so the transistor wins over firmware.
- At reset, the 100 k pull-down keeps the drivers asleep until firmware wakes them.

## Current limit (DRV8876)

All figures below come from the TI DRV8876 datasheet (SLVSDS7B): the pin-functions table, and section 8.3.3 on current sensing and regulation.

- IPROPI sources a current proportional to load current: A_IPROPI = **1000 µA/A** (typ., ±7.5 % scaling error at higher currents).
- With IMODE = GND, the chopping limit is reached when V(IPROPI) = V(VREF). The limit is ITRIP = VREF / (R_IPROPI × A_IPROPI).
- VREF = 3V3 × 10k/(10k+10k) = **1.65 V**, shared by all 24 drivers and decoupled with 1 µF.
- R_IPROPI = **3.3 kΩ** (1 %), which gives **ITRIP = 1.65 / (3300 × 0.001) = 0.50 A**.
- Sense scale is 3.3 kΩ × 1 mA/A = **3.3 V/A**. That is 1.65 V at the 0.5 A limit and full scale on the RP2350 ADC at 1.0 A.
- Firmware reads each channel by setting IMUX_S0-2 and sampling IMUX0-2. The 1 nF on each mux output gives the ADC a charge reservoir.
- To change the limit for every channel, change the VREF divider. For one channel, change its R_IPROPI. Keep VREF within the datasheet's 0.3-3.3 V range.

Driver support parts, per the datasheet's typical application:

- CPH-CPL: 22 nF rated for VM (50 V part used).
- VCP-VM: 100 nF, 16 V or more (25 V part used).
- VM: 0.1 µF placed at the pin, plus 10 µF 25 V per driver, plus 2 × 470 µF bulk on the VM plane.
- PMODE = GND selects PH/EN mode. The PWP thermal pad goes to GND through the footprint's thermal vias.

## Power budget

| Rail | Load | Notes |
|---|---|---|
| VM (12 V) | 24 × 0.5 A ITRIP = 12 A theoretical | Every channel stalled at once. The 10 A fuse and firmware's IBUS_SENSE limit stop this. A real grasp is about 4-6 A peak. |
| 3V3 | about 160 mA | RP2350 ~50 mA, 24 encoders × ~4 mA (hall, N20-class), logic ICs and pull-ups ~10 mA, LEDs ~5 mA. AP63203 is rated 2 A. |
| VIN_LOGIC from 12 V | about 55 mA | 0.16 A × 3.3 V / 0.85 / 12 V. |
| USB only | logic and encoders work, motors do not | VBUS − 0.4 V Schottky drop is above the AP63203's 3.8 V minimum input. Lets you flash and test with no 12 V supply. |

Bus current: 5 mΩ × 20 (INA180A2) = 0.1 V/A on IBUS_SENSE, so 33 A full scale. Shunt loss is 0.5 W at 10 A, within the 2512 part's 1 W rating.

## Board

- **Stackup:** 4 layers, 1.6 mm (JLC04161H-7628 or similar).
  - F.Cu: signals.
  - In1.Cu: solid GND.
  - In2.Cu: VM pour under both channel rows and the power column, 3V3 pour under the logic band and MCU.
  - B.Cu: signals and a GND fill.
- **Placement:**
  - Each of the 24 channel slots is a vertical strip 8.5 mm wide: connector at the board edge, DRV8876 behind it, passives on either side. The bottom row is mirrored for the top.
  - Connectors sit in two staggered rows, so a 14.95 mm wide PH housing fits on an 8.5 mm pitch.
  - Shift registers and muxes run in two rows through the middle, between the two driver rows, with the 10k pull-up arrays between them.
  - The MCU and USB are on the left, the 12 V entry on the right.
- **Rules:** JLCPCB standard 4-layer, 0.15 mm default clearance and 0.2 mm track. Vias 0.6/0.3 mm. Copper to edge 0.3 mm.
  - Chudware net classes: `power_12v` (10 A, 2.5 mm), `motor_1a` (1 A, 0.5 mm), `usb` (90 Ω differential).

## Routing

**The board is placed but not routed. Do not order it in this state.**

Chudware's `ecad_autoroute` was run again on 2026-12-19 (Chudware 86b1e1c81):

| Signal layers | Grid | Routed / 308 nets | Airwires left |
|---|---|---|---|
| F.Cu, B.Cu (In1 = GND plane, In2 = VM + 3V3) | 0.25 mm | 241 | 293 |
| F.Cu, B.Cu | 0.20 mm | 245 | 271 |
| F.Cu, In2.Cu, B.Cu | 0.25 mm | 283 | 230 |
| F.Cu, In2.Cu, B.Cu, /VM skipped (Chudware b554fb5a1, with #431 and #433 fixed) | 0.25 mm | 286 / 307 | 226; no DRC removals, all failures congested |

- **Every run drops /VM.** The router overlaps a VM stitch track with another net, then removes all 102 VM pad connections (Chudware #436).
- **Other router limits:** Chudware #431 (wrong "blocked" verdict; `skip_nets` ignores pour nets) and #433 (no neck-down of wide tracks at 0.65 mm pads).
- **Congestion with two signal layers:** what's left is the shared buses (DRV_SLEEP_N, DRV_FAULT_N, VREF, 3V3) and about 20 single connections near the drivers.
- **Stackup change worth taking:** opening In2 to signals in the middle band (VM and 3V3 pour around them) is the biggest gain.
- **Clearance fix:** `power_12v` clearance was cut from 0.25 to 0.15 mm (IPC-2221 needs 0.1 mm at 16 V). At 0.25, no motor OUT2 track could leave the DRV8876 pin next to VM.
- The partly routed boards are not committed. Rerun once the Chudware issues are fixed. A Freerouting bridge is requested in Chudware #379.

After routing: fill zones, run DRC, then export gerbers and drill:

```
kicad-cli pcb export gerbers --layers F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,F.Silkscreen,F.Mask,B.Mask,B.Silkscreen,Edge.Cuts -o fab/gerber handctl.kicad_pcb
kicad-cli pcb export drill -o fab/gerber/ handctl.kicad_pcb
```

Re-export the BOM and CPL with Chudware if any part moved.

## DRC on the placed board (kicad-cli, with schematic parity)

- **unconnected_items 499:** expected, because the board is unrouted.
- **silkscreen warnings (overlap, over copper, edge):** cosmetic. JLC clips silk from exposed copper. Passive references are hidden on purpose, since the CPL carries them.
- **footprint_symbol_field_mismatch:** 0. Chudware writes every schematic field (LCSC included) as a KiCad footprint property.
- **net_conflict:** 0, now that the board is synced with `net_names="kicad"`.
- **isolated_copper 1:** a VM pour sliver on In2 at the bottom-left of the channel band. It disappears once the GND/VM fanout vias exist.

## Bring-up

1. **Bare board.** Check resistance from VM to GND and from 3V3 to GND: neither may be a short.
2. **USB only.** Expect 3V3 = 3.30 V. The RP2350 enumerates as RP2350 boot (hold BOOTSEL and tap RESET). Flash a blink to `LED_STATUS` (GPIO31).
3. **12 V through a current-limited bench supply (1 A), E-stop closed.**
   - VM_SENSE reads about 12 × 2.2/12.2 = 2.16 V.
   - IBUS_SENSE reads about 0 V.
   - Reverse the leads: nothing happens, because the P-FET blocks.
4. **E-stop.** Open J_ESTOP. DRV_SLEEP_N must read 0 V whatever GPIO26 does.
5. **One motor on channel 1.**
   - Set nSLEEP high, PH via the 595 chain, EN with 20 % PWM. Check direction and encoder counts.
   - Stall it by hand: IPROPI rises to about 1.65 V and the current chops at about 0.5 A.
6. **All channels.** Step through all 24. Check that the mux maps channel n to IMUX(n−1)/8, input (n−1)%8.

## Cost

Part numbers were checked against LCSC on 2026-12-18 where marked. Prices are LCSC 1-10 pc snapshots and vary between cached pages.

| Part | LCSC | Each | Per board | Checked |
|---|---|---|---|---|
| DRV8876PWPR × 24 | C575551 | ~$0.35-0.71 | ~$12 | yes |
| RP2350B | C42415655 | ~$1.19 | $1.19 | yes (the earlier C42411118 is the RP2350**A**, now corrected) |
| W25Q128JVSIQ | C97521 | ~$1.6 | $1.6 | yes |
| AP63203WU-7 | C780769 | ~$0.33-0.72 | $0.5 | yes (the earlier C2071056 is the 5 V AP63205, now corrected) |
| INA180A2IDBVR | C192764 | ~$0.12-0.29 | $0.2 | yes |
| AOD4185 | C400894 | ~$0.34 | $0.34 | yes (corrected) |
| 74HC165PW × 6 | C80696 | ~$0.15 | $0.9 | yes (corrected) |
| 74HC595PW × 3 | C5948 | ~$0.12 | $0.4 | yes (corrected) |
| 74HC4051PW × 3 | C5645 | ~$0.2 | $0.6 | yes (corrected) |
| JST B6B-ZR-3.4(LF)(SN) × 24 | C495631 | ~$0.11-0.14 | $3.0 | yes, 2026-12-19 (25k in stock). Was PH 2.0, which does not mate with the motor |
| XT30PW-M | C431092 | ~$0.5 | $0.5 | yes (corrected) |
| USB-C HRO TYPE-C-31-M-12 | C165948 | ~$0.17 | $0.17 | yes |
| SMBJ15CA | C113989 | ~$0.04 | $0.04 | yes (corrected) |
| 10 A mini blade fuse | C3164524 | — | ~$0.3 | **no**. The footprint solders the fuse directly. If JLC can't place it, hand-solder it, or swap in a holder (e.g. C206907, which is THT). |
| Passives, LEDs, crystal, switches, inductors, Schottkys, 2N7002, 470 µF, SH/XH headers | basic/extended numbers in the BOM | | ~$6 | **no** (common JLC basic parts, from memory) |

**Parts per board: about $28.**

JLCPCB order estimate (not a live quote), 5 bare boards with 2 assembled:

| Line | Estimate |
|---|---|
| 5 × 4-layer 160 × 70 mm, 1.6 mm, HASL | ~$40-55 |
| PCBA setup + stencil (standard PCBA: QFN-80 at 0.4 mm pitch) | ~$35 |
| Extended-part loading fee, ~25 unique extended parts × $3 | ~$75 |
| Parts for 2 boards, plus JLC minimum quantities on passives | ~$65 |
| Through-hole soldering (24 PH, XT30, XH, header) × 2 | ~$20 |
| Shipping (DHL/FedEx economy) | ~$25 |
| **Total** | **~$260-275** |

To cut cost:

- Hand-solder the THT connectors (−$20).
- Order 2 boards instead of 5 (−$15).
- The extended-part fee is the biggest fixed cost. Swapping parts for JLC basic equivalents where they exist (the LEDs, the 2N7002, the Schottkys) saves $3 per line.
