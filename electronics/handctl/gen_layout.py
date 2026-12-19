#!/usr/bin/env python3
"""Deliberate placement, stackup and planes for the HandCtl board (KiCad pcbnew API).

Run after Chudware's ecad_update_from_sch has populated handctl.kicad_pcb from the schematic.
Chudware placed every footprint in one 460 mm column and cannot set a 4-layer stackup, so this
script does the placement (from the floor plan below) and the board setup; routing, zone fill,
DRC and fabrication outputs go back through Chudware.

Floor plan (contract coordinates: mm from the board's lower-left corner, y up; 160 x 70):
  x   0-38   USB-C (left edge), RP2350B, flash, crystal, 3V3 buck, buttons, SWD, AUX, Qwiic
  x  38-140  24 channel slots, 8.5 mm pitch: channels 1-12 along the bottom edge, 13-24 along
             the top edge (left to right). Each slot: JST PH connector at the edge (two staggered
             rows), DRV8876 behind it, its five passives around it.
  y  26-44   logic band between the two channel rows: 6 x 74HC165, 3 x 74HC595, 3 x 74HC4051,
             12 pull-up arrays
  x 140-160  12 V entry: XT30 (right edge), fuse, reverse-polarity FET, TVS, shunt, bulk caps,
             E-stop connector
Stackup: F.Cu signals, In1.Cu GND plane, In2.Cu power planes (VM under the channel rows,
3V3 under the logic band and MCU), B.Cu signals + GND fill.
"""
import json
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "handctl.kicad_pcb")
OX, OY = 100.0, 170.0          # KiCad position of the contract origin (lower-left corner)
W, H = 160.0, 70.0
PITCH = 8.5
X0 = 38.0


def mm(v):
    return pcbnew.FromMM(v)


def P(cx, cy):
    return pcbnew.VECTOR2I(mm(OX + cx), mm(OY - cy))


def slot_x(i):
    return X0 + PITCH * (i + 0.5)


def place_table():
    """ref -> (cx, cy, orientation deg). Orientation is KiCad's (counter-clockwise on screen)."""
    nl = json.load(open(os.path.join(HERE, "netlist.json")))
    parts = {p["ref"]: p for p in nl["parts"]}
    T = {}
    # ---- channel slots
    by_group = {}
    for p in nl["parts"]:
        by_group.setdefault(p["group"], []).append(p["ref"])
    for n in range(1, 25):
        top = n > 12
        i = (n - 1) % 12
        xc = slot_x(i)
        row = i % 2
        ycon = 4.0 if row == 0 else 11.6
        refs = by_group["ch%d" % n]
        caps = [r for r in refs if r.startswith("C")]
        res = [r for r in refs if r.startswith("R")][0]
        c22, cvcp, cvm, c10 = caps     # order of creation in gen_schematic.py
        s = -1 if top else 1           # mirror for the top row

        def put(ref, dx, y, rot):
            T[ref] = (xc + s * dx, y if not top else H - y, (rot + (180 if top else 0)) % 360)

        put("J_M%d" % n, -5.0, ycon, 0)
        put("U_D%d" % n, 0.0, 19.9, 0)
        put(c10, -2.1, 15.7, 0)
        put(cvm, 2.3, 15.7, 0)
        put(res, -2.6, 24.6, 90)
        put(c22, 1.2, 24.6, 90)
        put(cvcp, 3.0, 24.6, 90)
    # ---- logic band
    chips_b = {"U_P0": 46, "U_E0": 58, "U_M0": 70, "U_E1": 82, "U_P1": 94, "U_E2": 106}
    chips_t = {"U_M1": 46, "U_E3": 58, "U_M2": 70, "U_E4": 82, "U_P2": 94, "U_E5": 106}
    logic_caps = [r for r in by_group["logic"] if r.startswith("C")]
    # decoupling caps were created right after each chip: map chip -> its caps
    lg = by_group["logic"]
    chip_caps = {}
    for idx, r in enumerate(lg):
        if r.startswith("U_"):
            chip_caps[r] = []
            cur = r
        elif r.startswith("C"):
            chip_caps[cur].append(r)
    for row_y, chips, rot in ((29.6, chips_b, 0), (40.4, chips_t, 180)):
        for ref, x in chips.items():
            T[ref] = (x, row_y, rot)
            for k, c in enumerate(chip_caps[ref]):
                T[c] = (x + 4.75, row_y + ((1.7 - 3.4 * k) if len(chip_caps[ref]) > 1 else 0.0), 90)
    for a in range(12):
        T["RN%d" % (a + 1)] = (45.0 + 6.6 * a, 35.0, 0)
    T["R" + str(_res_index(nl, "DIR_OE_N", "3V3"))] = (114.5, 40.4, 90)
    # ---- MCU region
    T["J2"] = (4.1, 35.0, 270)
    T["U1"] = (22.0, 35.0, 0)
    mcu = by_group["mcu"]
    caps = [r for r in mcu if r.startswith("C")]
    # 8 x IOVDD 100n, 4.7u VREG_VIN, 3 x DVDD 100n, 4.7u DVDD, 4.7u VREG_AVDD, 15p, 15p, 100n flash, 100n RUN, 4.7u VBUS
    ring = [(14.6, 39.0, 90), (14.6, 31.0, 90), (18.0, 42.6, 0), (26.0, 42.6, 0), (29.4, 39.0, 90), (29.4, 31.0, 90),
            (18.0, 27.4, 0), (26.0, 27.4, 0),                                   # IOVDD
            (30.6, 44.0, 90),                                                   # VREG_VIN 4.7u
            (22.0, 42.6, 0), (14.6, 35.0, 90), (29.4, 35.0, 90),                # DVDD 100n
            (28.6, 46.8, 0),                                                    # DVDD 4.7u
            (33.4, 44.0, 90),                                                   # VREG_AVDD 4.7u
            (19.0, 23.0, 0), (27.0, 23.0, 0),                                   # crystal 15p
            (12.0, 49.6, 90),                                                   # flash 100n
            (8.0, 43.0, 0),                                                     # RUN 100n
            (8.0, 23.0, 90)]                                                    # VBUS 4.7u
    for r, pos in zip(caps, ring):
        T[r] = pos
    T["L2"] = (32.6, 47.4, 0)
    T["Y1"] = (23.0, 20.5, 0)
    T["U2"] = (17.5, 52.0, 0)
    T["SW1"] = (6.5, 52.5, 0)
    T["SW2"] = (6.5, 46.5, 0)
    T["U3"] = (9.0, 27.5, 90)
    T["J3"] = (28.5, 65.8, 180)
    T["J4"] = (12.0, 66.6, 90)
    T["J5"] = (28.5, 57.6, 180)
    T["D_ST"] = (35.6, 52.0, 90)
    mres = [r for r in mcu if r.startswith("R")]
    # R33 VREG_AVDD, R1k XOUT, R10k QSPI_SS, R1k BOOT, R10k RUN, 5.1k CC1, 5.1k CC2, 27 DP, 27 DM, 4.7k SDA, 4.7k SCL, 330 LED
    rpos = [(33.4, 40.0, 90), (27.0, 20.5, 90), (12.0, 55.4, 90), (10.25, 52.5, 90), (10.5, 46.5, 90),
            (11.6, 39.6, 0), (11.6, 30.4, 0), (16.0, 45.2, 0), (16.0, 47.0, 0), (23.0, 61.0, 0), (23.0, 62.8, 0),
            (35.6, 48.8, 90)]
    for r, pos in zip(mres, rpos):
        T[r] = pos
    # ---- logic power (bottom-left)
    lp = by_group["logic_power"]
    T["D3"] = (21.0, 14.4, 0)
    T["D4"] = (21.0, 11.2, 0)
    T["U5"] = (14.0, 13.0, 90)
    T["L1"] = (14.0, 6.0, 0)
    lcaps = [r for r in lp if r.startswith("C")]
    for r, pos in zip(lcaps, [(17.6, 17.0, 0), (17.6, 9.4, 90), (10.8, 15.6, 90), (8.6, 9.4, 90), (8.6, 13.4, 90)]):
        T[r] = pos
    # ---- power entry (right)
    T["J1"] = (146.4, 30.0, 270)
    T["F1"] = (146.0, 42.2, 0)
    T["Q1"] = (150.0, 16.8, 0)
    T["D2"] = (147.6, 9.6, 0)
    T["R_SH"] = (147.5, 4.0, 0)
    T["U4"] = (155.5, 10.0, 0)
    T["C_B1"] = (133.0, 35.0, 0)
    T["C_B2"] = (151.6, 51.0, 0)
    T["J_ESTOP"] = (146.6, 65.8, 0)
    T["Q2"] = (114.5, 29.6, 0)
    T["D1"] = (157.8, 19.0, 90)
    T["D_VM"] = (141.8, 40.0, 90)
    pw = by_group["power"]
    pr = [r for r in pw if r.startswith("R") and r != "R_SH"]
    pc = [r for r in pw if r.startswith("C") and not r.startswith("C_B")]
    # R: Q1 gate 10k, VM_SENSE 10k, VM_SENSE 2.2k, LED VM 4.7k, ESTOP 10k, SLEEP 1k, SLEEP 100k, FAULT 10k, VREF 10k, VREF 10k
    for r, pos in zip(pr, [(157.8, 23.0, 90), (141.8, 27.2, 90), (141.8, 30.4, 90), (141.8, 36.8, 90),
                           (122.6, 31.2, 0), (118.6, 31.2, 0), (118.6, 29.4, 0), (118.6, 27.6, 0),
                           (40.6, 31.0, 90), (40.6, 39.0, 90)]):
        T[r] = pos
    # C: INA 100n, IBUS 100n, VM_SENSE 100n, ESTOP 100n, VREF 1u
    for r, pos in zip(pc, [(158.8, 10.0, 90), (157.8, 14.0, 90), (141.8, 33.6, 90), (122.6, 29.4, 0),
                           (40.6, 35.0, 90)]):
        T[r] = pos
    # ---- mounting holes
    for r, pos in (("H1", (4, 4)), ("H2", (156, 4)), ("H3", (4, 66)), ("H4", (156, 66))):
        T[r] = (pos[0], pos[1], 0)
    missing = set(parts) - set(T)
    if missing:
        sys.exit("unplaced: %s" % sorted(missing))
    return T


def _res_index(nl, a, b):
    for p in nl["parts"]:
        if p["ref"].startswith("R") and p["ref"][1:].isdigit() and set(p["pins"].values()) == {a, b}:
            return int(p["ref"][1:])
    raise KeyError((a, b))


def courtyard_box(fp):
    """Front courtyard bounding box (mm, KiCad coordinates)."""
    try:
        poly = fp.GetCourtyard(pcbnew.F_CrtYd)
        bb = poly.BBox()
        if bb.GetWidth() > 0:
            return (bb.GetLeft() / 1e6, bb.GetTop() / 1e6, bb.GetRight() / 1e6, bb.GetBottom() / 1e6)
    except Exception:
        pass
    bb = fp.GetBoundingBox(False)
    return (bb.GetLeft() / 1e6, bb.GetTop() / 1e6, bb.GetRight() / 1e6, bb.GetBottom() / 1e6)


def main():
    b = pcbnew.LoadBoard(PCB)
    b.SetCopperLayerCount(4)
    T = place_table()
    fps = {fp.GetReference(): fp for fp in b.GetFootprints()}
    # keep the LCSC field in step with the schematic generator (the source of truth for parts)
    nl = json.load(open(os.path.join(HERE, "netlist.json")))
    for p in nl["parts"]:
        if p["ref"] in fps and p["lcsc"]:
            fps[p["ref"]].SetField("LCSC", p["lcsc"])
    for ref, (cx, cy, rot) in T.items():
        fp = fps[ref]
        if fp.IsFlipped():
            fp.Flip(fp.GetPosition(), False)
        fp.SetOrientationDegrees(0)
        fp.SetPosition(P(cx, cy))
        fp.SetOrientationDegrees(rot)
    # Silkscreen: the board is dense, so passives carry no reference on the silk (the assembly
    # drawing and the CPL have them); ICs, connectors, switches and LEDs keep a small one.
    for fp in b.GetFootprints():
        ref = fp.Reference()
        small = fp.GetReference()[0] in "RCLDQ" and not fp.GetReference().startswith(("D_", "C_B"))
        small = small or fp.GetReference().startswith("RN")
        ref.SetVisible(not small)
        ref.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
        ref.SetTextThickness(mm(0.12))
        fp.Value().SetVisible(False)
    # Chudware's ecad_update_from_sch named the nets without KiCad's sheet prefix ("GND" for the
    # schematic's local label net "/GND"), which KiCad's schematic-parity check flags on every pad.
    # No-connect pins got named nets ("N$6"); KiCad wants them unconnected.
    for name, net in list(b.GetNetsByName().items()):
        name = str(name)
        if not name:
            continue
        if name.startswith("N$"):
            for pad in b.GetPads():
                if pad.GetNetname() == name:
                    pad.SetNetCode(0)
        elif not name.startswith("/"):
            net.SetNetname("/" + name)
    b.BuildConnectivity()
    # ---- outline
    for d in list(b.GetDrawings()):
        if d.GetLayer() == pcbnew.Edge_Cuts:
            b.Remove(d)
    rect = pcbnew.PCB_SHAPE(b)
    rect.SetShape(pcbnew.SHAPE_T_RECT)
    rect.SetStart(P(0, H))
    rect.SetEnd(P(W, 0))
    rect.SetLayer(pcbnew.Edge_Cuts)
    rect.SetWidth(mm(0.1))
    b.Add(rect)
    # ---- design rules (JLCPCB 4-layer standard process, with margin)
    ds = b.GetDesignSettings()
    ds.SetAuxOrigin(P(0, 0))          # drill/place origin = board lower-left corner
    ds.m_TrackMinWidth = mm(0.127)
    ds.m_MinClearance = mm(0.127)
    ds.m_ViasMinSize = mm(0.45)
    ds.m_MinThroughDrill = mm(0.2)
    ds.m_ViasMinAnnularWidth = mm(0.1)
    ds.m_CopperEdgeClearance = mm(0.3)
    ds.m_HoleToHoleMin = mm(0.25)
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetClearance(mm(0.15))
    nc.SetTrackWidth(mm(0.2))
    nc.SetViaDiameter(mm(0.6))
    nc.SetViaDrill(mm(0.3))
    # ---- planes
    for z in list(b.Zones()):
        b.Remove(z)

    def zone(net, layer, pts, prio=0, name=""):
        z = pcbnew.ZONE(b)
        z.SetLayer(layer)
        code = [c for c, n in b.GetNetInfo().NetsByNetcode().items() if n.GetNetname() == "/" + net][0]
        z.SetNetCode(code)
        z.SetAssignedPriority(prio)
        z.SetZoneName(name or net)
        z.SetLocalClearance(mm(0.25))
        z.SetMinThickness(mm(0.2))
        z.SetThermalReliefGap(mm(0.3))
        z.SetThermalReliefSpokeWidth(mm(0.4))
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            v = P(x, y)
            ol.Append(v.x, v.y)
        b.Add(z)

    full = [(0.3, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (0.3, H - 0.3)]
    zone("GND", pcbnew.In1_Cu, full, 0, "GND_plane")
    zone("GND", pcbnew.B_Cu, full, 0, "GND_bottom")
    # In2: VM under both channel rows and the power column, joined along the right; 3V3 elsewhere.
    vm = [(37.0, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (37.0, H - 0.3), (37.0, 45.5), (139.0, 45.5),
          (139.0, 24.5), (37.0, 24.5)]
    zone("VM", pcbnew.In2_Cu, vm, 1, "VM_plane")
    zone("3V3", pcbnew.In2_Cu, full, 0, "3V3_plane")
    filler = pcbnew.ZONE_FILLER(b)
    filler.Fill(b.Zones())
    b.Save(PCB)
    # ---- overlap / edge report
    boxes = {}
    for fp in b.GetFootprints():
        boxes[fp.GetReference()] = courtyard_box(fp)
    bad = []
    refs = sorted(boxes)
    for i, a in enumerate(refs):
        ax0, ay0, ax1, ay1 = boxes[a]
        if ax0 < OX - 0.01 or ax1 > OX + W + 3.5 or ay0 < OY - H - 0.01 or ay1 > OY + 0.01:
            if a not in ("J1", "J2"):
                bad.append(("edge", a, boxes[a]))
        for bref in refs[i + 1:]:
            bx0, by0, bx1, by1 = boxes[bref]
            ox = min(ax1, bx1) - max(ax0, bx0)
            oy = min(ay1, by1) - max(ay0, by0)
            if ox > 0.02 and oy > 0.02:
                bad.append(("overlap", a, bref, round(ox, 2), round(oy, 2)))
    for x in bad:
        print(*x)
    print("placed", len(T), "issues", len(bad))


if __name__ == "__main__":
    main()
