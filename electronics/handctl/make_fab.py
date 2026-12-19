#!/usr/bin/env python3
"""JLCPCB assembly files for HandCtl: BOM (Comment, Designator, Footprint, LCSC) and CPL
(Designator, Mid X, Mid Y, Layer, Rotation), from netlist.json and KiCad's position export.

Chudware's ecad_export(kind='bom') writes one line per part with no LCSC column, and its 'cpl'
and 'bom' kinds both write fab/handctl.csv, so the second overwrites the first; this script
writes the JLCPCB formats instead. Rotation offsets for JLC's part library are not applied:
check the parts preview on the JLCPCB order page (the usual suspects are SOT-23, QFN and the
JST/XT30 connectors).
"""
import csv
import json
import os
import subprocess
import tempfile
from collections import OrderedDict

HERE = os.path.dirname(os.path.abspath(__file__))
FAB = os.path.join(HERE, "fab")
NOT_ASSEMBLED = {"H1", "H2", "H3", "H4"}          # mounting holes


def main():
    os.makedirs(FAB, exist_ok=True)
    nl = json.load(open(os.path.join(HERE, "netlist.json")))
    parts = {p["ref"]: p for p in nl["parts"]}
    with tempfile.TemporaryDirectory() as td:
        pos = os.path.join(td, "pos.csv")
        subprocess.run(["kicad-cli", "pcb", "export", "pos", "--format", "csv", "--units", "mm",
                        "--side", "front", "--use-drill-file-origin", "-o", pos,
                        os.path.join(HERE, "handctl.kicad_pcb")], check=True, capture_output=True)
        rows = list(csv.DictReader(open(pos)))
    # CPL
    with open(os.path.join(FAB, "handctl_cpl_jlcpcb.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        n = 0
        for r in sorted(rows, key=lambda r: r["Ref"]):
            if r["Ref"] in NOT_ASSEMBLED:
                continue
            w.writerow([r["Ref"], "%.3fmm" % float(r["PosX"]), "%.3fmm" % float(r["PosY"]),
                        "Top", "%.1f" % (float(r["Rot"]) % 360)])
            n += 1
    # BOM, grouped by (value, footprint, LCSC)
    groups = OrderedDict()
    for ref in sorted(parts, key=lambda s: (s.rstrip("0123456789"), int("0" + "".join(c for c in s if c.isdigit())))):
        if ref in NOT_ASSEMBLED:
            continue
        p = parts[ref]
        val = "B6B-PH-K-S" if ref.startswith("J_M") else p["value"]
        key = (val, p["footprint"].split(":")[-1], p["lcsc"])
        groups.setdefault(key, []).append(ref)
    with open(os.path.join(FAB, "handctl_bom_jlcpcb.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC", "Quantity"])
        for (val, fp, lcsc), refs in groups.items():
            w.writerow([val, ",".join(refs), fp, lcsc, len(refs)])
    print("CPL rows", n, "BOM lines", len(groups), "parts", sum(len(v) for v in groups.values()))


if __name__ == "__main__":
    main()
