"""Whole-hand interference at every gesture, on the part solids (CSG point sampling of cad/ops).

For each gesture in design/gestures.json, every pair of components is tested: the sample points of one
part (grid STEP mm) that fall inside the other. Hardware is not included (bearings sit in pockets cut
for them). Writes cad/pose_check.json.

Run:  python3 cad/check_poses.py [step_mm]
"""
import itertools
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import check_geometry as C  # noqa: E402
import generate as G  # noqa: E402


def main():
    step = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5
    spec = json.load(open(os.path.join(ROOT, "design", "hand_spec.json")))
    lib = json.load(open(os.path.join(ROOT, "design", "gestures.json")))
    comps = [c for c in spec["components"] if c["part"] != "forearm_frame"]
    parts = {c["part"] for c in comps}
    solids = {p: C.Solid(p) for p in parts}
    clouds = {p: solids[p].cloud(step) for p in parts}
    rest = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
    report = {"step_mm": step, "gestures": {}}
    worst = 0
    for name, pose in sorted(lib["gestures"].items()):
        q = dict(rest)
        q.update(pose)
        w = G.fk(spec, q)
        boxes = {}
        for c in comps:
            P = C.xform(w[c["id"]], clouds[c["part"]])
            boxes[c["id"]] = (P.min(0), P.max(0), P)
        hits = []
        for a, b in itertools.combinations([c["id"] for c in comps], 2):
            la, ha, Pa = boxes[a]
            lb, hb, Pb = boxes[b]
            if np.any(ha < lb) or np.any(hb < la):
                continue
            pb = G.COMP[b]["part"] if b in G.COMP else next(c["part"] for c in comps if c["id"] == b)
            sel = np.all((Pa >= lb) & (Pa <= hb), axis=1)
            if not sel.any():
                continue
            local = C.xform(C.inv(w[b]), Pa[sel])
            n = int(solids[pb].inside(local).sum())
            if n:
                hits.append({"a": a, "b": b, "points": n, "approx_mm3": round(n * step ** 3, 2)})
        hits.sort(key=lambda h: -h["points"])
        worst = max([worst] + [h["points"] for h in hits])
        report["gestures"][name] = hits
        print("%-16s %s" % (name, ", ".join("%s~%s %.1f mm3" % (h["a"], h["b"], h["approx_mm3"]) for h in hits) or "clear"))
    report["clear"] = worst == 0
    json.dump(report, open(os.path.join(HERE, "pose_check.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
