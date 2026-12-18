#!/usr/bin/env python3
"""Gesture library + thumb-opposition reach test for the hand.

Reads design/hand_spec.json, solves the thumb-to-fingertip opposition poses by numerical
inverse kinematics inside the joint limits (a Kapandji-style reach test), and writes
design/gestures.json (also copied into docs/ for the web viewer).
Pure standard library.
"""
import json
import math
import os
import random
import shutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "cad"))
from generate import fk, apply, dot  # noqa: E402

spec = json.load(open(os.path.join(ROOT, "design", "hand_spec.json")))
LIM = {c["joint"]: c["limits"] for c in spec["components"] if c["joint"]}
REST = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
FINGERS = ["index", "middle", "ring", "little"]


def pad(world, digit):
    t = spec["fingertips"][digit]
    m = world[t["component"]]
    p = apply(m, t["pad"])
    n = [-m[0][2], -m[1][2], -m[2][2]]          # palmar normal of the distal phalanx
    return p, n


def full(q):
    """Fill in rest values and the DIP coupling."""
    out = dict(REST)
    out.update(q)
    for c in spec["components"]:
        if c["couple"] and c["joint"] not in q:
            out[c["joint"]] = c["couple"]["ratio"] * out[c["couple"]["to"]]
    return out


def chain_fk(q, tips):
    """FK restricted to the components above the given fingertips (fast path for IK)."""
    by = {c["id"]: c for c in spec["components"]}
    need = set()
    for t in tips:
        c = spec["fingertips"][t]["component"]
        while c:
            need.add(c)
            c = by[c]["parent"]
    sub = dict(spec, components=[c for c in spec["components"] if c["id"] in need])
    return fk(sub, q)


def oppose(finger, seed=1):
    """Thumb pad to <finger> pad: returns (pose, gap_mm, normal_dot)."""
    names = ["thumb_cmc_abd", "thumb_cmc_flex", "thumb_mcp", "thumb_ip",
             finger + "_mcp_abd", finger + "_mcp_flex", finger + "_pip"]
    if finger in ("ring", "little"):
        names.append(finger + "_cmc")
    rng = random.Random(seed)

    def cost(v):
        q = full(dict(zip(names, v)))
        w = chain_fk(q, ("thumb", finger))
        pt, nt = pad(w, "thumb")
        pf, nf = pad(w, finger)
        d = [pf[i] - pt[i] for i in range(3)]
        # pads touch face to face: thumb pad sits 1 mm off the finger pad along its normal
        tgt = [pf[i] + nf[i] * 1.0 - pt[i] for i in range(3)]
        e = dot(tgt, tgt) + 30.0 * (1 + dot(nt, nf)) ** 2
        e += 0.002 * sum(((x - REST[n]) / 30.0) ** 2 for n, x in zip(names, v))
        return e, math.sqrt(dot(d, d)), dot(nt, nf)

    best = None
    for _ in range(14):
        v = [rng.uniform(*LIM[n]) for n in names]
        e = cost(v)[0]
        step = 20.0
        while step > 0.02:
            improved = False
            for i, n in enumerate(names):
                for s in (step, -step):
                    t = list(v)
                    t[i] = min(LIM[n][1], max(LIM[n][0], t[i] + s))
                    et = cost(t)[0]
                    if et < e - 1e-9:
                        v, e, improved = t, et, True
            if not improved:
                step /= 2
        if best is None or e < best[0]:
            best = (e, v)
    e, v = best
    _, gap, nd = cost(v)
    return {n: round(x, 1) for n, x in zip(names, v)}, gap, nd


def curl(fingers, mcp=85, pip=100):
    q = {}
    for f in fingers:
        q[f + "_mcp_flex"] = mcp
        q[f + "_pip"] = pip
    return q


def main():
    g = {}
    g["open"] = {}
    g["relaxed"] = dict(curl(FINGERS, 25, 35), thumb_cmc_abd=15, thumb_cmc_flex=5, thumb_mcp=15, thumb_ip=15,
                        ring_cmc=4, little_cmc=8)
    fist = dict(curl(FINGERS), ring_cmc=10, little_cmc=20,
                thumb_cmc_abd=38, thumb_cmc_flex=28, thumb_mcp=40, thumb_ip=45)
    g["fist"] = fist
    g["spread"] = {"index_mcp_abd": REST["index_mcp_abd"] - 16, "ring_mcp_abd": REST["ring_mcp_abd"] + 12,
                   "little_mcp_abd": REST["little_mcp_abd"] + 12, "thumb_cmc_flex": -22, "thumb_cmc_abd": 10}
    g["point"] = dict(fist, index_mcp_flex=0, index_pip=0)
    g["peace"] = dict(fist, index_mcp_flex=0, index_pip=0, middle_mcp_flex=0, middle_pip=0,
                      index_mcp_abd=REST["index_mcp_abd"] - 10, middle_mcp_abd=8)
    g["thumbs_up"] = dict(curl(FINGERS), ring_cmc=10, little_cmc=20, thumb_cmc_flex=-20, thumb_cmc_abd=0)
    g["hook"] = dict(curl(FINGERS, 0, 100))
    g["wrist_wave_a"] = {"wrist_dev": 28}
    g["wrist_wave_b"] = {"wrist_dev": -18}
    g["wrist_flex"] = dict(g["relaxed"], wrist_flex=60)
    g["wrist_extend"] = dict(g["relaxed"], wrist_flex=-50)
    report = []
    for f in FINGERS:
        pose, gap, nd = oppose(f)
        g["oppose_" + f] = pose
        report.append((f, gap, nd, pose))
    for name, q in g.items():
        for j, v in q.items():
            lo, hi = LIM[j]
            assert lo - 1e-6 <= v <= hi + 1e-6, (name, j, v, LIM[j])
    sequence = ["open", "relaxed", "fist", "open", "spread", "open", "oppose_index", "open", "oppose_middle", "open",
                "oppose_ring", "open", "oppose_little", "open", "point", "peace", "thumbs_up", "hook", "open",
                "wrist_wave_a", "wrist_wave_b", "wrist_flex", "wrist_extend", "open"]
    out = {"gestures": g, "demo_sequence": sequence,
           "opposition_reach": [{"finger": f, "pad_gap_mm": round(gap, 2), "pad_normal_dot": round(nd, 3)}
                                for f, gap, nd, _ in report]}
    path = os.path.join(ROOT, "design", "gestures.json")
    json.dump(out, open(path, "w"), indent=1)
    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    shutil.copy(path, os.path.join(ROOT, "docs", "gestures.json"))
    shutil.copy(os.path.join(ROOT, "design", "hand_spec.json"), os.path.join(ROOT, "docs", "hand_spec.json"))
    for f, gap, nd, pose in report:
        print("oppose %-7s pad gap %5.2f mm  normal dot %+.2f  %s" % (f, gap, nd, pose))


if __name__ == "__main__":
    main()
