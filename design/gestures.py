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
import functools
print = functools.partial(print, flush=True)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "cad"))
from generate import fk, apply, dot, DIGITS  # noqa: E402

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
    """Fill in rest values. Every joint has its own motor, so nothing is coupled."""
    out = dict(REST)
    out.update(q)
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


# ---- collision model: every link is an oriented box (the envelope of the printed part), the palm is one box
BOXES = {}          # component id -> (local centre, half extents)
for _d, _seg in DIGITS.items():
    for _n, (_L, _W, _T) in _seg.items():
        if _d == "thumb" or _n != "mc":
            y0, y1 = -_T / 2, (_L if _n == "dp" else _L + _T / 2)
            BOXES["%s_%s" % (_d, _n)] = ([0, (y0 + y1) / 2, 0], [_W / 2, (y1 - y0) / 2, _T / 2])
BOXES["palm"] = ([2.8, 46.7, -0.4], [30.8, 52.7, 7.0])          # palm part envelope without the eyelet blocks
BOXES["ring_mc"] = ([-2.0, 26.0, 0], [8.0, 31.0, 6.6])
BOXES["little_mc"] = ([-4.5, 22.0, 0], [10.5, 27.0, 6.6])
THUMB_LINKS = ["thumb_mc", "thumb_pp", "thumb_dp"]
MARGIN = 0.4        # mm of clearance the solver asks for


def obb(world, link):
    m = world[link]
    c, h = BOXES[link]
    return (apply(m, c), [[m[0][k], m[1][k], m[2][k]] for k in range(3)], h, math.sqrt(dot(h, h)))


def sat_pen(A, B, margin=MARGIN):
    """Penetration depth of two oriented boxes (0 if they are at least `margin` apart on some axis)."""
    ca, ua, ha, ra = A
    cb, ub, hb, rb = B
    t = [cb[i] - ca[i] for i in range(3)]
    if dot(t, t) > (ra + rb + margin) ** 2:
        return 0.0
    best = 1e9
    axes = ua + ub
    for i in range(3):
        for j in range(3):
            x = [ua[i][1] * ub[j][2] - ua[i][2] * ub[j][1], ua[i][2] * ub[j][0] - ua[i][0] * ub[j][2],
                 ua[i][0] * ub[j][1] - ua[i][1] * ub[j][0]]
            n = math.sqrt(dot(x, x))
            if n > 1e-6:
                axes.append([v / n for v in x])
    for ax in axes:
        ea = sum(ha[k] * abs(dot(ua[k], ax)) for k in range(3))
        eb = sum(hb[k] * abs(dot(ub[k], ax)) for k in range(3))
        over = ea + eb + margin - abs(dot(t, ax))
        if over <= 0:
            return 0.0
        if over < best:
            best = over
    return best


def seg_dist(p1, q1, p2, q2):
    """Shortest distance between segments p1-q1 and p2-q2."""
    d1 = [q1[i] - p1[i] for i in range(3)]
    d2 = [q2[i] - p2[i] for i in range(3)]
    r = [p1[i] - p2[i] for i in range(3)]
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    c, b = dot(d1, r), dot(d1, d2)
    den = a * e - b * b
    s_ = min(1.0, max(0.0, (b * f - c * e) / den)) if den > 1e-9 else 0.0
    t = (b * s_ + f) / e
    if t < 0.0:
        t, s_ = 0.0, min(1.0, max(0.0, -c / a))
    elif t > 1.0:
        t, s_ = 1.0, min(1.0, max(0.0, (b - c) / a))
    v = [r[i] + d1[i] * s_ - d2[i] * t for i in range(3)]
    return math.sqrt(dot(v, v))


def dome(world, digit):
    """The rounded fingertip: a cylinder of radius T/2 across the finger. Returns (end, end, radius)."""
    L, W, T = DIGITS[digit]["dp"]
    m = world[digit + "_dp"]
    return apply(m, [-W / 2, L - T / 2, 0]), apply(m, [W / 2, L - T / 2, 0]), T / 2


def stub(world, digit):
    """Distal phalanx box without its rounded tip (the tip is handled by dome())."""
    L, W, T = DIGITS[digit]["dp"]
    m = world[digit + "_dp"]
    return (apply(m, [0, (L - T) / 2, 0]), [[m[0][k], m[1][k], m[2][k]] for k in range(3)],
            [W / 2, L / 2, T / 2], math.sqrt((W / 2) ** 2 + (L / 2) ** 2 + (T / 2) ** 2))


def tip_gap(world, finger):
    a0, a1, ra = dome(world, "thumb")
    b0, b1, rb = dome(world, finger)
    return seg_dist(a0, a1, b0, b1) - ra - rb


def boxes(world, names):
    return {n: obb(world, n) for n in names}


def penetration(moving, others, base=None, skip=()):
    """Sum of squared box penetrations; `base` holds each pair's value at the rest pose, which is
    subtracted so that envelopes that already touch at rest (thumb base next to the palm) do not count."""
    pen = 0.0
    for a, A in moving.items():
        for b, B in others.items():
            if a == b or (a, b) in skip:
                continue
            d = sat_pen(A, B) - (base.get((a, b), 0.0) if base else 0.0)
            if d > 0:
                pen += d * d
    return pen


W_REST = fk(spec, {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]})
ALL = boxes(W_REST, BOXES)
BASE = {(a, b): sat_pen(ALL[a], ALL[b]) for a in BOXES for b in BOXES if a != b and sat_pen(ALL[a], ALL[b]) > 0}


def links_of(*digits):
    return [l for l in BOXES if l.split("_")[0] in digits and not (l.endswith("_mc") and not l.startswith("thumb"))]


def oppose(finger, seed=1):
    """Thumb pad to <finger> pad: returns (pose, gap_mm, normal_dot)."""
    names = ["thumb_cmc_abd", "thumb_cmc_flex", "thumb_mcp", "thumb_ip",
             finger + "_mcp_abd", finger + "_mcp_flex", finger + "_pip", finger + "_dip"]
    if finger in ("ring", "little"):
        names.append(finger + "_cmc")
    rng = random.Random(seed)
    others = [f for f in FINGERS if f != finger]
    static = boxes(W_REST, links_of(*others) + ["palm", "ring_mc", "little_mc"])     # everything that stays put
    neighbours = boxes(W_REST, links_of(*others))

    pinch = {("thumb_dp", finger + "_dp")}

    def collide(w):
        th = boxes(w, THUMB_LINKS)
        fi = boxes(w, links_of(finger))
        pen = penetration(th, static, BASE) + penetration(th, fi, BASE, pinch) + penetration(fi, neighbours, BASE)
        # the two fingertips: their straight parts must not overlap, their rounded tips may touch
        d = sat_pen(stub(w, "thumb"), stub(w, finger), 0.2)
        g = tip_gap(w, finger)
        return pen + d * d + (min(0.0, g - 0.3)) ** 2

    def cost(v):
        q = full(dict(zip(names, v)))
        w = chain_fk(q, ("thumb", finger))
        pt, nt = pad(w, "thumb")
        pf, nf = pad(w, finger)
        d = [pf[i] - pt[i] for i in range(3)]
        # pads touch face to face: thumb pad sits 1 mm off the finger pad along its normal
        # tip pinch: the two rounded fingertips 1 mm apart, pads turned towards each other
        gap = tip_gap(w, finger)
        e = (gap - 1.0) ** 2 + 2.0 * max(0.0, 0.3 + dot(nt, nf)) ** 2
        e += 40.0 * collide(w)
        e += 0.002 * sum(((x - REST[n]) / 30.0) ** 2 for n, x in zip(names, v))
        return e, gap, dot(nt, nf)

    best = None
    for _ in range(16):
        v = [rng.uniform(*LIM[n]) for n in names]
        e = cost(v)[0]
        step = 20.0
        while step > 0.1:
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
    q = full(dict(zip(names, v)))
    w = chain_fk(q, ("thumb", finger))
    pen = collide(w)
    return {n: round(x, 1) for n, x in zip(names, v)}, gap, nd, pen


def thumb_wrap(base):
    """Thumb pose for a fist: lay the thumb pad on the back of the curled index/middle middle phalanx
    without the thumb link boxes entering any finger or palm box. Returns (pose, residual, penetration)."""
    names = ["thumb_cmc_abd", "thumb_cmc_flex", "thumb_mcp", "thumb_ip"]
    w0 = fk(spec, full(base))
    fingers = boxes(w0, links_of(*FINGERS) + ["palm", "ring_mc", "little_mc"])
    best = None
    for target in ("index_mp", "middle_mp"):
        m = w0[target]
        dorsal = [m[0][2], m[1][2], m[2][2]]
        L, W, T = DIGITS[target.split("_")[0]]["mp"]
        c = apply(m, [0, L / 2, T / 2])
        goal = [c[i] + dorsal[i] * 1.0 for i in range(3)]

        def cost(v):
            w = chain_fk(full(dict(base, **dict(zip(names, v)))), ("thumb",))
            pt, nt = pad(w, "thumb")
            d = [goal[i] - pt[i] for i in range(3)]
            pen = penetration(boxes(w, THUMB_LINKS), fingers, BASE)
            return dot(d, d) + 30.0 * (1 + dot(nt, dorsal)) ** 2 + 60.0 * pen, math.sqrt(dot(d, d)), pen

        rng = random.Random(7)
        for _ in range(6):
            v = [rng.uniform(*LIM[n]) for n in names]
            e = cost(v)[0]
            step = 20.0
            while step > 0.1:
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
                best = (e, v, cost(v)[1], cost(v)[2], target)
    e, v, res, pen, target = best
    return {n: round(x, 1) for n, x in zip(names, v)}, res, pen, target


def curl(fingers, mcp=85, pip=100, dip=None):
    """Finger curl. DIP defaults to the natural ~2/3 of PIP, but it is an independent motor."""
    q = {}
    for f in fingers:
        q[f + "_mcp_flex"] = mcp
        q[f + "_pip"] = pip
        q[f + "_dip"] = round(0.67 * pip, 1) if dip is None else dip
    return q


def main():
    g = {}
    g["open"] = {}
    g["relaxed"] = dict(curl(FINGERS, 25, 35), thumb_cmc_abd=15, thumb_cmc_flex=5, thumb_mcp=15, thumb_ip=15,
                        ring_cmc=4, little_cmc=8)
    fist = dict(curl(FINGERS), ring_cmc=10, little_cmc=20)
    wrap, res, pen, on = thumb_wrap(fist)
    print("fist thumb wrap on %s: pad residual %.1f mm, box penetration %.3f  %s" % (on, res, pen, wrap))
    fist.update(wrap)
    g["fist"] = fist
    g["spread"] = {"index_mcp_abd": REST["index_mcp_abd"] - 16, "ring_mcp_abd": REST["ring_mcp_abd"] + 12,
                   "little_mcp_abd": REST["little_mcp_abd"] + 12, "thumb_cmc_flex": -22, "thumb_cmc_abd": 10}
    g["point"] = dict(fist, index_mcp_flex=0, index_pip=0, index_dip=0)
    g["peace"] = dict(fist, index_mcp_flex=0, index_pip=0, index_dip=0, middle_mcp_flex=0, middle_pip=0, middle_dip=0,
                      index_mcp_abd=REST["index_mcp_abd"] - 10, middle_mcp_abd=8)
    g["thumbs_up"] = dict(curl(FINGERS), ring_cmc=10, little_cmc=20, thumb_cmc_flex=-20, thumb_cmc_abd=0,
                          thumb_mcp=0, thumb_ip=0)
    g["hook"] = dict(curl(FINGERS, 0, 100))
    # only possible with independent DIP motors: DIP alone, and a flat "lumbrical" pinch posture
    g["dip_only"] = dict(curl(FINGERS, 0, 0, 70))
    g["tabletop"] = dict(curl(FINGERS, 80, 0, 0), thumb_cmc_abd=20)
    g["claw"] = dict(curl(FINGERS, -20, 90, 70), thumb_cmc_flex=-15, thumb_ip=60)
    g["wrist_wave_a"] = {"wrist_dev": 28}
    g["wrist_wave_b"] = {"wrist_dev": -18}
    g["wrist_flex"] = dict(g["relaxed"], wrist_flex=60)
    g["wrist_extend"] = dict(g["relaxed"], wrist_flex=-50)
    report = []
    for f in FINGERS:
        pose, gap, nd, pen = oppose(f)
        g["oppose_" + f] = pose
        report.append((f, gap, nd, pose, pen))
    for name, q in g.items():
        for j, v in q.items():
            lo, hi = LIM[j]
            assert lo - 1e-6 <= v <= hi + 1e-6, (name, j, v, LIM[j])
    sequence = ["open", "relaxed", "fist", "open", "spread", "open", "oppose_index", "open", "oppose_middle", "open",
                "oppose_ring", "open", "oppose_little", "open", "point", "peace", "thumbs_up", "hook", "open",
                "dip_only", "open", "tabletop", "claw", "open",
                "wrist_wave_a", "wrist_wave_b", "wrist_flex", "wrist_extend", "open"]
    out = {"gestures": g, "demo_sequence": sequence,
           "opposition_reach": [{"finger": f, "tip_gap_mm": round(gap, 2), "pad_normal_dot": round(nd, 3)}
                                for f, gap, nd, _, _ in report]}
    path = os.path.join(ROOT, "design", "gestures.json")
    json.dump(out, open(path, "w"), indent=1)
    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    shutil.copy(path, os.path.join(ROOT, "docs", "gestures.json"))
    shutil.copy(os.path.join(ROOT, "design", "hand_spec.json"), os.path.join(ROOT, "docs", "hand_spec.json"))
    for f, gap, nd, pose, pen in report:
        print("oppose %-7s tip gap %5.2f mm  pad normal dot %+.2f  box penetration %.3f  %s" % (f, gap, nd, pen, pose))


if __name__ == "__main__":
    main()
