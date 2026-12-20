"""Local geometry checks on the generated part ops (no CAD kernel needed).

The parts are evaluated as point-membership CSG straight from cad/ops/*.json (box, cylinder, sphere, torus,
cone; boss = union, cut = subtract, in order), which is exactly how the ops build in Chudware. Checks:

  walls     every pair of bare tendon channels / sockets in a part: wall between them >= WALL_MIN
  breakout  every bare channel stays inside material (a ring just outside its bore is solid all along)
  spans     every free tendon span (between two parts) clears all material, swept over the joint range
  sweep     wrist parts (forearm mount, carpal, palm, thumb base) never overlap over the wrist range

Run:  python3 cad/check_geometry.py [--quick]
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import generate as G  # noqa: E402

WALL_MIN = 0.35   # one 0.4-nozzle line; below this two channels merge locally
STEP = 0.5


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


AX = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def axis_of(f):
    a = f.get("axis", "+z")
    return unit(AX[a] if isinstance(a, str) else a)


def tube_of(ops, i):
    """A sweep op of generate.Part.pipe as a tube: the sampled path and the profile radius."""
    f = ops[i]["feature"]
    path = ops[int(f["refs"]["path"][1:])]["feature"]
    prof = ops[int(f["refs"]["profile"][0]["sketch"][1:])]["feature"]
    ents = []
    for e in path["params"]["entities"]:
        ents.append(("line", e["p1"], e["p2"]) if e["type"] == "line" else ("arc", e["p1"], e["pm"], e["p2"]))
    pts = np.array(G.path_samples(ents, 0.25), float)
    mode = "cut" if f["params"].get("mode") == "cut" else "boss"
    return {"type": "tube", "name": f["name"], "pts": pts, "r": prof["params"]["entities"][0]["radius"],
            "mode": mode, "params": {}}


def tube_mask(f, P):
    pts, r = f["pts"], f["r"]
    m = np.zeros(len(P), bool)
    for k in range(len(pts) - 1):
        a, b = pts[k], pts[k + 1]
        ab = b - a
        L2 = ab @ ab
        if L2 < 1e-12:
            continue
        t = (P - a) @ ab / L2
        inner = (t >= (0 if k == 0 else -1e9)) & (t <= (1 if k == len(pts) - 2 else 1e9))
        tc = np.clip(t, 0, 1)
        d = P - (a + np.outer(tc, ab))
        m |= inner & (np.sum(d * d, axis=1) <= r * r)
    return m


def prim_mask(f, P):
    t, p = f["type"], f["params"]
    if t == "tube":
        return tube_mask(f, P)
    at = np.asarray(f["at"], float)
    if t == "box":
        h = np.array([p["length"], p["width"], p["height"]]) / 2
        return np.all(np.abs(P - at) <= h + 1e-9, axis=1)
    if t == "sphere":
        return np.sum((P - at) ** 2, axis=1) <= p["radius"] ** 2
    a = axis_of(f)
    d = P - at
    s = d @ a
    rad2 = np.sum(d * d, axis=1) - s * s
    if t == "cylinder":
        h = p["height"]
        if f.get("centered", True):
            lo, hi = -h / 2, h / 2
        else:
            lo, hi = 0.0, h
        return (s >= lo - 1e-9) & (s <= hi + 1e-9) & (rad2 <= p["radius"] ** 2)
    if t == "torus":
        rr = np.sqrt(np.maximum(rad2, 0)) - p["major_r"]
        return rr * rr + s * s <= p["minor_r"] ** 2
    if t == "cone":
        h = p["height"]
        k = np.clip(s / h, 0, 1)
        r = p["r1"] + (p["r2"] - p["r1"]) * k
        return (s >= 0) & (s <= h) & (rad2 <= r * r)
    raise ValueError(t)


def prim_bbox(f):
    t, p = f["type"], f["params"]
    if t == "tube":
        return f["pts"].min(axis=0) - f["r"], f["pts"].max(axis=0) + f["r"]
    at = np.asarray(f["at"], float)
    if t == "box":
        h = np.array([p["length"], p["width"], p["height"]]) / 2
        return at - h, at + h
    if t == "sphere":
        r = p["radius"]
        return at - r, at + r
    a = axis_of(f)
    if t == "cylinder":
        h, r = p["height"], p["radius"]
        c0, c1 = (at - a * h / 2, at + a * h / 2) if f.get("centered", True) else (at, at + a * h)
    elif t == "torus":
        r = p["major_r"] + p["minor_r"]
        c0, c1 = at - a * p["minor_r"], at + a * p["minor_r"]
    else:
        r = max(p["r1"], p["r2"])
        c0, c1 = at, at + a * p["height"]
    lo, hi = np.minimum(c0, c1) - r, np.maximum(c0, c1) + r
    return lo, hi


class Solid:
    def __init__(self, name):
        ops = json.load(open(os.path.join(HERE, "ops", name + ".json")))
        self.name = name
        self.feats = []
        for i, o in enumerate(ops):
            if o.get("op") != "add_feature":
                continue
            t = o["feature"]["type"]
            if t == "sweep":
                self.feats.append(tube_of(ops, i))
            elif t not in ("sketch3d", "plane", "sketch"):
                self.feats.append(o["feature"])
        self.boxes = [prim_bbox(f) for f in self.feats]
        bos = [b for f, b in zip(self.feats, self.boxes) if f.get("mode", "boss") == "boss"]
        self.lo = np.min([b[0] for b in bos], axis=0)
        self.hi = np.max([b[1] for b in bos], axis=0)

    def inside(self, P):
        P = np.asarray(P, float)
        m = np.zeros(len(P), bool)
        if not len(P):
            return m
        near = np.all((P >= self.lo - 1e-6) & (P <= self.hi + 1e-6), axis=1)
        if not near.any():
            return m
        Q = P[near]
        mm = np.zeros(len(Q), bool)
        for f, (lo, hi) in zip(self.feats, self.boxes):
            sel = np.all((Q >= lo - 1e-6) & (Q <= hi + 1e-6), axis=1)
            if not sel.any():
                continue
            pm = np.zeros(len(Q), bool)
            pm[sel] = prim_mask(f, Q[sel])
            if f.get("mode", "boss") == "boss":
                mm |= pm
            else:
                mm &= ~pm
        m[near] = mm
        return m

    def feats_at(self, p):
        p = np.asarray([p], float)
        return [f for f, (lo, hi) in zip(self.feats, self.boxes)
                if f.get("mode", "boss") == "boss" and np.all((p[0] >= lo - 1e-6) & (p[0] <= hi + 1e-6))
                and prim_mask(f, p)[0]]

    def cloud(self, step=STEP):
        xs = [np.arange(self.lo[i], self.hi[i] + step, step) for i in range(3)]
        g = np.stack(np.meshgrid(*xs, indexing="ij"), -1).reshape(-1, 3)
        out = []
        for k in range(0, len(g), 400000):
            c = g[k:k + 400000]
            out.append(c[self.inside(c)])
        return np.concatenate(out)


def M(m):
    return np.asarray(m, float)


def xform(m, P):
    m = M(m)
    return P @ m[:3, :3].T + m[:3, 3]


def inv(m):
    m = M(m)
    r = m[:3, :3].T
    o = np.eye(4)
    o[:3, :3] = r
    o[:3, 3] = -r @ m[:3, 3]
    return o


# ----------------------------------------------------------------- checks
def seg_seg(p1, q1, p2, q2):
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0:
        t, s = 0.0, np.clip(-c / a, 0, 1)
    elif t > 1:
        t, s = 1.0, np.clip((b - c) / a, 0, 1)
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def tendon_key(label):
    for pre in ("Ch_", "Sock_", "Stop_"):
        if label.startswith(pre):
            k = label[len(pre):]
            if pre == "Ch_":
                k = k.rsplit("_", 1)[0]
            return k.replace("Cmc_", "")
    return None


def check_walls(channels, parts=("palm", "carpal", "forearm_mount")):
    out = {}
    for part in parts:
        segs = [(tendon_key(c["label"]), np.array(c["p0"]), np.array(c["p1"]), c["r"], c["label"])
                for c in channels.get(part, []) if tendon_key(c["label"])]
        worst = []
        for i in range(len(segs)):
            for j in range(i + 1, len(segs)):
                ki, a0, a1, ra, la = segs[i]
                kj, b0, b1, rb, lb = segs[j]
                if ki == kj:
                    continue
                w = seg_seg(a0, a1, b0, b1) - ra - rb
                if w < WALL_MIN:
                    worst.append((round(w, 2), la, lb))
        worst.sort()
        out[part] = {"n_thin": len(worst), "worst": worst[:12]}
    return out


def check_breakout(channels, solids, parts=("palm", "carpal", "forearm_mount"), end_skip=1.2):
    """Every bare channel stays inside material: a ring 0.35 mm outside its bore must be solid. The first
    and last end_skip mm of a line (its entry at a part face) are skipped; an open run that reaches the
    end of the line is reported as an exit (the line leaving the part toward the next one), not a breakout."""
    out = {}
    for part in parts:
        S = solids[part]
        lines = {}
        for c in channels.get(part, []):
            if c["label"].startswith("Ch_") and tendon_key(c["label"]):
                lines.setdefault(c["label"][3:].rsplit("_", 1)[0], []).append(c)
        bad, exits = [], []
        for key, segs in sorted(lines.items()):
            samples = []
            s0 = 0.0
            for c in segs:
                p0, p1 = np.array(c["p0"]), np.array(c["p1"])
                L = np.linalg.norm(p1 - p0)
                if L < 1e-6:
                    continue
                u = (p1 - p0) / L
                a = np.cross(u, [0, 0, 1] if abs(u[2]) < 0.9 else [1, 0, 0])
                a /= np.linalg.norm(a)
                b = np.cross(u, a)
                ring = np.array([a * math.cos(k * math.pi / 6) + b * math.sin(k * math.pi / 6) for k in range(12)])
                for t in np.arange(0.0, L, 0.5):
                    samples.append((s0 + t, p0 + u * t, ring, c["r"], c["label"]))
                s0 += L
            if not samples:
                continue
            P = np.concatenate([q + (r + 0.35) * ring for _, q, ring, r, _ in samples])
            ins = S.inside(P).reshape(len(samples), 12)
            openf = 1 - ins.mean(axis=1)
            sv = np.array([x[0] for x in samples])
            mid = (sv > end_skip) & (sv < s0 - end_skip)
            # trailing open run (line leaving the part)
            k = len(samples) - 1
            while k >= 0 and openf[k] > 0.25:
                k -= 1
            trail = s0 - sv[k + 1] if k + 1 < len(samples) else 0.0
            if trail > 0.6:
                exits.append((round(float(trail), 1), key))
            core = mid & (np.arange(len(samples)) <= k)
            if core.any() and openf[core].max() > 0.01:
                kk = int(np.argmax(np.where(core, openf, 0)))
                bad.append((round(float(openf[kk]), 3), samples[kk][4], [round(float(v), 1) for v in samples[kk][1]]))
        bad.sort(key=lambda x: -x[0])
        exits.sort(reverse=True)
        out[part] = {"n_open": len(bad), "worst": bad[:15], "exits_mm": exits[:10]}
    return out


def poses(spec, joints, n=7):
    lim = {c["joint"]: c["limits"] for c in spec["components"] if c["joint"]}
    rest = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
    grids = [np.linspace(lim[j][0], lim[j][1], n) for j in joints]
    out = []
    for vals in np.stack(np.meshgrid(*grids, indexing="ij"), -1).reshape(-1, len(joints)):
        q = dict(rest)
        q.update({j: float(v) for j, v in zip(joints, vals)})
        out.append(q)
    return out


def check_sweep(spec, solids, pairs, joints, n=9):
    res = {}
    clouds = {}
    for a, b in pairs:
        pa, pb = COMPPART[a], COMPPART[b]
        if pa not in clouds:
            clouds[pa] = solids[pa].cloud(0.6)
        worst = (0, None)
        for q in poses(spec, joints, n):
            w = G.fk(spec, q)
            P = xform(inv(w[b]) @ M(w[a]), clouds[pa])
            k = int(solids[pb].inside(P).sum())
            if k > worst[0]:
                worst = (k, {j: round(q[j], 1) for j in joints})
        res["%s~%s" % (a, b)] = {"overlap_points": worst[0], "at": worst[1],
                                 "approx_mm3": round(worst[0] * 0.6 ** 3, 2)}
    return res


def check_spans(spec, solids, tendons, joints, n=5):
    """Free spans between parts: sample the straight span and test against every wrist-area solid."""
    comps = list(COMPPART)
    bad = {}
    qs = poses(spec, joints, n)
    for t in tendons:
        for ch in t.get("chains") or [t["points"]]:
            for i in range(len(ch) - 1):
                ca, pa_ = ch[i]
                cb, pb_ = ch[i + 1]
                if ca == cb or ca not in COMPPART or cb not in COMPPART:
                    continue
                jj = G.JOINTS.get(G.COMP[cb]["joint"]) if G.COMP[cb]["joint"] else None
                for q in qs:
                    w = G.fk(spec, q)
                    A = xform(w[ca], np.array([pa_]))[0]
                    B = xform(w[cb], np.array([pb_]))[0]
                    if jj is not None:
                        J = M(G.joint_frame(w, cb))
                        lb = xform(inv(J), np.array([B]))[0]
                        rc = math.hypot(lb[1], lb[0] if jj.get("plane") == "yx" else lb[2])
                        if abs(rc - jj["h"]) < 0.05:
                            continue                       # wraps the pulley: not a straight span
                    L = np.linalg.norm(B - A)
                    if L < 1.8:
                        continue
                    if L < 3.2:
                        continue
                    ts = np.linspace(1.5 / L, 1 - 1.5 / L, max(3, int(L / 0.4)))
                    P = A + np.outer(ts, B - A)
                    for c in comps:
                        Pl = xform(inv(w[c]), P)
                        ins = solids[COMPPART[c]].inside(Pl)
                        k = int(ins.sum())
                        if k:
                            key = (t["name"], ca, cb, c)
                            if k > bad.get(key, (0,))[0]:
                                feats = sorted({f.get("name", "?") for f in solids[COMPPART[c]].feats_at(Pl[ins][0])})
                                bad[key] = (k, {j: round(q[j], 1) for j in joints},
                                            [round(float(v), 1) for v in Pl[ins][0]], feats)
    return [{"tendon": k[0], "span": "%s->%s" % (k[1], k[2]), "hits": k[3], "points": v[0], "at": v[1],
             "where": v[2], "features": v[3]}
            for k, v in sorted(bad.items(), key=lambda kv: -kv[1][0])]


COMPPART = {"forearm": "forearm_mount", "carpal": "carpal", "palm": "palm", "thumb_base": "thumb_base"}


def main():
    quick = "--quick" in sys.argv
    G.main.__globals__["print"] = lambda *a, **k: None
    G.main()
    del G.main.__globals__["print"]
    spec = json.load(open(os.path.join(ROOT, "design", "hand_spec.json")))
    routes = json.load(open(os.path.join(HERE, "routes.json")))
    solids = {p: Solid(p) for p in set(COMPPART.values())}
    report = {}
    report["walls"] = check_walls(routes["channels"])
    report["breakout"] = check_breakout(routes["channels"], solids)
    wj = ["wrist_dev", "wrist_flex"]
    report["sweep"] = check_sweep(spec, solids, [("carpal", "forearm"), ("palm", "carpal"), ("thumb_base", "carpal"),
                                                 ("palm", "forearm"), ("thumb_base", "forearm")], wj,
                                  n=5 if quick else 9)
    report["sweep_thumb"] = check_sweep(spec, solids, [("thumb_base", "palm")], ["thumb_cmc_flex", "thumb_cmc_abd"],
                                        n=5 if quick else 9)
    report["spans"] = check_spans(spec, solids, routes["tendons"], wj, n=3 if quick else 5)
    with open(os.path.join(HERE, "geometry_check.json"), "w") as f:
        json.dump(report, f, indent=1)
    for k, v in report.items():
        print("==", k)
        if isinstance(v, dict):
            for kk, vv in v.items():
                print("  ", kk, vv)
        else:
            print("   %d spans through material" % len(v))
            for e in v[:20]:
                print("   ", e)


if __name__ == "__main__":
    main()
