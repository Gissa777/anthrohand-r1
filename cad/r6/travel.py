"""Taut-string model. Sweep coupled single axes, pairwise end stops and multi-axis samples."""

import sys, itertools, math, random
from audit import spec, routes, json, out

sys.path.insert(0, str(out.parent))
import generate as G

G.COMP.update({c["id"]: c for c in spec["components"]})
G.JOINTS.update(spec["tendon_joints"])
limits = {c["joint"]: c["limits"] for c in G.COMP.values() if c["joint"]}
rest = {c["joint"]: c["rest"] for c in G.COMP.values() if c["joint"]}


def cases():
    for j, (l, h) in limits.items():
        m = math.ceil((h - l) / 2)
        for i in range(m + 1):
            yield {j: l + (h - l) * i / m}
    for i, j in itertools.combinations(limits, 2):
        for a, b in itertools.product(limits[i], limits[j]):
            yield {i: a, j: b}
    rng = random.Random(406)
    for i in range(1200):
        yield {
            k: (rng.choice(v) if i < 600 else rng.uniform(*v))
            for k, v in limits.items()
        }


def lengths(q):
    w = G.fk(spec, q)
    return {t["name"]: G.tendon_length(spec, w, t) for t in routes["tendons"]}


zero = lengths(rest)
stats = {
    a["joint"]: dict(min_mm=11.5, max_mm=11.5, failures=0, max_turns=0)
    for a in spec["actuators"]
}
for count, pose in enumerate(cases(), 1):
    q = G.clamp_coupled(spec, rest | pose)
    ll = lengths(q)
    for a in spec["actuators"]:
        f, e = a["flexor"], a["extensor"]
        delta = ll[f] - zero[f]
        z = spec["extensor_spring"]["preload_mm"] + delta + ll[e] - zero[e]
        s = stats[a["joint"]]
        s["max_turns"] = max(
            s["max_turns"], abs(delta) / (2 * math.pi * a["drum_radius_mm"])
        )
        for side, sign in [("min", -1), ("max", 1)]:
            if z * sign > s[side + "_mm"] * sign:
                s[side + "_mm"] = z
                s[side + "_pose"] = q
        if not 0 < z < spec["extensor_spring"]["travel_mm"]:
            s["failures"] += 1
print(count, [(n, s["failures"]) for n, s in stats.items() if s["failures"]])
(out / "travel.json").write_text(json.dumps(dict(samples=count, stats=stats), indent=2))
