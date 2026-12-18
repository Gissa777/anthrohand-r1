#!/usr/bin/env python3
"""Write the world pose of every component for a named gesture (for CAD interference checks).

    python tools/pose_export.py fist relaxed oppose_index   ->  cad/poses/<gesture>.json
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "cad"))
from generate import fk, axis_angle, r3  # noqa: E402

spec = json.load(open(os.path.join(ROOT, "design", "hand_spec.json")))
gestures = json.load(open(os.path.join(ROOT, "design", "gestures.json")))["gestures"]
gestures.update(json.load(open(os.path.join(ROOT, "design", "check_poses.json"))))   # joint-limit corner cases
rest = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
os.makedirs(os.path.join(ROOT, "cad", "poses"), exist_ok=True)
for name in sys.argv[1:]:
    q = dict(rest)
    q.update(gestures[name])
    world = fk(spec, q)
    out = {}
    for c in spec["components"]:
        m = world[c["id"]]
        ax, ang = axis_angle(m)
        out[c["id"]] = {"part": c["part"], "at": r3([m[0][3], m[1][3], m[2][3]]), "rotate": r3(ax, 6),
                        "angle": round(ang, 4)}
    json.dump(out, open(os.path.join(ROOT, "cad", "poses", name + ".json"), "w"), indent=1)
    print(name, len(out), "components")
