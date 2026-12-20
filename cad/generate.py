#!/usr/bin/env python3
"""ANTHROHAND-R1, revision 3 ("production prototype"): single source of truth.

Emits, from one parameter table:
  design/hand_spec.json   kinematic tree, limits, 24 actuators with tendon moment arms computed from
                          the routed tendon geometry
  cad/ops/<part>.json     Chudware add_features op batches (one per unique part)
  cad/rest_pose.json      world pose of every component at the neutral pose
  cad/routes.json         every tendon and sheath as a polyline (component-local points), with the
                          per-part channel list, used by cad/build_routes.py and tools/route_check.py
  cad/assembly.json       assembly sequence: steps, hardware, insertion directions (for the
                          assembly animation and the build instructions)
Pure standard library. Units: mm, degrees. Left hand (mirror for a right hand).
Palm frame: +X radial (thumb side), +Y distal (toward fingertips), +Z dorsal; origin = wrist centre.

Revision 3 changes, in one line each:
  * every joint runs on ball bearings (682ZZ 2x5x2.3 in the hand, 683ZZ 3x7x3 at the wrist), pins are
    pressed into the inner member and turn in the bearings;
  * every tendon runs in an enclosed channel inside each link, crosses each joint on a defined path,
    and reaches the forearm in its own PTFE Bowden sheath, routed through tunnels in the palm;
  * 24 brushed N20 gearmotors with hall encoders replace the 24 smart servos (cost);
  * split capstan drums with a clamp screw set each tendon pair's pretension; extensor sheaths end
    on a compression spring (series-elastic extensor) that absorbs path-length mismatch;
  * the forearm carries the motor deck, sheath stops and the HandCtl controller PCB.
"""
import json
import math
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ----------------------------------------------------------------- vector maths
def norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]

def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

def dot(a, b):
    return sum(x * y for x, y in zip(a, b))

def add(a, b, s=1.0):
    return [x + s * y for x, y in zip(a, b)]

def sub(a, b):
    return [x - y for x, y in zip(a, b)]

def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))

def trim_end(pts, length):
    """The polyline pts shortened by `length` along its own path at the far end (dropping any
    points it passes), so the last segment keeps the path's direction."""
    pts = [list(p) for p in pts]
    while len(pts) > 2 and dist(pts[-2], pts[-1]) <= length:
        length -= dist(pts[-2], pts[-1])
        pts.pop()
    d = dist(pts[-2], pts[-1])
    if length >= d:
        raise ValueError("trim_end: path shorter than the trim")
    return pts[:-1] + [add(pts[-1], sub(pts[-2], pts[-1]), length / d)]

def ident():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]

def mmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def rot_axis(axis, deg):
    x, y, z = norm(axis)
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    C = 1 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0],
            [0, 0, 0, 1]]

def trans(p):
    m = ident()
    for i in range(3):
        m[i][3] = p[i]
    return m

def frame(xa, ya, za, p):
    return [[xa[0], ya[0], za[0], p[0]], [xa[1], ya[1], za[1], p[1]],
            [xa[2], ya[2], za[2], p[2]], [0, 0, 0, 1]]

def apply(m, p):
    return [m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3)]

def inv_rigid(m):
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [[r[0][0], r[0][1], r[0][2], t[0]], [r[1][0], r[1][1], r[1][2], t[1]],
            [r[2][0], r[2][1], r[2][2], t[2]], [0, 0, 0, 1]]

def axis_angle(m):
    """Rotation part of a 4x4 -> (axis, degrees)."""
    tr = m[0][0] + m[1][1] + m[2][2]
    ang = math.acos(max(-1.0, min(1.0, (tr - 1) / 2)))
    if ang < 1e-9:
        return [0, 0, 1], 0.0
    if abs(ang - math.pi) < 1e-6:
        xx = math.sqrt(max(0, (m[0][0] + 1) / 2))
        yy = math.sqrt(max(0, (m[1][1] + 1) / 2))
        zz = math.sqrt(max(0, (m[2][2] + 1) / 2))
        if m[0][1] < 0 and xx > 1e-6 and yy > 1e-6:
            yy = -yy
        if m[0][2] < 0 and xx > 1e-6 and zz > 1e-6:
            zz = -zz
        return [xx, yy, zz], 180.0
    s = 2 * math.sin(ang)
    return [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s], math.degrees(ang)

def r3(v, n=4):
    return [round(c, n) + 0.0 for c in v]

# ------------------------------------------------------------------ parameters
# Bone lengths: mean adult values after Buryanov & Kotiuk (2010), "Proportions of
# hand segments", Int. J. Morphol. 28(3):755-758, rounded to 0.5 mm.
# W/T are the link envelope width / dorsal-palmar thickness.
DIGITS = {
    "thumb":  {"mc": (46.0, 15.5, 13.0), "pp": (32.0, 16.0, 13.0), "dp": (22.0, 15.0, 11.0)},
    "index":  {"pp": (40.0, 16.0, 13.0), "mp": (22.5, 14.5, 11.5), "dp": (16.0, 13.5, 10.0)},
    "middle": {"pp": (44.5, 16.5, 13.5), "mp": (26.5, 15.0, 12.0), "dp": (17.5, 14.0, 10.5)},
    "ring":   {"pp": (41.5, 15.5, 12.5), "mp": (26.0, 14.0, 11.0), "dp": (17.5, 13.0, 10.0)},
    "little": {"pp": (33.0, 13.5, 11.0), "mp": (18.0, 12.5, 10.0), "dp": (16.0, 11.5, 9.0)},
}
FINGERS = ("index", "middle", "ring", "little")
MCP = {"index": (27.0, 94.0), "middle": (7.0, 96.0), "ring": (-12.0, 88.0), "little": (-30.0, 80.0)}
MC_BASE = {"index": (18.0, 27.0), "middle": (4.0, 31.0)}          # rigid, part of the palm
CMC_HINGE = {"ring": (-8.5, 34.0), "little": (-21.5, 34.0)}        # mobile 4th / 5th CMC
REST_YAW = {"index": -4.0, "middle": 0.0, "ring": 4.0, "little": 8.0}
P_CMC = (36.0, 18.0, -10.0)
THUMB_Y = norm([0.55, 0.70, -0.46])
THUMB_Z_HINT = [0.85, -0.25, 0.40]

LIMITS = {  # degrees; flexion positive
    "wrist_dev": (-20, 30), "wrist_flex": (-70, 80),
    "mcp_abd": (-20, 20), "mcp_flex": (-30, 90), "pip": (0, 105), "dip": (-5, 80),
    "ring_cmc": (0, 15), "little_cmc": (0, 25),
    "thumb_cmc_abd": (-20, 50), "thumb_cmc_flex": (-25, 50), "thumb_mcp": (0, 60), "thumb_ip": (-15, 80),
}

# --- bearings, pins, fits (FDM: holes print ~0.1-0.2 mm small; tune with cad/ops/fit_coupon.json)
BRG = {"name": "682ZZ", "d": 2.0, "D": 5.0, "B": 2.3}      # hand joints
BRGW = {"name": "683ZZ", "d": 3.0, "D": 7.0, "B": 3.0}     # wrist
BRG_FIT = 0.10        # pocket diameter over bearing OD (light press in PETG/PLA+)
POCKET_EXTRA = 0.05   # pocket depth over bearing width
PRESS = 0.05          # pin bore radius under nominal in the member the pin is pressed into (ream to fit)
SKIN = 0.15           # pin clearance (radius) through a bearing pocket's outer skin
RACE_BOSS = (1.45, 0.2)   # (radius, height) of the bosses that bear on a bearing's inner race only

# Universal joints (cross): half cube c, gap g, ear/lug thickness te, ear radius rm, pin radius
UJ = {"c": 3.7, "g": 0.3, "te": 3.0, "rm": 3.8, "pin": 1.0, "brg": BRG}
PIN = 1.0             # 2 mm dowel pins in every hand hinge
TONGUE = 6.4          # hinge tongue width (two tendon grooves + walls)
SLOT_CLEAR = 0.5      # slot = tongue + 0.5; the race bosses take up all but 0.05 a side
ABD_ANCHOR = (2.2, 2.3)   # abduction tendon holes through the cross: (x, z) in the cross frame

# --- tendons, sheaths (PowerPro-class braided UHMWPE 0.41 mm in PTFE 1 x 2 mm tube)
LINE_R = 0.2          # tendon radius for routing/clearance
CH_R = 0.6            # tendon channel radius (1.2 mm prints ~1.0-1.1 in FDM; ream with a 1.0 drill)
SH_R = 1.0            # sheath outer radius (2 mm PTFE)
GUIDE_R = CH_R + 0.1  # head guide bore: a channel tube ends inside it without its wall running tangent
SH_CH_R = 1.2         # sheath channel radius (2.4 mm)
SH_BOSS_R = 2.1       # tunnel wall around a sheath channel
POCKET_R = 1.1        # crimp-sleeve pocket radius at each tendon anchor
SHEATH_PITCH = 3.4    # centre spacing of sheath channels
# sideways shift of a metacarpal's sheath entry rows: ring and little sit 13 mm apart and their rows reach
# toward each other at the same height, so part them (4.5 mm between neighbouring tunnel centres, 4.2 needed)
ROW_SHIFT = {"ring": 0.4, "little": -0.4}
GUIDE_PITCH = 2.4     # centre spacing of tendon channels inside a link
H_PASS = 2.4          # moment arm of tendons passing through a hinge to the next joint (small = little coupling)

# --- drive
DRUM_R = 4.0          # capstan pitch radius (tendon centre)
MOTOR = {"name": "Waveshare DCGM-N20-12V-EN-200RPM", "w": 12.0, "h": 10.0, "len": 34.5,
         "shaft_r": 1.5, "shaft_len": 9.5, "boss_r": 2.0, "screw_dx": 4.5}
COUNTS_PER_REV = 4200     # 7 PPR x 150 x 4 (verify on the first motor received)


def uj_derived(u):
    fo = u["c"] + u["g"]
    fo2 = fo + u["te"]
    ear_reach = math.hypot(u["rm"], fo2)
    a = math.ceil((ear_reach + 0.4) * 10) / 10
    face = math.ceil((math.hypot(fo2, u["c"]) + 0.5) * 10) / 10
    return fo, fo2, a, face


def neck_hw(u, yaw_deg, clear=0.35, cap=None):
    fo = u["c"] + u["g"]
    a = math.radians(abs(yaw_deg))
    hw = (fo - clear - u["c"] * math.tan(a)) * math.cos(a)
    return min(hw, cap) if cap else hw


def finger_neck(d):
    yaw = max(abs(LIMITS["mcp_abd"][0] + REST_YAW[d]), abs(LIMITS["mcp_abd"][1] + REST_YAW[d]))
    a = math.radians(yaw)
    aw = UJ["rm"] - 0.4
    nk = (UJ["c"] + 0.35 + aw * math.sin(a)) / math.cos(a)
    return {"Palmar": (round(neck_hw(UJ, yaw, cap=1.7), 2), round(max(5.6, nk + 0.05), 2))}


def hinge(bp, bd, fmax, ext):
    """Tongue-in-clevis hinge: child shoulder offset a, parent slot depth s."""
    a = bp + 0.5
    for th in (fmax, ext):
        if th > 47:
            t = math.radians(th)
            a = max(a, (bp + 0.3 - bd * math.cos(t)) / math.sin(t))
    a = math.ceil(a * 10) / 10
    worst = bd
    for deg10 in range(int(-ext * 10), int(fmax * 10) + 1, 5):
        t = math.radians(deg10 / 10)
        ct, st = math.cos(t), math.sin(t)
        for iy in range(0, 41):
            y = a * iy / 40
            for z in (-bd, bd):
                yp, zp = y * ct + z * st, -y * st + z * ct
                if abs(zp) <= bp + 0.3:
                    worst = max(worst, -yp)
    return a, math.ceil((worst + 0.6) * 10) / 10


def clevis_width(w):
    """Clevis ears must hold a bearing pocket plus a 0.6 mm skin each side."""
    return max(w, TONGUE + SLOT_CLEAR + 2 * (BRG["B"] + POCKET_EXTRA + 0.6))


def compact(obj):
    import re
    return re.sub(r"(?<=[\[:,])(-?\d+)\.0(?=[,\]}])", r"\1", json.dumps(obj, separators=(",", ":")))

# ------------------------------------------------------------------ op builder
AX_VEC = {"+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1]}


class Part:
    def __init__(self, name):
        self.name, self.ops = name, []
        self.hw = []          # hardware seated in this part: {"part", "label", "at", "axis", "dist"}

    def place(self, hw, label, at, axis, dist=8.0, move=None):
        """Record a hardware item (bearing, pin, motor...) seated in this part, at `at` with its mesh +z
        along `axis`; it is installed by moving along `move` (default +axis; dist = exploded travel)."""
        ax = AX_VEC[axis] if isinstance(axis, str) else norm(axis)
        mv = ax if move is None else (AX_VEC[move] if isinstance(move, str) else norm(move))
        self.hw.append({"part": hw, "label": label, "at": r3(at), "axis": r3(ax, 6), "move": r3(mv, 6),
                        "dist": dist})

    def _f(self, typ, label, params, at, axis=None, mode="boss", centered=True):
        f = {"type": typ, "name": label, "params": params, "at": r3(at)}
        if mode != "boss":
            f["mode"] = mode
        if axis is not None and axis != "+z":
            f["axis"] = axis if isinstance(axis, str) else r3(axis, 6)
        if not centered:
            f["centered"] = False
        self.ops.append({"op": "add_feature", "feature": f})

    def box(self, label, x, y, z, mode="boss"):
        self._f("box", label, {"length": round(x[1] - x[0], 4), "width": round(y[1] - y[0], 4),
                               "height": round(z[1] - z[0], 4)},
                [(x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2], mode=mode)

    def cyl(self, label, c, axis, r, h, mode="boss"):
        self._f("cylinder", label, {"radius": round(r, 4), "height": round(h, 4)}, c, axis, mode)

    def sphere(self, label, c, r, mode="boss"):
        self._f("sphere", label, {"radius": round(r, 4)}, c, None, mode)

    def torus(self, label, c, axis, R, r, mode="boss"):
        self._f("torus", label, {"major_r": round(R, 4), "minor_r": round(r, 4)}, c, axis, mode)

    def cone(self, label, p0, p1, r0, r1, mode="boss"):
        d = sub(p1, p0)
        h = math.sqrt(dot(d, d))
        self._f("cone", label, {"r1": round(r0, 4), "r2": round(r1, 4), "height": round(h, 4)}, p0, norm(d), mode,
                centered=False)

    def bone(self, label, p0, p1, r_end, r_waist):
        mid = [(a + b) / 2 for a, b in zip(p0, p1)]
        over = add(mid, norm(sub(p1, p0)), 0.2)
        under = add(mid, norm(sub(p1, p0)), -0.2)
        self.cone(label + "Prox", p0, over, r_end, r_waist)
        self.cone(label + "Dist", p1, under, r_end, r_waist)

    def rod(self, label, p0, p1, r, mode="boss", ext=0.0):
        """Cylinder from p0 to p1 (optionally extended by ext at both ends)."""
        d = sub(p1, p0)
        h = math.sqrt(dot(d, d))
        u = [c / h for c in d]
        self._f("cylinder", label, {"radius": round(r, 4), "height": round(h + 2 * ext, 4)},
                add(p0, u, -ext), u, mode, centered=False)

    def pipe(self, label, ents, r, mode="boss"):
        """Circle of radius r swept along a 3D path of lines and tangent arcs (smooth_path entities):
        a sketch3d path, a datum plane square to the path at its start, the circle on it, the sweep.
        Refs name earlier ops as "@<name>"; dump() turns them into batch indices."""
        es = []
        for i, e in enumerate(ents):
            if e[0] == "line":
                es.append({"id": "e%d" % (i + 1), "type": "line", "construction": False, "p1": e[1], "p2": e[2]})
            else:
                es.append({"id": "e%d" % (i + 1), "type": "arc", "construction": False, "p1": e[1], "pm": e[2],
                           "p2": e[3]})
        t0 = r3(norm(sub(ents[0][2], ents[0][1])), 6)
        self.ops.append({"op": "add_feature", "feature": {"type": "sketch3d", "name": label + "_Path",
                                                          "params": {"entities": es, "constraints": []}}})
        self.ops.append({"op": "add_feature", "feature": {"type": "plane", "name": label + "_Plane",
                         "params": {"method": "point_normal", "origin": list(ents[0][1]), "normal": t0}}})
        self.ops.append({"op": "add_feature", "feature": {"type": "sketch", "name": label + "_Profile",
                         "params": {"entities": [{"id": "e1", "type": "circle", "construction": False,
                                                  "center": [0.0, 0.0], "radius": round(r, 4)}],
                                    "constraints": []},
                         "refs": {"plane": "@" + label + "_Plane"}}})
        self.ops.append({"op": "add_feature", "feature": {"type": "sweep", "name": label,
                         "params": {"mode": mode, "merge": True},
                         "refs": {"profile": [{"kind": "region", "sketch": "@" + label + "_Profile"}],
                                  "path": "@" + label + "_Path"}}})

    # --- bearing seats -----------------------------------------------------------
    def bearing_pocket(self, label, face_c, outward, brg):
        """Pocket for a bearing whose inner face is flush with face_c, opening toward the joint;
        the pocket runs `outward` (unit vector) into the material."""
        depth = brg["B"] + POCKET_EXTRA
        self.cyl(label, add(face_c, outward, depth / 2 - 0.001), outward, brg["D"] / 2 + BRG_FIT / 2, depth, "cut")
        self.place("hw_bearing_" + brg["name"].lower(), label, add(face_c, outward, brg["B"] / 2), outward)

    # --- reusable joint halves -------------------------------------------------
    def fork_child(self, u):
        """Proximal fork that straddles a cross; flexion axis = local X at the origin."""
        fo, fo2, a, _ = uj_derived(u)
        c = u["c"]
        self.box("LugBar", (-fo2, fo2), (0, a + 0.5), (-c, c))
        self.cyl("LugRound", (0, 0, 0), "+x", c, 2 * fo2)
        return a

    def fork_child_cut(self, u, t_body):
        fo, fo2, a, _ = uj_derived(u)
        self.box("ForkGap", (-fo, fo), (-u["c"] - 1.5, a), (-t_body, t_body), "cut")
        self.cyl("FlexPinSkin", (0, 0, 0), "+x", u["pin"] + SKIN, 2 * fo2 + 2, "cut")
        for s, tag in ((-1, "L"), (1, "R")):
            self.bearing_pocket("FlexBearing" + tag, (s * fo, 0, 0), [s, 0, 0], u["brg"])
        return a

    def fork_parent(self, u, mx, my, hb=7.0, eyelets=None, neck=None):
        """Distal head with top/bottom ears for a cross; abduction axis = Z through (mx,my).
        eyelets = (z_palmar, z_dorsal) of the tendon guides, or None."""
        fo, fo2, _, face = uj_derived(u)
        aw = u["rm"] - 0.4
        self.box("HeadBlock", (mx - fo2, mx + fo2), (my - face - hb, my - face), (-fo2, fo2))
        for s, tag in ((1, "Dorsal"), (-1, "Palmar")):
            z = (fo, fo2) if s > 0 else (-fo2, -fo)
            hw, nk = (neck or {}).get(tag, (aw, 0.0))
            if nk >= face:
                self.box("Arm" + tag, (mx - hw, mx + hw), (my - face - 0.2, my), z)
            elif nk > 0:
                self.box("Arm" + tag, (mx - aw, mx + aw), (my - face - 0.2, my - nk), z)
                self.box("ArmNeck" + tag, (mx - hw, mx + hw), (my - nk - 0.2, my), z)
            else:
                self.box("Arm" + tag, (mx - aw, mx + aw), (my - face - 0.2, my), z)
            self.cyl("Ear" + tag, (mx, my, s * (fo + fo2) / 2), "+z", u["rm"], u["te"])
        if eyelets:
            zp, zd = eyelets
            self.box("FlexorEyelet", (mx - 5.2, mx + 5.2), (my - face - hb, my - face - 2.5),
                     (zp - 1.5, -fo2 + 0.2))
            self.box("ExtensorEyelet", (mx - 5.2, mx + 5.2), (my - face - hb, my - face - 2.5),
                     (fo2 - 0.2, zd + 1.5))

    def fork_parent_cut(self, u, mx, my):
        fo, fo2, _, face = uj_derived(u)
        self.cyl("AbdPinSkin", (mx, my, 0), "+z", u["pin"] + SKIN, 2 * fo2 + 2, "cut")
        for s, tag in ((1, "Dorsal"), (-1, "Palmar")):
            self.bearing_pocket("AbdBearing" + tag, (mx, my, s * fo), [0, 0, s], u["brg"])

    def tongue(self, b, a):
        self.box("TongueNeck", (-TONGUE / 2, TONGUE / 2), (0, a + 0.5), (-b, b))
        self.cyl("TongueRound", (0, 0, 0), "+x", b, TONGUE)
        r, h = RACE_BOSS
        for s in (-1, 1):
            self.cyl("RaceBoss%s" % ("L" if s < 0 else "R"), (s * (TONGUE / 2 + h / 2 - 0.001), 0, 0), "+x", r, h)

    def tongue_cut(self, b, h, d_c, own_x, pass_x=None, half_w=TONGUE / 2, h_pass=None):
        """Knuckle of a hinge child. Each tendon plane gets a ring groove whose inner wall (radius h - line
        radius) is the pulley the tendons wrap; it is open to the surface on the dorsal/back side and runs
        as an enclosed tunnel through the tongue neck at the front.
        own_x: plane of this joint's tendon loop. The loop wraps the front half of the hub (flexor half from
        the bottom, extensor half from the top) and is locked by a crimp sleeve in a pocket at the front
        (child angle 0), which opens to the tongue's side face for assembly.
        pass_x: plane of the tendons passing on to the next joint: the extensor wraps the hub, the flexor
        crosses as a chord through a palmar relief slot."""
        inner, outer = h - LINE_R, b + 0.15
        R, r = (inner + outer) / 2, (outer - inner) / 2
        self.torus("OwnGroove", (own_x, 0, 0), "+x", R, r, "cut")
        if pass_x is not None:
            # slot through the knuckle in the pass-through plane, then the small hub the extensor wraps
            sw = 2 * CH_R + 0.1
            self.cyl("PassSlot", (pass_x, 0, 0), "+x", b + 0.15, sw, "cut")
            self.cyl("PassHub", (pass_x, 0, 0), "+x", h_pass - LINE_R, sw + 0.02)
            self.box("PassFlexorRelief", (pass_x - sw / 2, pass_x + sw / 2), (-b - 1, d_c),
                     (-b - 1, -(h_pass - 0.6)), "cut")
        side = -1 if own_x < 0 or (own_x == 0) else 1
        x_face = side * (half_w + 0.6)
        self.box("LoopCrimpPocket", tuple(sorted((own_x, x_face))), (h - 1.15, h + 1.15), (-1.6, 1.6), "cut")
        self.cyl("TonguePinBore", (0, 0, 0), "+x", PIN - PRESS, 2 * half_w + 2, "cut")
        self.place("hw_pin_2x12", "TonguePin", (0, 0, 0), "+x", 16.0)

    def clevis(self, px, py, w, b):
        self.cyl("ClevisEars", (px, py, 0), "+x", b, w)

    def clevis_cut(self, px, py, w, b, s):
        half = (TONGUE + SLOT_CLEAR) / 2
        self.box("ClevisSlot", (px - half, px + half), (py - s, py + b + 1), (-b - 3, b + 3), "cut")
        self.cyl("HingePinSkin", (px, py, 0), "+x", PIN + SKIN, w + 2, "cut")
        for sx, tag in ((-1, "L"), (1, "R")):
            self.bearing_pocket("HingeBearing" + tag, (px + sx * half, py, 0), [sx, 0, 0], BRG)

    def dump(self):
        os.makedirs(os.path.join(ROOT, "cad", "ops"), exist_ok=True)
        self.ops, self.pruned = prune_buried(self.ops)
        for o in self.ops:          # a boss that only touches the body stays as a no-op instead of failing
            f = o.get("feature")
            if f and f["type"] in ("box", "cylinder", "sphere", "cone", "torus") and f.get("mode", "boss") != "cut":
                f["redundant"] = "keep"
        idx = {}
        for i, o in enumerate(self.ops):
            n = o.get("feature", {}).get("name")
            if n and n.endswith(("_Path", "_Plane", "_Profile")):
                assert n not in idx, "duplicate ref target " + n
                idx[n] = "$%d" % i

        def res(x):
            if isinstance(x, dict):
                return {k: res(v) for k, v in x.items()}
            if isinstance(x, list):
                return [res(v) for v in x]
            if isinstance(x, str) and x.startswith("@"):
                return idx[x[1:]]
            return x
        self.ops = [res(o) for o in self.ops]
        with open(os.path.join(ROOT, "cad", "ops", self.name + ".json"), "w") as f:
            f.write(compact(self.ops))


# ------------------------------------------------------------------ buried bosses
# A boss that lies wholly inside material laid down before it (and in no earlier cut) adds nothing to the
# part. Chudware refuses such a boss, and with it missing, later bosses that only touched it start
# detached bodies, so the recipe leaves them out. Removing them does not change the part.
INSET = 0.02           # a sample counts as inside a primitive only this far inside its surface


def _ax(f):
    a = f.get("axis", "+z")
    return AX_VEC[a] if isinstance(a, str) else norm(a)


def _inside(f, q, m):
    """q inside primitive f by at least m (m < 0 grows it)."""
    t, p, c = f["type"], f["params"], f["at"]
    d = sub(q, c)
    if t == "box":
        return all(abs(di) <= h / 2 - m for di, h in zip(d, (p["length"], p["width"], p["height"])))
    if t == "sphere":
        return dot(d, d) <= (p["radius"] - m) ** 2
    a = _ax(f)
    s = dot(d, a)
    r = math.sqrt(max(dot(d, d) - s * s, 0.0))
    if t == "torus":
        return (r - p["major_r"]) ** 2 + s * s <= (p["minor_r"] - m) ** 2
    h = p["height"]
    lo, hi = (-h / 2, h / 2) if f.get("centered", True) and t == "cylinder" else (0.0, h)
    if not (lo + m <= s <= hi - m):
        return False
    rad = p["radius"] if t == "cylinder" else p["r1"] + (p["r2"] - p["r1"]) * (s / h)
    return r <= rad - m


def _bbox(f):
    t, p, c = f["type"], f["params"], f["at"]
    if t == "box":
        h = [p["length"] / 2, p["width"] / 2, p["height"] / 2]
        return [c[i] - h[i] for i in range(3)], [c[i] + h[i] for i in range(3)]
    if t == "sphere":
        return [x - p["radius"] for x in c], [x + p["radius"] for x in c]
    a = _ax(f)
    if t == "torus":
        e = p["major_r"] + p["minor_r"]
        return [x - e for x in c], [x + e for x in c]
    h = p["height"]
    r = p["radius"] if t == "cylinder" else max(p["r1"], p["r2"])
    s0, s1 = (-h / 2, h / 2) if f.get("centered", True) and t == "cylinder" else (0.0, h)
    e0, e1 = add(c, a, s0), add(c, a, s1)
    pad = [r * math.sqrt(max(1 - ai * ai, 0)) for ai in a]
    return [min(e0[i], e1[i]) - pad[i] for i in range(3)], [max(e0[i], e1[i]) + pad[i] for i in range(3)]


def _cyl_samples(f):
    """Points over the whole surface and along the axis of a cylinder boss."""
    p, c, a = f["params"], f["at"], _ax(f)
    h, r = p["height"], p["radius"]
    s0 = -h / 2 if f.get("centered", True) else 0.0
    u = norm(cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0]))
    v = cross(a, u)
    nl = max(2, int(h / 0.25) + 1)
    pts = []
    for i in range(nl):
        q0 = add(c, a, s0 + h * i / (nl - 1))
        pts.append(q0)
        for k in range(24):
            ang = 2 * math.pi * k / 24
            w = [math.cos(ang) * u[j] + math.sin(ang) * v[j] for j in range(3)]
            pts.append(add(q0, w, r))
            if i in (0, nl - 1):
                pts.append(add(q0, w, r / 2))
    return pts


def _samples(f):
    if f["type"] == "cylinder":
        return _cyl_samples(f)
    c, r = f["at"], f["params"]["radius"]
    pts = [list(c)]
    for i in range(1, 12):
        th = math.pi * i / 12
        for k in range(24):
            ph = 2 * math.pi * k / 24
            d = [math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th)]
            pts.append(add(c, d, r))
            pts.append(add(c, d, r / 2))
    pts += [add(c, [0, 0, 1], r), add(c, [0, 0, -1], r)]
    return pts


CUT_PRUNE = {"palm": ("",), "carpal": ("",), "forearm_mount": ("",), "forearm_frame": ("",),
             "ring_mc": ("",), "little_mc": ("",), "thumb_base": ("",)}   # every primitive cut is checked: drop those that remove nothing


def prune_empty_cuts(name, prefixes, n=60000, frac=0.005):
    """Drop cuts (named with one of prefixes) that remove less than frac of their own volume from the
    part as built before them (CSG point sampling over the written recipe), and renumber the $N refs."""
    import check_geometry as C
    import numpy as np
    path = os.path.join(ROOT, "cad", "ops", name + ".json")
    ops = json.load(open(path))
    S = C.Solid(name)
    rng = np.random.default_rng(1)
    drop = set()
    fi = 0
    for i, o in enumerate(ops):
        f = o["feature"]
        if f["type"] in ("sketch3d", "plane", "sketch"):
            continue
        if f.get("mode") == "cut" and f["name"].startswith(prefixes):
            g = S.feats[fi]
            lo, hi = C.prim_bbox(g)
            P = rng.uniform(lo, hi, (n, 3))
            P = P[C.prim_mask(g, P)]
            pre = C.Solid.__new__(C.Solid)
            pre.feats, pre.boxes, pre.lo, pre.hi = S.feats[:fi], S.boxes[:fi], S.lo, S.hi
            if pre.inside(P).sum() < frac * len(P):
                drop.add(i)
        fi += 1
    if not drop:
        return []
    new_idx, k = {}, 0
    for i in range(len(ops)):
        if i not in drop:
            new_idx[i] = k
            k += 1

    def res(x):
        if isinstance(x, dict):
            return {a: res(b) for a, b in x.items()}
        if isinstance(x, list):
            return [res(b) for b in x]
        if isinstance(x, str) and x.startswith("$") and x[1:].isdigit():
            return "$%d" % new_idx[int(x[1:])]
        return x
    kept = [res(o) for i, o in enumerate(ops) if i not in drop]
    with open(path, "w") as f:
        f.write(compact(kept))
    return [ops[i]["feature"]["name"] for i in sorted(drop)]


def prune_buried(ops):
    kept, pruned, seen = [], [], []
    for o in ops:
        f = o.get("feature")
        if f and f["type"] in ("cylinder", "sphere") and f.get("mode", "boss") == "boss" and \
                f["name"].startswith(("ChBoss", "ChJoint")):
            lo, hi = _bbox(f)
            near = [(g, g.get("mode", "boss") == "cut") for g, (glo, ghi) in seen
                    if all(glo[i] <= hi[i] and ghi[i] >= lo[i] for i in range(3))]
            bosses = [g for g, cut in near if not cut]
            cuts = [g for g, cut in near if cut]
            if bosses and all(any(_inside(g, q, INSET) for g in bosses) and
                              not any(_inside(g, q, -INSET) for g in cuts) for q in _samples(f)):
                pruned.append(f["name"])
                continue
        if f and f["type"] in ("box", "cylinder", "sphere", "cone", "torus"):
            seen.append((f, _bbox(f)))
        kept.append(o)
    return kept, pruned


PARTS, HINGES = {}, {}
CHANNELS = {}          # part name -> list of channel segments (for the route check)
JOINTS = {}            # per-hinge routing geometry
TENDONS = []           # every tendon: list of (component, local point)
SHEATHS = []           # every sheath: list of (component, local point)


def link_heights(d):
    """Tendon heights at each hinge of digit d (moment arm about the hinge axis)."""
    seg = DIGITS[d]
    names = ["mc", "pp", "dp"] if d == "thumb" else ["pp", "mp", "dp"]
    return [min(seg[names[k]][2], seg[names[k + 1]][2]) / 2 - 1.3 for k in range(2)]


def hinge_route(h, a, s, qmax):
    """Mouth distances for a hinge: the flexor chord stays monotonic while Delta0 >= qmax + 12 deg."""
    need = h * math.tan(math.radians(min(qmax + 12, 170) / 2))
    d_c = round(min(max(need, 3.0), a + 0.4), 2)
    d_p = round(max(s + 0.6, need), 2)
    delta0 = math.degrees(math.atan(d_p / h) + math.atan(d_c / h))
    return d_p, d_c, delta0


def channel(part, label, p0, p1, r=CH_R, ext=0.0):
    part.rod(label, p0, p1, r, "cut", ext)
    CHANNELS.setdefault(part.name, []).append({"label": label, "p0": r3(p0), "p1": r3(p1), "r": r})


BEND_R = 3.0          # channel centreline fillet radius at every bend: tendon friction, and a clean sweep
BEND_R_MIN = 1.9      # never tighter: the 1.5 mm channel wall would fold on itself at the inside of the bend
PATH_TOL = 0.1        # route points within this of the simplified path are dropped first
_SMOOTH = {}


def _dp(pts, tol):
    """Douglas-Peucker: keep the end points and every point farther than tol from the simplified path."""
    if len(pts) < 3:
        return [list(p) for p in pts]
    a, b = pts[0], pts[-1]
    ab = sub(b, a)
    L2 = max(dot(ab, ab), 1e-12)
    best, k = -1.0, 0
    for i in range(1, len(pts) - 1):
        t = min(max(dot(sub(pts[i], a), ab) / L2, 0.0), 1.0)
        e = dist(pts[i], add(a, ab, t))
        if e > best:
            best, k = e, i
    if best <= tol:
        return [list(a), list(b)]
    return _dp(pts[:k + 1], tol)[:-1] + _dp(pts[k:], tol)


def smooth_path(pts):
    """A tendon route as sweepable path: lines joined by tangent arcs (radius BEND_R, at least BEND_R_MIN,
    each arc using at most 45 % of either neighbouring line). A corner that cannot take BEND_R_MIN is
    dropped (its neighbours join straight) and the path is filleted again. Returns entities
    ("line", p1, p2) and ("arc", p1, pm, p2); the first and last entity are lines."""
    q = _dp(pts, PATH_TOL)
    while True:
        ents, cur, bad = [], q[0], None
        for i in range(1, len(q) - 1):
            a, b, c = q[i - 1], q[i], q[i + 1]
            u, v = norm(sub(b, a)), norm(sub(c, b))
            th = math.acos(max(-1.0, min(1.0, dot(u, v))))
            if th < math.radians(1.0):
                bad = i
                break
            lim = 0.45 * min(dist(a, b), dist(b, c))
            r = min(BEND_R, lim / math.tan(th / 2))
            if r < BEND_R_MIN:
                bad = i
                break
            t = r * math.tan(th / 2)
            p1, p2 = add(b, u, -t), add(b, v, t)
            w = norm(sub(v, u))
            ctr = add(b, w, r / math.cos(th / 2))
            ents.append(("line", cur, p1))
            ents.append(("arc", p1, add(ctr, w, -r), p2))
            cur = p2
        if bad is None:
            ents.append(("line", cur, q[-1]))
            return [tuple([e[0]] + [r3(p, 5) for p in e[1:]]) for e in ents]
        q = q[:bad] + q[bad + 1:]


def path_samples(ents, step=0.5):
    """Dense polyline along smooth_path entities (arcs on their circumcircle)."""
    out = [list(ents[0][1])]
    for e in ents:
        if e[0] == "line":
            out.append(list(e[2]))
            continue
        p1, pm, p2 = e[1], e[2], e[3]
        # circumcentre of the three points
        a, b = sub(p1, pm), sub(p2, pm)
        axb = cross(a, b)
        den = 2 * dot(axb, axb)
        ca, cb = cross(b, axb), cross(axb, a)
        ctr = [pm[k] + (dot(a, a) * ca[k] + dot(b, b) * cb[k]) / den for k in range(3)]
        r = dist(ctr, p1)
        e1, e2 = norm(sub(p1, ctr)), norm(sub(p2, ctr))
        ang = math.acos(max(-1.0, min(1.0, dot(e1, e2))))
        n = max(2, int(math.ceil(r * ang / step)))
        perp = norm(sub(e2, [dot(e1, e2) * x for x in e1]))
        for k in range(1, n + 1):
            phi = ang * k / n
            out.append([ctr[j] + r * (math.cos(phi) * e1[j] + math.sin(phi) * perp[j]) for j in range(3)])
    return out


def bare_chains(part):
    """BARE segments of a part regrouped into one point list per tendon."""
    chains = {}
    for label, a_, b_ in BARE.get(part, []):
        k = label.rsplit("_", 1)[0]
        if k not in chains:
            chains[k] = [list(a_)]
        chains[k].append(list(b_))
    return chains


def channel_path(part, key, pts):
    if (part, key) not in _SMOOTH:
        _SMOOTH[(part, key)] = smooth_path(pts)
    return _SMOOTH[(part, key)]


def channel_pipe(part, key, pts, r=CH_R, ext=0.3):
    """Bore of a bare tendon channel: one swept tube along the smoothed route, run ext past both ends."""
    ents = list(channel_path(part.name, key, pts))
    f, l = ents[0], ents[-1]
    ents[0] = ("line", r3(add(f[1], norm(sub(f[2], f[1])), -ext), 5), f[2])
    ents[-1] = ("line", l[1], r3(add(l[2], norm(sub(l[2], l[1])), ext), 5))
    part.pipe("Ch_" + key, ents, r, "cut")
    dense = path_samples(ents)
    for i in range(len(dense) - 1):
        CHANNELS.setdefault(part.name, []).append({"label": "Ch_%s_%d" % (key, i + 1), "p0": r3(dense[i]),
                                                   "p1": r3(dense[i + 1]), "r": r})


def channel_wall(part, key, pts, r):
    """Wall round a bare tendon channel: one swept tube along the same smoothed route as its bore."""
    part.pipe("ChWall_" + key, channel_path(part.name, key, pts), r, "boss")


def pocket(part, label, p, zdir, t):
    """Crimp-sleeve pocket from the channel at p out through the surface along z (zdir=+-1)."""
    part.cyl(label, (p[0], p[1], p[2] + zdir * (t / 2 + 1) / 2), "+z", POCKET_R, t / 2 + 1 - abs(p[2]) + 2, "cut")


def tendon(name, joint, role, points, sheath_end):
    TENDONS.append({"name": name, "joint": joint, "role": role, "points": [[c, r3(p)] for c, p in points],
                    "sheath_end": sheath_end})


def shaft(p, w, t, y0, y1, ridges):
    """Bone shaft between y0 and y1 plus tendon-sheath ridges that carry the channels (like the fibrous
    flexor sheath on a real phalanx). ridges: list of (x0, x1) channel spans per side."""
    if y1 - (y0 + 2.5) < 5.0:
        p.box("Body", (-w / 2, w / 2), (y0, y1), (-t / 2, t / 2))
        return
    p.box("BaseCollar", (-w / 2, w / 2), (y0, y0 + 2.5), (-t / 2, t / 2))
    p.bone("Shaft", (0, y0 + 2.3, 0), (0, y1 + 0.2, 0), t / 2, max(0.34 * t, 3.4))
    xs = [x for span in ridges for x in span]
    x0, x1 = min(xs) - CH_R - 1.0, max(xs) + CH_R - 0.0 + 1.0
    for s, tag in ((-1, "Palmar"), (1, "Dorsal")):
        p.box("SheathRidge" + tag, (x0, x1), (y0 + 2.0, y1 + 0.5), tuple(sorted((s * (t / 2), s * (t / 2 - 3.2)))))


def dorsal_cross_path(p0, p1, other, gap=2.3):
    """The two dorsal channels of link 0 swap sides (so each antagonist pair straddles the abduction
    axis). Route p0->p1 so that it passes `gap` below the other channel where they cross in x."""
    (x0, y0, z0), (x1, y1, z1) = p0, p1
    (ox0, oy0, oz0), (ox1, oy1, oz1) = other
    # crossing in x along y (both lines parametrised on the same y span)
    t = (ox0 - x0) / ((x1 - x0) - (ox1 - ox0))
    y = y0 + t * (y1 - y0)
    x = x0 + t * (x1 - x0)
    oz = oz0 + t * (oz1 - oz0)
    return [p0, (round(x, 4), round(y, 4), round(oz - gap, 4)), p1]


def u_loop(yc, h, step=15):
    """Points (y, z) of the U-turn that joins a flexor channel (z=-h) to its extensor channel (z=+h)
    around the front of a circle centred (yc, 0): bottom -> apex (yc+h, 0) -> top."""
    return [(round(yc + h * math.cos(math.radians(t)), 4), round(h * math.sin(math.radians(t)), 4))
            for t in range(-90, 91, step)]


# --------------------------------------------------------------------- fingers
def build_digit(d):
    """Three links of a digit with bearings, channels, anchors and the tendons' link-local points."""
    thumb = d == "thumb"
    seg = DIGITS[d]
    names = ["mc", "pp", "dp"] if thumb else ["pp", "mp", "dp"]
    jl = ["thumb_mcp", "thumb_ip"] if thumb else ["pip", "dip"]
    root = "thumb_cmc_flex" if thumb else d + "_mcp_flex"
    dims = [seg[n] for n in names]
    hs = []
    for k in range(2):
        fmax = LIMITS[jl[k]][1]
        ext = max(0, -LIMITS[jl[k]][0])
        hs.append(hinge(dims[k][2] / 2, dims[k + 1][2] / 2, fmax, ext))
    HINGES[d] = hs
    hh = link_heights(d)
    routes = []
    for k in range(2):
        d_p, d_c, delta0 = hinge_route(H_PASS, hs[k][0], hs[k][1], LIMITS[jl[k]][1])
        d_p = max(d_p, hs[k][1] + 0.6)
        routes.append((d_p, d_c))
        JOINTS[jl[k] if thumb else "%s_%s" % (d, jl[k])] = {
            "h": round(hh[k], 3), "h_pass": H_PASS, "d_p": d_p, "d_c_pass": d_c, "delta0_pass_deg": round(delta0, 1),
            "qmax": LIMITS[jl[k]][1], "slot": hs[k][1], "shoulder": hs[k][0]}
    comps = [d + "_" + n for n in names]
    fo, fo2, a_uj, _ = uj_derived(UJ)
    X1 = GUIDE_PITCH                   # channel offsets in link 0 (own, -X1 = middle joint, +X1 = distal joint)
    XG = 1.6                           # groove offsets in the tongues
    # ---- link 0: fork at the base (universal joint), clevis at the tip
    L, W, T = dims[0]
    Wc = clevis_width(W)
    p = Part(comps[0])
    a = p.fork_child(UJ)
    yh = L - hs[0][1] - 2.5
    h0 = T / 2 - 1.3
    shaft(p, W, T, a, yh, [(-X1, X1)])
    p.box("HeadBlock", (-Wc / 2, Wc / 2), (yh, L), (-T / 2, T / 2))
    p.clevis(0, L, Wc, T / 2)
    p.fork_child_cut(UJ, T)
    p.clevis_cut(0, L, Wc, T / 2, hs[0][1])
    h1 = hh[0]
    d_p, _ = routes[0]
    yc = a + 2.0
    uloop = u_loop(yc, h0)
    for z, tag in ((-1, "Flexor"), (1, "Extensor")):
        # ext: overlap the first loop segment instead of meeting its end face flush (a zero-thickness
        # edge that no mesh export accepts)
        channel(p, "Own%s" % tag, (0, a - 1, z * h0), (0, yc, z * h0), ext=0.3)
    for i in range(len(uloop) - 1):
        channel(p, "OwnLoop%02d" % (i + 1), (0,) + uloop[i], (0,) + uloop[i + 1], ext=0.15)
    p.box("LoopCrimpPocket", (-W / 2 - 0.6, 0), (yc + h0 - 1.15, yc + h0 + 1.15), (-1.6, 1.6), "cut")
    mid_F = [(-X1, a - 1, -h0), (-XG, L - d_p, -h1)]
    mid_E = [(X1, a - 1, h0), (-XG, L - d_p, h1)]
    dist_F = [(X1, a - 1, -h0), (XG, L - d_p, -H_PASS)]
    dist_E = dorsal_cross_path((-X1, a - 1, h0), (XG, L - d_p, H_PASS), mid_E)
    for tag, path in (("MidFlexor", mid_F), ("MidExtensor", mid_E), ("DistFlexor", dist_F), ("DistExtensor", dist_E)):
        for i in range(len(path) - 1):
            channel(p, "%s%d" % (tag, i + 1), path[i], path[i + 1], ext=0.3)
    PARTS[p.name] = p
    # ---- link 1: tongue at the base, clevis at the tip
    L1, W, T = dims[1]
    Wc = clevis_width(W)
    p = Part(comps[1])
    a = hs[0][0]
    p.tongue(T / 2, a)
    yh = L1 - hs[1][1] - 2.5
    shaft(p, W, T, a, yh, [(-XG, XG)])
    p.box("HeadBlock", (-Wc / 2, Wc / 2), (yh, L1), (-T / 2, T / 2))
    p.clevis(0, L1, Wc, T / 2)
    _, d_c = routes[0]
    p.tongue_cut(T / 2, h1, d_c, -XG, XG, h_pass=H_PASS)
    p.clevis_cut(0, L1, Wc, T / 2, hs[1][1])
    h2 = hh[1]
    d_p2, _ = routes[1]
    for z, tag in ((-1, "Flexor"), (1, "Extensor")):
        y_in = d_c if z < 0 else -0.5
        channel(p, "Dist%s" % tag, (XG, y_in, z * H_PASS), (XG, L1 - d_p2, z * h2), ext=0.3)
    PARTS[p.name] = p
    # ---- link 2: tongue at the base, rounded fingertip
    L2, W, T = dims[2]
    p = Part(comps[2])
    a = hs[1][0]
    p.tongue(T / 2, a)
    p.box("Body", (-W / 2, W / 2), (a, L2 - T / 2), (-T / 2, T / 2))
    p.cyl("Fingertip", (0, L2 - T / 2, 0), "+x", T / 2, W)
    p.box("PadSeat", (-W / 2 + 1.2, W / 2 - 1.2), (a + 1.0, L2 - 1.5), (-T / 2 - 0.01, -T / 2 + 0.8), "cut")
    _, d_c2 = routes[1]
    p.tongue_cut(T / 2, h2, d_c2, XG, None)
    PARTS[p.name] = p

    # ---- tendon points (link-local), proximal end first; the parent-side points at the root joint
    # are filled in by the palm / thumb-base builder (`root_points`).
    r = {}
    yc = a_uj + 2.0
    uloop = u_loop(yc, h0)
    half = len(uloop) // 2
    for z, role in ((-1, "F"), (1, "E")):
        arc = uloop[:half + 1] if z < 0 else uloop[half:][::-1]
        r[(root, role)] = [(comps[0], (0, a_uj, z * h0)), (comps[0], (0, yc, z * h0))] + \
                          [(comps[0], (0,) + q) for q in arc[1:]]
        jm = jl[0] if thumb else "%s_%s" % (d, jl[0])
        jd = jl[1] if thumb else "%s_%s" % (d, jl[1])
        xm = -X1 if z < 0 else X1
        r[(jm, role)] = [(comps[0], (xm, a_uj, z * h0)), (comps[0], (-XG, L - d_p, z * h1)),
                         (comps[1], (-XG, h1, 0.0))]
        if z < 0:
            dpath = [(X1, a_uj, -h0), (XG, L - d_p, -H_PASS)]
        else:
            dpath = dorsal_cross_path((-X1, a_uj, h0), (XG, L - d_p, H_PASS), [(X1, a_uj, h0), (-XG, L - d_p, h1)])
        r[(jd, role)] = [(comps[0], q) for q in dpath] + \
                        [(comps[1], (XG, d_c if z < 0 else 0.0, z * H_PASS)), (comps[1], (XG, L1 - d_p2, z * h2)),
                         (comps[2], (XG, h2, 0.0))]
    return r, {"root": root, "x_child": {root: 0.0, (jl[0] if thumb else "%s_%s" % (d, jl[0])): -X1,
                                         (jl[1] if thumb else "%s_%s" % (d, jl[1])): X1}, "h0": h0}


def build_cross(name, u, anchor):
    p = Part(name)
    c = u["c"]
    p.box("Cube", (-c, c), (-c, c), (-c, c))
    r, h = RACE_BOSS if u is UJ else (2.1, 0.2)
    for ax, s, tag in (("x", 1, "XP"), ("x", -1, "XN"), ("z", 1, "ZP"), ("z", -1, "ZN")):
        cc = [0, 0, 0]
        cc["xyz".index(ax)] = s * (c + h / 2 - 0.001)
        p.cyl("RaceBoss" + tag, cc, "+" + ax, r, h)
    p.cyl("AbdPinBore", (0, 0, 0), "+z", u["pin"] - PRESS, 2 * c + 2, "cut")
    p.place("hw_pin_2x12", "AbdPin", (0, 0, 0), "+z", 16.0)
    stop = u["pin"] + 0.3
    for s, tag in ((-1, "L"), (1, "R")):
        p.cyl("FlexPinBore" + tag, (s * (stop + (c + 1 - stop) / 2), 0, 0), "+x", u["pin"] - PRESS, c + 1 - stop, "cut")
        p.place("hw_pin_2x5", "FlexHalfPin" + tag, (s * (stop + 2.5), 0, 0), [-s, 0, 0], 10.0)
        p.cyl("AbdTendon" + tag, (s * anchor[0], -0.3, anchor[1]), "+y", CH_R, 2 * c + 0.6, "cut")
    # the abduction pair is one line: in through one hole, across the front face, out through the other;
    # a crimp sleeve in the pocket at the middle of the front face locks it to the cross
    p.rod("AbdLoopGroove", (-anchor[0] - 0.3, c, anchor[1]), (anchor[0] + 0.3, c, anchor[1]), CH_R, "cut")
    p.cyl("AbdCrimpPocket", (0, c, anchor[1]), "+z", 1.15, 3.2, "cut")
    PARTS[name] = p


# --------------------------------------------------------- palm, metacarpals, thumb base
EYE_D = None   # dorsal eyelet height, set in main()


def eyelet_heights(h0):
    """Palmar eyelet low enough that the flexor chord clears the palmar ear by 0.35 mm at the joint plane."""
    fo, fo2, a, face = uj_derived(UJ)
    t = face / (face + a)
    zp = (-(fo2 + 0.35 + LINE_R) + t * h0) / (1 - t)
    return round(min(zp, -(fo2 + 2.4)), 2), round(fo2 + 1.6, 2)


def head_guides(p, comp, mx, my, h0, tag):
    """Tendon guides through the MCP head block of a finger (or the thumb base). Returns the parent-side
    points of the 8 tendons crossing this universal joint, and the sheath-stop points."""
    fo, fo2, a, face = uj_derived(UJ)
    hb = 7.0
    zp, zd = eyelet_heights(h0)
    yb, yf = my - face - hb, my - face
    xs = {-1: -SHEATH_PITCH, 0: 0.0, 1: SHEATH_PITCH}
    pts = {}
    for k, xo in xs.items():
        for z, role in ((zp, "F"), (zd, "E")):
            xr = xo if role == "F" else -xo
            channel(p, "%sGuide%s%d" % (tag, role, k + 1), (mx + xr, yb - 0.5, z), (mx + xr, yf + 0.5, z), GUIDE_R)
            pts[(k, role)] = [(comp, (mx + xr, yb, z)), (comp, (mx + xr, yf, z))]
    ax, az = ABD_ANCHOR
    for s, role in ((-1, "F"), (1, "E")):
        channel(p, "%sAbdGuide%s" % (tag, role), (mx + s * ax, yb - 0.5, az), (mx + s * ax, yf + 0.5, az), GUIDE_R)
        pts[("abd", role)] = [(comp, (mx + s * ax, yb, az)), (comp, (mx + s * ax, yf, az))]
    return pts, (yb, zp, zd)


def build_metacarpal(d):
    """Mobile 4th / 5th metacarpal: CMC hinge tongue at the origin, MCP head at the far end, sheath tunnels."""
    bx, by = CMC_HINGE[d]
    hx, hy = MCP[d][0] - bx, MCP[d][1] - by
    b = 5.0
    a, s = hinge(b, b, LIMITS[d + "_cmc"][1], 5)
    HINGES[d + "_cmc"] = (a, s)
    _, fo2, _, face = uj_derived(UJ)
    p = Part("%s_mc" % d)
    p.tongue(b, a)
    p.box("BaseBlock", (-6, 6), (a, a + 7), (-b, b))
    p.bone("Shaft", (0, a + 4, 0), (hx, hy - face - 4, 0), 5.0, 3.7)
    h0 = DIGITS[d]["pp"][2] / 2 - 1.3
    zp, zd = eyelet_heights(h0)
    p.fork_parent(UJ, hx, hy, neck=finger_neck(d), eyelets=(zp, zd))
    hcmc = b - 1.3
    d_p, d_c, delta0 = hinge_route(hcmc, a, s, LIMITS[d + "_cmc"][1])
    JOINTS[d + "_cmc"] = {"h": hcmc, "d_p": d_p, "d_c": d_c, "delta0_deg": round(delta0, 1),
                          "qmax": LIMITS[d + "_cmc"][1], "slot": s, "shoulder": a}
    p.tongue_cut(b, hcmc, d_c, 0.0, None)
    p.fork_parent_cut(UJ, hx, hy)
    pts, (yb, zp, zd) = head_guides(p, p.name, hx, hy, h0, "Mcp")
    # sheath tunnels in the metacarpal: from the base (behind the CMC hinge region) to the stops
    stops = {}
    for key, pl in pts.items():
        stop = pl[0][1]
        k = key[0]
        role = key[1]
        if k == "abd":
            # outboard end of its row, outside the shaft: at z=2.3 the entry was buried in the shaft
            entry = (hx * 0.18 + ROW_SHIFT.get(d, 0.0) + (-2 if role == "F" else 2) * SHEATH_PITCH, a + 9.0, -8.2 if role == "F" else 8.2)
        else:
            # the E row is mirrored in the head guides (head_guides: xr = -xo); mirror its entries too,
            # or the three E sheaths cross through each other on their way up the bone
            entry = (hx * 0.18 + ROW_SHIFT.get(d, 0.0) + (k if role == "F" else -k) * SHEATH_PITCH, a + 9.0, -8.2 if role == "F" else 8.2)
        # run the boss 1 mm into the head block: ending on its back face leaves a grazing end disc
        p.rod("Tunnel%s%s" % (k, role), entry, add(stop, norm(sub(stop, entry)), 1.0), SH_BOSS_R, "boss", 0.0)
        stops[key] = (entry, stop)
    for key, (entry, stop) in stops.items():
        channel(p, "Sheath%s%s" % key, add(entry, norm(sub(entry, stop)), 1.0), stop, SH_CH_R)
    p.cyl("TonguePinBoreCheck", (0, 0, 0), "+x", 0.01, 0.01, "boss")    # no-op marker removed below
    p.ops.pop()
    PARTS[p.name] = p
    return (hx, hy), pts, stops


def thumb_frame():
    y = THUMB_Y
    z = THUMB_Z_HINT
    z = norm(add(z, y, -dot(z, y)))
    x = cross(y, z)
    return x, y, z


def thumb_mount():
    x, y, z = thumb_frame()
    _, fo2, _, face = uj_derived(UJ)
    cb = add(P_CMC, y, -face - 4.0)
    w = norm(sub((13.0, 23.0, 0.5), cb))
    return x, y, z, cb, w


THUMB_SOCK = (10.4, 21.4)       # thumb mount post socket along w from cb (11 mm engagement)


def thumb_set_screw():
    """M2.5 set screw onto the thumb post, from the palm's dorsal face straight down to the post axis."""
    x, y, z, cb, w = thumb_mount()
    c = add(cb, w, (THUMB_SOCK[0] + THUMB_SOCK[1]) / 2)
    return c, (c[0], c[1], 12.0)


def palm_obstacles():
    """Keep-outs for the palm fan: (p0, p1, required centre distance)."""
    x, y, z, cb, w = thumb_mount()
    a_, b_ = thumb_set_screw()
    return [(add(cb, w, THUMB_SOCK[0] - 1.0), add(cb, w, THUMB_SOCK[1] + 1.0), 3.5 + CH_R + 0.7),
            (a_, b_, 1.25 + CH_R + 0.7)]


def build_thumb_base():
    x, y, z, cb, w = thumb_mount()
    _, fo2, _, face = uj_derived(UJ)
    p = Part("thumb_base")
    h0 = DIGITS["thumb"]["mc"][2] / 2 - 1.3
    zp, zd = eyelet_heights(h0)
    p.fork_parent(UJ, 0, 0, hb=8.0, eyelets=(zp, zd), neck={"Palmar": (1.3, 99), "Dorsal": (1.3, 99)})
    wl = [dot(w, x), dot(w, y), dot(w, z)]
    c0 = (0, -face - 4.0, 0)
    p.rod("MountPost", c0, add(c0, wl, THUMB_SOCK[1] - 0.4), 3.4)
    # guide block behind the head: the tendons arrive bare along the thumb axis from the wrist
    # +-5.4 wide: the channels at x = +-3.4 keep 1.4 mm walls, and the far palmar corner stays clear of
    # the palm's carpal block (at +-6.2 it cut 0.1 mm into it)
    p.box("GuideBlock", (-5.4, 5.4), (-face - 8.0, -face + 0.2), (zp - 1.6, zd + 1.6))
    p.fork_parent_cut(UJ, 0, 0)
    pts, _ = head_guides(p, "thumb_base", 0, 0, h0, "Cmc")
    yb = -face - 8.0
    stops = {}
    for key, pl in pts.items():
        (cx, cy, cz) = pl[0][1]
        pl[0] = ("thumb_base", (cx, yb, cz))
        pl[1] = ("thumb_base", (cx, -face, cz))
        channel(p, "Guide%s%s" % key, (cx, yb - 0.8, cz), (cx, -face + 0.5, cz))
        stops[key] = (cx, yb, cz)
    p.cyl("SetScrewSeat", add(c0, wl, 12.0), cross(wl, [1, 0, 0]) if abs(wl[0]) < 0.9 else [0, 0, 1], 1.25, 9, "cut")
    PARTS[p.name] = p
    return pts, stops


# ======================================================================== wrist (R3.1)
# Offset-axis wrist. Deviation hinge forearm -> carpal about z through (0, YD); flexion hinge
# carpal -> palm about x through the palm origin. Every tendon that passes the wrist crosses the
# deviation axis inside a narrow column (|x| <= 3) and the flexion axis inside a flat ribbon (|z| <= 3),
# each flexor/extensor pair on opposite sides of both axes, so wrist motion changes the two halves of a
# pair by equal and opposite amounts (a pure coupling the controller removes) instead of making slack.
# The forearm mount turns the flat socket grid into the column; the carpal turns the column into the
# ribbon. Pivots sit outboard of the tendons (open-middle hinges), each with a 683ZZ in the parent.
YD = -48.0
POS = [11.0 - 2.0 * j for j in range(12)]   # column z = ribbon x, radial first
COLX = {"in": 1.0, "out": 3.0}             # column |x|: flexors at +x, extensors at -x
G_DEV = 3.0                                 # column guide faces either side of the deviation axis
G_FAR, G_NEAR = 8.0, 1.0                    # carpal throat behind / palm nose in front of the flexion axis
PLATE_T = 4.0
LUG_R = 8.8                                 # pulley lug radius (groove at WRIST_R)
WRIST_R = 8.0
GROOVE_R = 0.6        # pulley groove section: bottom at WRIST_R - LINE_R, open 0.2 mm past the rim (8.8)
DEV_LUG_C = (13.4, 18.0)                    # carpal deviation lugs |z|: press pins, pulley grooves (top)
DEV_LUG_F = (18.5, 22.0)                    # forearm deviation tines |z|: 683ZZ
# Both wrist pulleys sit on the ulnar lug: the radial side of the wrist is where the thumb lines cross
# (dorsal extensors and abduction pair beside the hinge, palmar flexors on their way to the thumb base)
# and the swept span of a wrist tendon there would cut through them. Swept clearance to every palm
# channel over the whole flexion range: flexor 7.8 mm, extensor 5 mm.
WGX = {"F": -21.5, "E": -17.5}             # wrist pulley groove x (palm frame), flexor outermost
WZS = {"F": -1, "E": 1}                    # flexor wraps the palmar side, extensor the dorsal side


def LUGP(s):                                # palm flexion lug |x| span on side s (press pin; ulnar: 2 grooves)
    return (15.8, 23.2) if s < 0 else (12.7, 16.1)


def LUGC(s):                                # carpal flexion tine |x| span on side s (683ZZ)
    return (LUGP(s)[1] + 0.5, LUGP(s)[1] + 4.0)


FLEX_LUG_P = LUGP(1)
FLEX_LUG_C = LUGC(1)
DEV_GROOVES = (14.4, 17.0)
SOCK_SCALE = 1.8                            # socket grid pitch 3.4 = 1.7 x column pitch
SOCK_DEPTH = 30.0                           # sheath sockets; extensor sockets hold the 25 mm spring
MOUNT_TWIST = 30.0
Y_COLF = YD - G_DEV
Y_COLB = Y_COLF - PLATE_T
Y_SOCK = Y_COLB - MOUNT_TWIST
Y_BACK = Y_SOCK - SOCK_DEPTH
Y_MOUNT_FRONT = YD - 10.0
KY0, KY1 = G_DEV, G_DEV + PLATE_T           # carpal column plate (carpal frame, origin on the deviation axis)
KY3 = -G_FAR - YD                           # carpal throat face (carpal frame)
KY2 = KY3 - PLATE_T
KYM = (KY1 + KY2) / 2
WRIST_SOCK = {"F": (-23.4, -9.0), "E": (23.4, 9.0)}   # outside the socket grid
SPRING_R = 1.4          # extensor spring socket (2.5 OD spring)
FLANGE = {"x": 26.0, "z": 21.0, "t": 4.0}
DEV_SOCK = {"F": (27.0, 14.4), "E": (27.0, 18.4)}   # both radial, above the grid; E keeps 1.2 mm under the top face
M3_BOLT = (FLANGE["x"] - 4.0, FLANGE["z"] - 4.0)   # mount-to-frame bolt pattern (mount holes = frame inserts)
WSLOT = {}       # "joint_role" -> wrist slot geometry
FA = {}          # actuator joint -> forearm drum slot and line slots
HAND_SHEATHS = []


def rot_xz(p, deg):
    a = math.radians(deg)
    return (p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a))


def slot_geom(kind, pos):
    xc = COLX[kind[1:]] * (1 if kind[0] == "F" else -1)
    zc = POS[pos]
    return {"kind": kind, "pos": pos, "col": (xc, zc), "rib": (zc, -xc),
            "sock": (round(SOCK_SCALE * zc, 3), round(-SOCK_SCALE * xc, 3))}


def mount_mid(xc, zc):
    return mount_twist(xc, zc)[1][1]


def mount_twist(xc, zc):
    """Quarter-turn samples of the mount twist (socket grid -> column), scale easing with the turn."""
    out = []
    for k in (1, 2, 3):
        f = k / 4.0
        m = rot_xz((zc, -xc), 90.0 * f)
        s = SOCK_SCALE + (1.0 - SOCK_SCALE) * f
        out.append(("forearm", (round(m[0] * s, 3), round(Y_SOCK + (Y_COLB - Y_SOCK) * f, 3), round(m[1] * s, 3))))
    return out


def carpal_twist(xc, zc):
    """Quarter-turn samples of the carpal twist (column -> ribbon)."""
    out = []
    for k in (1, 2, 3):
        m = rot_xz((xc, zc), -22.5 * k)
        out.append(("carpal", (round(m[0], 3), round(KY1 + (KY2 - KY1) * k / 4.0, 3), round(m[1], 3))))
    return out


def wrist_points(key):
    """Pass line: socket bottom -> mount twist -> column -> carpal twist -> ribbon -> palm nose exit."""
    g = WSLOT[key]
    (xc, zc), (xr, zr), (sx, sz) = g["col"], g["rib"], g["sock"]
    km = rot_xz((xc, zc), -45.0)
    return [("forearm", (sx, Y_SOCK, sz))] + mount_twist(xc, zc) + [("forearm", (xc, Y_COLB, zc)),
            ("forearm", (xc, Y_COLF, zc)), ("carpal", (xc, KY0, zc)), ("carpal", (xc, KY1, zc))] + \
        carpal_twist(xc, zc) + [("carpal", (xr, KY2, zr)), ("carpal", (xr, KY3, zr)),
            ("palm", (xr, G_NEAR, zr)), ("palm", (xr, G_NEAR + PLATE_T, zr))]


def wrist_flex_points(role):
    xc, zc = (1.0, -11.0) if role == "F" else (-1.0, 11.0)
    sx, sz = WRIST_SOCK[role]
    km = rot_xz((xc, zc), -45.0)
    xw = WGX[role]
    return [("forearm", (sx, Y_SOCK, sz))] + mount_twist(xc, zc) + [("forearm", (xc, Y_COLB, zc)),
            ("forearm", (xc, Y_COLF, zc)), ("carpal", (xc, KY0, zc)), ("carpal", (xc, KY1, zc)),
            ("carpal", (km[0], KYM, km[1])), ("carpal", (xw, -YD - 16.0, WZS[role] * WRIST_R)),
            ("carpal", (xw, -YD - 12.0, WZS[role] * WRIST_R)), ("palm", (xw, WRIST_R, 0.0))]


def dev_points(role):
    sx, sz = DEV_SOCK[role]
    return [("forearm", (sx, Y_SOCK, sz)), ("forearm", (math.copysign(WRIST_R, sx), Y_MOUNT_FRONT, sz)),
            ("carpal", (0.0, WRIST_R, sz))]


# ------------------------------------------------------------------ forearm layout
DECK = {"z_top": -2.0, "t": 3.0, "x": 38.0}
COLS = (-24.0, -8.0, 8.0, 24.0)
ROW_PITCH = 28.0
LANE_DX = 3.5                     # tray lane centre from the drum column (flexor side)
SUBX = (-2.3, 0.0, 2.3)
TRAY_Z = (15.0, 17.2)             # flexor-side (R) tray levels
L_TRAY_Z = tuple(15.0 + 2.2 * k for k in range(6))   # extensor-side (L) stack, one level per drum row
R_SHEATH = 10.0                   # minimum sheath bend radius (2 x 1 mm PTFE)
RISE_L = 20.0
FRONT = {"A": 24.0, "B": 24.0, "C": 22.0, "lead": 4.0}
STOP_Y = (6.5, 11.0)              # drum sheath stop: socket mouth / sheath end, from the drum centre
Y_A0 = Y_BACK - FRONT["lead"] - FRONT["C"] - FRONT["B"] - FRONT["A"]
ROWS = [Y_A0 - STOP_Y[1] - ROW_PITCH * i for i in range(6)]
PCB = {"w": 70.0, "l": 160.0, "t": 1.6, "y_front": None, "holes": ((4, 4), (156, 4), (4, 66), (156, 66)),
       "max_h": 12.0}
PCB_POST_R = 3.2
COMB_R = SH_R + 0.2      # comb hole / slot end radius: 2.0 mm sheath, 0.2 mm clearance


def _pcb_y_front():
    """Board position along the arm: the nearest to the first motor row at which every mounting post
    (x = +-31, under the outer motor columns) keeps 1 mm from every motor's encoder board."""
    clear = MOTOR["h"] / 2 + 1.0 + PCB_POST_R + 1.0
    base = ROWS[0] + 14.0
    for k in range(400):
        for yf in (base + 0.5 * k, base - 0.5 * k):
            if all(abs(yf - hx - r) >= clear for hx, _ in PCB["holes"] for r in ROWS):
                return yf
    raise ValueError("no PCB position clears the motors")


PCB["y_front"] = _pcb_y_front()


def motor_slots():
    """24 (x, y) drum centres, slot = 6 * column + row (row 0 nearest the wrist)."""
    return [(COLS[c], ROWS[r]) for c in range(4) for r in range(6)]


def assign_wrist(targets, pass_joints):
    """Choose inner/outer rows, column and socket positions for every pass pair, and the drum slot and
    sheath lane of every actuator, so that no two sheaths or tendon tunnels ever cross (see DESIGN.md)."""
    order = sorted(pass_joints, key=lambda j: -targets[j + "_F"])
    cols = {3: order[0:4], 2: order[4:10], 1: order[10:16], 0: order[16:22]}
    n_out = {3: 2, 2: 3, 1: 3, 0: 3}
    kind = {}
    for c, js in cols.items():
        fo = sorted(js, key=lambda j: targets[j + "_F"])
        outs = set(fo[::2][:n_out[c]])
        if len(outs) < n_out[c]:
            outs |= set([j for j in fo if j not in outs][:n_out[c] - len(outs)])
        for j in js:
            kind[j] = "out" if j in outs else "in"
    rows = {"Fin": [], "Fout": [], "Ein": [], "Eout": []}
    for j in pass_joints:
        rows["F" + kind[j]].append(j)
        rows["E" + kind[j]].append(j)
    for rk, js in rows.items():
        role = rk[0]
        js.sort(key=lambda j: -targets[j + "_" + role])
        start = 1 if rk == "Ein" else 0
        for i, j in enumerate(js):
            WSLOT[j + "_" + role] = slot_geom(rk, start + i)

    def tgt(j, role):
        if j == "wrist_flex":
            return WRIST_SOCK[role]
        if j == "wrist_dev":
            return DEV_SOCK[role]
        return WSLOT[j + "_" + role]["sock"]

    for c, js in cols.items():
        lows = [j for j in js if kind[j] == "out"] + (["wrist_flex"] if c == 3 else [])
        highs = [j for j in js if kind[j] == "in"] + (["wrist_dev"] if c == 3 else [])
        rline = {j: "F" for j in lows + highs}
        lows.sort(key=lambda j: tgt(j, rline[j])[0])
        highs.sort(key=lambda j: tgt(j, rline[j])[0])
        for lev, group in ((0, lows), (1, highs)):
            for k, j in enumerate(group):
                rl = rline[j]
                FA[j] = {"col": c, "row": 3 * lev + k, "slot": 6 * c + 3 * lev + k,
                         "R": {"role": rl, "tray": lev, "sub": k, "target": tgt(j, rl)},
                         "L": {"role": "F" if rl == "E" else "E", "target": tgt(j, "F" if rl == "E" else "E")}}
    # extensor-side (L) lines: one vertical stack per column straight above the L stops, one level per
    # drum row (back rows higher, so a line rising from its stop never meets one already in the stack).
    # The rows inside each tray group are free (the R lanes are chosen by sub-lane, not by row): pick
    # them so that at every level the lateral moves of the four columns keep their x order, and lines
    # that end at the same socket column arrive in their vertical order.
    import itertools
    groups = {c: ([j for j in FA if FA[j]["col"] == c and FA[j]["R"]["tray"] == 0],
                  [j for j in FA if FA[j]["col"] == c and FA[j]["R"]["tray"] == 1]) for c in range(4)}
    choice = {}

    def rows_of(c, pa, pb):
        lo, hi = groups[c]
        out = {}
        for i, k in enumerate(pa):
            out[lo[k]] = i
        for i, k in enumerate(pb):
            out[hi[k]] = 3 + i
        return out

    def level(j, r):
        return r + 3 if FA[j]["R"]["tray"] == 0 else r - 3

    def consistent(rows):
        for a_, ra_ in rows.items():
            ca, (ta, za) = FA[a_]["col"], FA[a_]["L"]["target"]
            ra = level(a_, ra_)
            for b_, rb_ in rows.items():
                if a_ >= b_:
                    continue
                cb, (tb, zb) = FA[b_]["col"], FA[b_]["L"]["target"]
                rb = level(b_, rb_)
                if ra == rb and ca != cb:
                    lo_, hi_ = ((ta, tb) if ca < cb else (tb, ta))
                    if not lo_ < hi_ - 2.3:
                        return False
                if abs(ta - tb) < 3.0 and ((za < zb and ra >= rb) or (za > zb and ra <= rb)):
                    return False
        return True

    def dfs(c, rows):
        if c == 4:
            return rows
        for pa in itertools.permutations(range(len(groups[c][0]))):
            for pb in itertools.permutations(range(len(groups[c][1]))):
                trial = dict(rows)
                trial.update(rows_of(c, pa, pb))
                if consistent(trial):
                    res = dfs(c + 1, trial)
                    if res:
                        return res
        return None

    rows = dfs(0, {})
    if rows:
        for j, r in rows.items():
            FA[j]["row"], FA[j]["slot"] = r, 6 * FA[j]["col"] + r
            FA[j]["L"]["level"] = level(j, r)
            FA[j]["L"]["dx"] = 1.6 if FA[j]["R"]["tray"] == 0 else -1.6
        return kind
    raise RuntimeError("no crossing-free extensor lane assignment")


# --------------------------------------------------------------- sheath paths in the forearm
def s_profile(u, L, d):
    """Two equal arcs joining two parallel lines offset by d over length L (d <= L): offset at u."""
    if d < 1e-9:
        return 0.0
    R = (L * L + d * d) / (4 * d)
    if u <= 0:
        return 0.0
    if u >= L:
        return d
    if u <= L / 2:
        return R - math.sqrt(max(R * R - u * u, 0.0))
    return d - (R - math.sqrt(max(R * R - (L - u) ** 2, 0.0)))


def sheath_path(j, side):
    """Sampled centreline (forearm frame) of one forearm sheath, from its drum stop to its mount socket,
    plus the moves (y0, y1, dx, dz, bend radius)."""
    a = FA[j]
    c, r = a["col"], a["row"]
    xc, yr = COLS[c], ROWS[r]
    dz = drum_z()
    ln = a[side]
    x0 = xc + (DRUM_R if side == "R" else -DRUM_R)
    z0 = dz["zF"] if side == "R" else dz["zE"]
    y0 = yr + STOP_Y[1]
    tx, tz = ln["target"]
    moves = []
    yA, yB, yC, yE = Y_A0, Y_A0 + FRONT["A"], Y_A0 + FRONT["A"] + FRONT["B"], Y_BACK - FRONT["lead"]
    if side == "R":
        lx, lz = xc + LANE_DX + SUBX[ln["sub"]], TRAY_Z[ln["tray"]]
        desc = tz < 0
        if r == 0:
            moves.append((yA, yB, lx, tz if desc else lz))
        else:
            moves.append((y0, y0 + RISE_L, lx, lz))
            if desc:
                moves.append((yA, yB, lx, tz))
        if j == "wrist_flex":
            moves.append((yB, yE, tx, tz))
        else:
            moves.append((yB, yC, tx, tz if desc else lz))
            if not desc:
                moves.append((yC, yE, tx, tz))
    else:
        gx, gz = xc - DRUM_R + ln["dx"], L_TRAY_Z[ln["level"]]
        moves.append((y0 if r else yA, (y0 if r else yA) + RISE_L, gx, gz))
        moves.append((yB, yC, tx, gz))
        moves.append((yC, yE, tx, tz))
    pts = []
    radii = []
    cur = (x0, z0)
    states = []
    for (m0, m1, mx, mz) in moves:
        d = math.hypot(mx - cur[0], mz - cur[1])
        L = m1 - m0
        radii.append(round((L * L + d * d) / (4 * d), 2) if d > 1e-6 else 1e9)
        states.append((m0, m1, cur, (mx, mz), d))
        cur = (mx, mz)
    y = y0
    while y <= Y_SOCK + 1e-6:
        x, z = x0, z0
        for (m0, m1, (cx_, cz_), (mx, mz), d) in states:
            if y >= m1:
                x, z = mx, mz
            elif y > m0:
                f = s_profile(y - m0, m1 - m0, d) / d if d > 1e-9 else 0.0
                x, z = cx_ + (mx - cx_) * f, cz_ + (mz - cz_) * f
                break
            else:
                break
        pts.append((round(x, 3), round(y, 3), round(z, 3)))
        y += 1.0
    return pts, moves, radii


def route_forearm_sheaths():
    out = []
    for j in sorted(FA, key=lambda k: FA[k]["slot"]):
        for side in ("R", "L"):
            pts, moves, radii = sheath_path(j, side)
            ln = FA[j][side]
            out.append({"name": "fa_%s_%s" % (j, ln["role"]), "actuator": j, "side": side, "slot": FA[j]["slot"] + 1,
                        "points": [["forearm", list(p)] for p in pts[::2] + [pts[-1]]],
                        "min_bend_radius_mm": min(radii), "_pts": pts})
    return out


def check_forearm_sheaths(sheaths):
    """Sheath-sheath clearance on common y stations, sheath-drum and sheath-stop clearance, bend radii."""
    import collections
    by_y = collections.defaultdict(list)
    for i, s in enumerate(sheaths):
        for p in s["_pts"]:
            by_y[round(p[1], 1)].append((i, p))
    worst = (99, None)
    bad = []
    for y, lst in by_y.items():
        for a in range(len(lst)):
            for b in range(a + 1, len(lst)):
                (i, p), (k, q) = lst[a], lst[b]
                if i == k:
                    continue
                d = math.hypot(p[0] - q[0], p[2] - q[2])
                if d < worst[0]:
                    worst = (d, (sheaths[i]["name"], sheaths[k]["name"], y))
                if d < 2 * SH_R + 0.05:
                    bad.append((round(d, 2), sheaths[i]["name"], sheaths[k]["name"], y))
    dz = drum_z()
    hits = []
    for s in sheaths:
        a = FA[s["actuator"]]
        for (x, y, z) in s["_pts"]:
            for (dx_, dy_) in motor_slots():
                if dx_ == COLS[a["col"]] and dy_ == ROWS[a["row"]] and y < dy_ + STOP_Y[1] + 0.5:
                    continue
                if math.hypot(x - dx_, y - dy_) < DRUM_R + 2.0 + SH_R + 0.3 and z < dz["upper"]["top"] + SH_R + 0.3:
                    hits.append((s["name"], "drum", round(x, 1), round(y, 1), round(z, 1)))
                    break
                for sx in (-1, 1):
                    zz = dz["zF"] if sx > 0 else dz["zE"]
                    if abs(x - (dx_ + sx * DRUM_R)) < 2.1 + SH_R + 0.2 and dy_ + STOP_Y[0] - 0.5 < y < dy_ + STOP_Y[1] + 0.5 \
                            and abs(z - zz) < 2.1 + SH_R + 0.2 and not (dx_ == COLS[a["col"]] and dy_ == ROWS[a["row"]]):
                        hits.append((s["name"], "stop", round(x, 1), round(y, 1), round(z, 1)))
    radii = min(s["min_bend_radius_mm"] for s in sheaths)
    bad.sort()
    return {"min_sheath_gap_mm": round(worst[0] - 2 * SH_R, 3), "closest": worst[1], "overlaps": bad[:20],
            "n_overlaps": len(bad), "drum_or_stop_hits": hits[:20], "n_hits": len(hits), "min_bend_radius_mm": radii}


# ------------------------------------------------------------------ smooth bare-channel paths
def bezier(p0, d0, p3, d3, n=8, k0=0.45, k3=0.35, min0=0.0):
    """Cubic from p0 leaving along d0 to p3 arriving along d3 (unit vectors); n segments, end points kept."""
    L = dist(p0, p3)
    p1 = add(p0, d0, max(k0 * L, min0))
    p2 = add(p3, d3, -k3 * L)
    out = []
    for i in range(n + 1):
        t = i / n
        a, b, c, e = (1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3
        out.append(tuple(round(a * p0[j] + b * p1[j] + c * p2[j] + e * p3[j], 4) for j in range(3)))
    return out


def polyline_bends(pts):
    """(total turn in degrees, smallest local bend radius) of a polyline."""
    tot, rmin = 0.0, 1e9
    for i in range(1, len(pts) - 1):
        u, v = sub(pts[i], pts[i - 1]), sub(pts[i + 1], pts[i])
        lu, lv = math.sqrt(dot(u, u)), math.sqrt(dot(v, v))
        if lu < 1e-9 or lv < 1e-9:
            continue
        c = max(-1.0, min(1.0, dot(u, v) / (lu * lv)))
        a = math.acos(c)
        tot += a
        if a > 1e-4:
            rmin = min(rmin, min(lu, lv) / (2 * math.sin(a / 2)))
    return math.degrees(tot), rmin


# ------------------------------------------------------------------ carpal
NOSE_X = 12.2         # half width of the palm nose / carpal throat (ribbon x <= 11)
RIB_Z = 4.4           # half height of the nose / throat (ribbon rows |z| <= 3)
COL_X, COL_Z = 4.6, 12.2   # column plates
FY = -YD              # flexion axis y in the carpal frame
TH_RADIAL = {}        # thumb tendons that cross the flexion axis beside the hinge: key -> (p36, p40) carpal
THUMB_EXT = {}        # those lines' thumb-base guide extensions: key -> (start, guide entry), thumb-base frame


def build_carpal():
    p = Part("carpal")
    p.box("ColumnPlate", (-COL_X, COL_X), (KY0, KY1 + 0.2), (-COL_Z, COL_Z))
    p.box("TwistBody", (-NOSE_X, NOSE_X), (KY1, KY2 + 0.2), (-12.4, 12.4))
    p.box("Throat", (-NOSE_X, NOSE_X), (KY2, KY3), (-RIB_Z, RIB_Z))
    # deviation lugs about z (pressed pin), with the two deviation pulley grooves on the top lug
    for s, tag in ((1, "Top"), (-1, "Bot")):
        z0, z1 = sorted((s * DEV_LUG_C[0], s * DEV_LUG_C[1]))
        p.cyl("DevLug" + tag, (0, 0, (z0 + z1) / 2), "+z", LUG_R, z1 - z0)
        p.box("DevLugArm" + tag, (-5.0, 5.0), (0, 16.0), (z0, z1))
        zb = (12.0, DEV_LUG_C[0] + 0.1) if s > 0 else (-DEV_LUG_C[0] - 0.1, -12.0)
        p.box("DevLugBridge" + tag, (-5.0, 5.0), (KY1, 16.0), zb)
        zr = s * (DEV_LUG_C[1] + RACE_BOSS[1] * 2.25 / 2)
        p.cyl("DevRaceBoss" + tag, (0, 0, zr), "+z", 2.2, RACE_BOSS[1] * 2.25)
    # flexion tines about x (683ZZ), webs back to the body, wrist-flexor fairleads
    for s, tag in ((1, "R"), (-1, "L")):
        x0, x1 = sorted((s * LUGC(s)[0], s * LUGC(s)[1]))
        p.cyl("FlexTine" + tag, ((x0 + x1) / 2, FY, 0), "+x", 5.6, x1 - x0)   # 683ZZ: 2 mm wall
        if s > 0:                           # edge break on the outer rim: thumb abduction span at 80 deg
            p.torus("FlexTineEdgeR", (x1, FY, 0), "+x", 5.6, 1.0, "cut")
        # radial arm kept low on the dorsal side: the thumb abduction spans pass over it
        p.box("FlexTineArm" + tag, (x0, x1), (FY - 16.0, FY), (-6.0, 3.5 if s > 0 else 6.0))
        xw0, xw1 = sorted((s * (NOSE_X - 0.2), s * (LUGC(s)[0] + 0.1)))
        p.box("FlexWeb" + tag, (xw0, xw1), (KY2 - 10.0, FY - 9.3), (-5.0, 5.0))
    for role in ("F", "E"):                 # wrist-tendon fairleads, both on the ulnar side
        xf0, xf1 = sorted((-(NOSE_X - 0.2), WGX[role] - 1.9))
        zf = WZS[role] * WRIST_R
        p.box("Fairlead" + role, (xf0, xf1), (KY2 - 12.0, FY - 10.8), (zf - 1.9, zf + 1.9))
    # radial wing that carries the thumb tendons to their crossing beside the hinge
    if TH_RADIAL:
        xs = [v[1][0] for v in TH_RADIAL.values()] + [v[0][0] for v in TH_RADIAL.values()]
        zs = [v[1][2] for v in TH_RADIAL.values()] + [v[0][2] for v in TH_RADIAL.values()]
        zr = (min(min(zs) - 2.0, -5.0), max(max(zs) + 2.0, 5.0))
        y0w, y1w = min(v[0][1] for v in TH_RADIAL.values()) - 2.0, max(v[1][1] for v in TH_RADIAL.values())
        p.box("ThumbWing", (NOSE_X - 0.2, max(xs) + 2.0), (min(y0w, KY2 - 10.0), y1w), zr)
    # bosses round the bare channels of the lines that leave the column for their own guides
    for k, pts in bare_chains("carpal").items():
        if k in CARPAL_PATH:
            channel_wall(p, k, pts, CH_R + 1.0)
    # ---- cuts
    p.cyl("DevPinBore", (0, 0, 0), "+z", BRGW["d"] / 2 - PRESS, 2 * DEV_LUG_C[1] + 2.0, "cut")
    for s, tag in ((1, "Top"), (-1, "Bot")):    # half pin: through the forearm tine bearing into the lug
        p.place("hw_pin_3x8", "DevHalfPin" + tag, (0, 0, s * (DEV_LUG_F[1] - 4.0)), [0, 0, -s], 12.0)
    for s, tag in ((1, "R"), (-1, "L")):
        p.bearing_pocket("FlexBearing" + tag, (s * LUGC(s)[0], FY, 0), [s, 0, 0], BRGW)
        p.cyl("FlexPinSkin" + tag, (s * (LUGC(s)[0] + LUGC(s)[1]) / 2, FY, 0), "+x", BRGW["d"] / 2 + SKIN,
              LUGC(s)[1] - LUGC(s)[0] + 2.0, "cut")
    # palm lugs swing inside: clear their envelope (radius LUG_R + 0.5) from the webs and arms
    for s in (1, -1):
        x0, x1 = sorted((s * (LUGP(s)[0] - 0.5), s * (LUGP(s)[1] + 0.5)))
        p.cyl("PalmLugClear%s" % ("R" if s > 0 else "L"), ((x0 + x1) / 2, FY, 0), "+x", LUG_R + 0.5, x1 - x0, "cut")
    for k, pts in bare_chains("carpal").items():
        channel_pipe(p, k, pts)
    cut_funnels(p)
    # deviation pulley grooves and the two loop-end crimp pockets
    for role, zg in (("F", DEV_GROOVES[0]), ("E", DEV_GROOVES[1])):
        p.torus("DevGroove" + role, (0, 0, zg), "+z", WRIST_R - LINE_R + GROOVE_R, GROOVE_R, "cut")
        sx = 1 if role == "F" else -1
        channel(p, "DevTerm" + role, (-sx * 0.4, WRIST_R, zg), (sx * 2.6, WRIST_R, zg))
        p.box("DevCrimpPocket" + role, tuple(sorted((sx * 2.4, sx * 5.6))), (WRIST_R - 1.15, WRIST_R + 1.15),
              (zg - 1.15, zg + 1.15), "cut")
    PARTS[p.name] = p
    return p


# ------------------------------------------------------------------ forearm mount
def build_forearm_mount():
    p = Part("forearm_mount")
    xs = [abs(g["sock"][0]) for g in WSLOT.values()] + [abs(v[0]) for v in WRIST_SOCK.values()] + \
        [abs(v[0]) for v in DEV_SOCK.values()]
    bx = max(max(xs) + 2.4, FLANGE["x"])
    zlo = min(min(g["sock"][1] for g in WSLOT.values()), min(v[1] for v in WRIST_SOCK.values())) - 2.4
    p.box("SocketBlock", (-bx, bx), (Y_BACK, Y_SOCK + 0.2), (min(zlo, -FLANGE["z"]), FLANGE["z"]))
    p.box("TwistBlock", (-bx, bx), (Y_SOCK, Y_COLB + 0.2), (-12.9, 12.9))
    p.box("ColumnPlate", (-COL_X, COL_X), (Y_COLB, Y_COLF), (-COL_Z, COL_Z))
    for s, tag in ((1, "Top"), (-1, "Bot")):
        z0, z1 = sorted((s * 12.8, s * DEV_LUG_F[1]))
        p.box("TineRoot" + tag, (-bx, bx), (Y_SOCK, YD - 9.3), (z0, z1))
        t0, t1 = sorted((s * DEV_LUG_F[0], s * DEV_LUG_F[1]))
        p.cyl("DevTine" + tag, (0, YD, (t0 + t1) / 2), "+z", 6.0, t1 - t0)
        p.box("DevTineArm" + tag, (-6.0, 6.0), (YD - 9.5, YD), (t0, t1))
    # ---- cuts
    for s, tag in ((1, "Top"), (-1, "Bot")):
        p.bearing_pocket("DevBearing" + tag, (0, YD, s * DEV_LUG_F[0]), [0, 0, s], BRGW)
        p.cyl("DevPinSkin" + tag, (0, YD, s * (DEV_LUG_F[0] + DEV_LUG_F[1]) / 2), "+z", BRGW["d"] / 2 + SKIN,
              DEV_LUG_F[1] - DEV_LUG_F[0] + 2.0, "cut")
    # carpal lugs swing between the tines
    for s, tag in ((1, "Top"), (-1, "Bot")):
        z0, z1 = sorted((s * (DEV_LUG_C[0] - 0.5), s * (DEV_LUG_C[1] + 0.5)))
        p.cyl("CarpalLugClear" + tag, (0, YD, (z0 + z1) / 2), "+z", LUG_R + 0.5, z1 - z0, "cut")
    mount_sockets(p)
    # extensor springs, seated against the front end of their sockets, shown at the preload length
    for key in sorted(WSLOT):
        if key.endswith("_E"):
            sx, sz = WSLOT[key]["sock"]
            p.place("hw_spring", "spring_" + key, (sx, Y_SOCK - SPRING_SHOWN / 2, sz), "+y", 40.0)
    for k, (sx, sz) in (("wrist_flex_E", WRIST_SOCK["E"]), ("wrist_dev_E", DEV_SOCK["E"])):
        p.place("hw_spring", "spring_" + k, (sx, Y_SOCK - SPRING_SHOWN / 2, sz), "+y", 40.0)
    for k, pts in bare_chains("forearm_mount").items():
        channel_pipe(p, k, pts)
    cut_funnels(p)
    for sx in (-1, 1):
        for sz in (-1, 1):
            p.cyl("M3Hole_%d_%d" % (sx, sz), (sx * M3_BOLT[0], Y_BACK + 6.0, sz * M3_BOLT[1]), "+y", 1.7,
                  13.0, "cut")
    PARTS[p.name] = p
    return p


def mount_sockets(p):
    """Sheath sockets (flexor lines) and spring sockets (extensor lines) in the back of the mount."""
    for key in sorted(WSLOT):
        g = WSLOT[key]
        sx, sz = g["sock"]
        r = SPRING_R if key.endswith("_E") else SH_CH_R
        channel(p, "Sock_" + key, (sx, Y_BACK - 1.0, sz), (sx, Y_SOCK, sz), r)
    for role, (sx, sz) in WRIST_SOCK.items():
        r = SPRING_R if role == "E" else SH_CH_R
        channel(p, "Sock_wrist_flex_" + role, (sx, Y_BACK - 1.0, sz), (sx, Y_SOCK, sz), r)
    for role, (sx, sz) in DEV_SOCK.items():
        r = SPRING_R if role == "E" else SH_CH_R
        channel(p, "Sock_wrist_dev_" + role, (sx, Y_BACK - 1.0, sz), (sx, Y_SOCK, sz), r)


# ------------------------------------------------------------------ palm
FAN_Y = 16.0          # tendons leave the nose straight until here (clear of the wrist pulley sweep)
BARE = {}             # part -> list of (label, p0, p1): bare tendon channels made by plan_routes
PALM_STOPS = {}       # key -> (stop, sheath direction): palm sheath stops (ring / little)
PALM_STOP_X = {"ring": -8.5, "little": -24.0}


FUNNEL_RUN = 0.1 / 0.7    # the 45-degree lip runs on to r CH_R - 0.1, crossing the bore wall instead of meeting it tangent
FUNNELS = {}          # part -> list of (label, face point, inward unit vector)


def funnel(part, label, face, u_in):
    FUNNELS.setdefault(part, []).append((label, face, u_in))


def cut_funnels(p):
    """45-degree countersink at every guide hole where a free tendon span starts (the span swings with
    the joint; the lip keeps the bend off a sharp edge)."""
    for label, face, u in FUNNELS.get(p.name, []):
        p.cone("Funnel_" + label, add(face, u, -0.3), add(face, u, 0.7 + FUNNEL_RUN), 1.3, CH_R - 0.1, "cut")


def bare(part, label, pts):
    for i in range(len(pts) - 1):
        BARE.setdefault(part, []).append(("%s_%d" % (label, i + 1), pts[i], pts[i + 1]))


def build_palm():
    p = Part("palm")
    _, f2, _, face = uj_derived(UJ)
    # ---- wrist end: nose guide plate, flexion lugs (pressed pin) carrying the wrist pulleys
    p.box("Nose", (-NOSE_X, NOSE_X), (G_NEAR, FAN_Y + 1.0), (-RIB_Z, RIB_Z))
    p.box("CarpalBlock", (-28, 19), (7.5, 30), (-8.5, 8.5))
    # the wrist tendons straight spans sweep past the palm here: keep the palm out of them
    for role in ("F", "E"):
        x0, x1 = WGX[role] - 1.4, WGX[role] + 1.4
        z0, z1 = sorted((0.0, WZS[role] * 12.0))
        p.box("WristTendonClear" + role, (x0, x1), (0, FAN_Y), (z0, z1), "cut")
    for s, tag in ((1, "R"), (-1, "L")):
        x0, x1 = sorted((s * LUGP(s)[0], s * LUGP(s)[1]))
        p.cyl("FlexLug" + tag, ((x0 + x1) / 2, 0, 0), "+x", LUG_R, x1 - x0)
        if s > 0:                               # radial lug: no tendon, arm palmar (thumb lines dorsal)
            p.box("FlexLugArmR", (x0, x1), (0, 12.0), (-8.5, 0.0))
        else:                                   # ulnar lug: each groove's half has its arm on the side
            xm = (WGX["F"] + WGX["E"]) / 2      # its own tendon never reaches
            for role, (a0, a1) in (("F", (x0, xm)), ("E", (xm, x1))):
                z0, z1 = sorted((0.0, -WZS[role] * 8.5))
                p.box("FlexLugArmL" + role, (a0, a1), (0, 12.0), (z0, z1))
        p.cyl("FlexRaceBoss" + tag, (s * (LUGP(s)[1] + RACE_BOSS[1] * 2.25 / 2), 0, 0), "+x", 2.2,
              RACE_BOSS[1] * 2.25)
    heads = {}
    for d in ("index", "middle"):
        mx, my = MCP[d]
        bx, by = MC_BASE[d]
        p.bone("MC_%s_Shaft" % d, (bx, by, 0), (mx, my - face - 4, 0), 5.5, 4.2)
        h0 = DIGITS[d]["pp"][2] / 2 - 1.3
        p.fork_parent(UJ, mx, my, neck=finger_neck(d), eyelets=eyelet_heights(h0))
    p.box("PalmWeb", (6, 24), (29, 80), (-2.5, 2.5))
    for d in ("ring", "little"):
        bx, by = CMC_HINGE[d]
        p.box("CMC_%s_Block" % d, (bx - 7.5, bx + 7.5), (29.5, by), (-6.5, 6.5))
        p.clevis(bx, by, 13.0, 5.0)
    x, y, z, cb, w = thumb_mount()
    p.rod("ThumbBoss", add(cb, w, 10.6), add(cb, w, 27.0), 6.5)
    # bosses round every bare channel and palm sheath stop (merge into the body where they run inside it)
    for k, pts in bare_chains("palm").items():
        channel_wall(p, k, pts, CH_R + 0.9)
    # one pad per side holds every ring/little sheath stop on that side. Separate r 2.1 bosses at
    # 3.3 mm pitch overlap almost parallel, and the kernel fails on their long, near-tangent seams
    # (non-manifold edges, then an invalid solid). Separate per-digit pads would leave a 0.6 mm slit.
    pads = {}
    for key, (stop, u) in sorted(PALM_STOPS.items()):
        for pt in (add(stop, u, -2.0), add(stop, u, 6.5)):
            pads.setdefault(key[-1], []).append(pt)
    for role, pts in sorted(pads.items()):
        lo = [min(q[i] for q in pts) - SH_BOSS_R for i in range(3)]
        hi = [max(q[i] for q in pts) + SH_BOSS_R for i in range(3)]
        p.box("StopPad" + role, (lo[0], hi[0]), (lo[1], hi[1]), (lo[2], hi[2]))
    # round over the nose face's palmar and dorsal edges (r 1.2): the ribbon bends over them at the
    # flexion limits
    ze, rr = RIB_Z + 0.2, 1.2
    for sg, tag in ((1, "Dorsal"), (-1, "Palmar")):
        z0, z1 = sorted((sg * (ze - rr), sg * (ze + 0.6)))
        p.box("NoseEdgeCut" + tag, (-NOSE_X, NOSE_X), (G_NEAR - 0.2, G_NEAR + rr), (z0, z1), "cut")
        p.cyl("NoseEdgeRound" + tag, (0, G_NEAR + rr, sg * (ze - rr)), "+x", rr, 2 * NOSE_X)
    # ---- cuts
    for s, tag in ((1, "R"), (-1, "L")):
        p.cyl("FlexPinBore" + tag, (s * sum(LUGP(s)) / 2, 0, 0), "+x", BRGW["d"] / 2 - PRESS,
              LUGP(s)[1] - LUGP(s)[0] + 1.2, "cut")
        p.place("hw_pin_3x8", "FlexHalfPin" + tag, (s * (LUGC(s)[1] - 4.0), 0, 0), [-s, 0, 0], 12.0)
    for d in ("index", "middle"):
        p.fork_parent_cut(UJ, *MCP[d])
    for d in ("ring", "little"):
        bx, by = CMC_HINGE[d]
        a, s = HINGES[d + "_cmc"]
        half = (TONGUE + SLOT_CLEAR) / 2
        p.box("CMC_%s_Slot" % d, (bx - half, bx + half), (by - s, by + 6.5), (-9, 9), "cut")
        p.cyl("CMC_%s_PinSkin" % d, (bx, by, 0), "+x", PIN + SKIN, 15.0, "cut")
        for sx, tg in ((-1, "L"), (1, "R")):
            p.bearing_pocket("CMC_%s_Bearing%s" % (d, tg), (bx + sx * half, by, 0), [sx, 0, 0], BRG)
    p.rod("ThumbSocket", add(cb, w, THUMB_SOCK[0]), add(cb, w, THUMB_SOCK[1]), 3.5, "cut")
    for k, pts in bare_chains("palm").items():
        channel_pipe(p, k, pts)
    cut_funnels(p)
    for key, (stop, u) in sorted(PALM_STOPS.items()):
        channel(p, "Stop_" + key, stop, add(stop, u, 7.0), SH_CH_R)
    for d in ("index", "middle"):
        mx, my = MCP[d]
        h0 = DIGITS[d]["pp"][2] / 2 - 1.3
        head_guides(p, "palm", mx, my, h0, d.capitalize())
    for role, tag in (("F", "Flexor"), ("E", "Extensor")):
        xw = WGX[role]
        p.torus("WristPulleyGroove" + tag, (xw, 0, 0), "+x", WRIST_R - LINE_R + GROOVE_R, GROOVE_R, "cut")
        # each wrist tendon arrives at the front of its pulley and runs on into its lug arm to a crimp
        # pocket that opens to the nearer lug face (flexor: outer, extensor: inner)
        zdir = -WZS[role]
        channel(p, "WristTerm" + tag, (xw, WRIST_R, -zdir * 0.4), (xw, WRIST_R, zdir * 2.6))
        x_face = -(LUGP(-1)[1] + 0.6) if role == "F" else -(LUGP(-1)[0] - 0.6)
        x_in = xw - 0.3 * (1 if x_face > xw else -1)    # not on the groove torus's mid-plane
        p.box("WristCrimpPocket" + tag, tuple(sorted((x_in, x_face))), (WRIST_R - 1.15, WRIST_R + 1.15),
              tuple(sorted((zdir * 2.4, zdir * 5.6))), "cut")
    a_, b_ = thumb_set_screw()
    p.rod("ThumbSetScrew", a_, b_, 1.25, "cut")
    # nothing of the palm in front of the nose face (channel bosses end flush): the ribbon bends over
    # the face's funnels at full flexion / extension
    p.box("NoseFaceTrim", (-NOSE_X, NOSE_X), (-6.0, G_NEAR), (-RIB_Z - 2.0, RIB_Z + 2.0), "cut")
    # seat for the palmar underside of the thumb-base guide block (its flexor guides hang below the
    # fork): a slab of rods along the thumb axis, 0.5 mm clear of the block
    Tt = SPEC_T["thumb_base"]
    _, _, _, face_t = uj_derived(UJ)
    zp_t, _ = eyelet_heights(DIGITS["thumb"]["mc"][2] / 2 - 1.3)
    zc = zp_t - 1.6 + 1.2
    for i, xl in enumerate([-6.7 + 1.2 * k for k in range(11)]):
        p.rod("ThumbBaseSeat%d" % i, apply(Tt, (xl, -face_t - 8.7, zc)), apply(Tt, (xl, -face_t + 0.4, zc)), 1.8, "cut")
    PARTS[p.name] = p


# ------------------------------------------------------------------ routing
CMC_GUIDES = {}
PART_OF = {"forearm": "forearm_mount", "carpal": "carpal", "palm": "palm"}


def thumb_radial(key):
    return key.startswith("thumb_") and (key.endswith("_E") or key.startswith("thumb_cmc_abd"))


def plan_routes(finger_routes, thumb_routes, mc_data, thumb_pts):
    """All 48 tendons: pass lines from their mount socket through the wrist column, carpal twist, flexion
    ribbon and palm fan to their link channels (ring / little continue in a short sheath across the CMC);
    wrist lines to their pulleys. Fills TENDONS, SHEATHS (hand and forearm), BARE and the wrist slot tables."""
    fo, fo2, a, face = uj_derived(UJ)
    T = SPEC_T
    Y = [0.0, 1.0, 0.0]
    tail, target, arrive, sheath = {}, {}, {}, {}
    for d in FINGERS:
        r, meta = finger_routes[d]
        zp, zd = eyelet_heights(meta["h0"])
        parent = "palm" if d in ("index", "middle") else d + "_mc"
        mx, my = MCP[d] if d in ("index", "middle") else mc_data[d][0]
        yb, yf = my - face - 7.0, my - face
        heads = {}
        for jn, k in ((d + "_mcp_flex", 0), (d + "_pip", -1), (d + "_dip", 1)):
            for role, z in (("F", zp), ("E", zd)):
                xr = mx + (k if role == "F" else -k) * SHEATH_PITCH
                heads["%s_%s" % (jn, role)] = ([(parent, (xr, yb, z)), (parent, (xr, yf, z))] + r[(jn, role)], k)
        ax, az = ABD_ANCHOR
        for role, s in (("F", -1), ("E", 1)):
            pts = [(parent, (mx + s * ax, yb, az)), (parent, (mx + s * ax, yf, az)),
                   (d + "_cross", (s * ax, -UJ["c"], az)), (d + "_cross", (s * ax, UJ["c"], az)),
                   (d + "_cross", (0, UJ["c"], az))]
            heads["%s_mcp_abd_%s" % (d, role)] = (pts, "abd")
        for key, (pts, k) in heads.items():
            tail[key] = pts
            role = key[-1]
            if parent == "palm":
                target[key], arrive[key] = pts[0][1], Y
            else:
                entry, stop = mc_data[d][2][(k, role)]
                sheath[key] = [None, None, entry, stop, parent, apply(T[parent], entry), k]
        if parent != "palm":
            # palm sheath stops in two rows (dorsal: extensors; palmar: flexors, as they leave the ribbon)
            # at 3 mm pitch, in the order of the metacarpal entries they feed, so the short CMC sheaths
            # never cross
            bx, by = CMC_HINGE[d]
            mine = [kk for kk in sheath if kk.startswith(d + "_")]
            for zs, sel in ((9.5, [kk for kk in mine if kk.endswith("_E")]),
                            (-9.5, [kk for kk in mine if kk.endswith("_F")])):
                sel.sort(key=lambda kk: sheath[kk][5][0])
                xc = PALM_STOP_X[d]
                for i, kk in enumerate(sel):
                    S = (round(xc + 3.3 * (i - (len(sel) - 1) / 2), 3), by - 9.0, zs)
                    u = norm(sub(sheath[kk][5], S))
                    sheath[kk][0], sheath[kk][1] = S, u
                    target[kk], arrive[kk] = S, u
        if d in CMC_HINGE:
            j = JOINTS[d + "_cmc"]
            bx, by = CMC_HINGE[d]
            for role, z in (("F", -1), ("E", 1)):
                key = "%s_cmc_%s" % (d, role)
                stop = (bx, by - j["d_p"] - 6.0, z * j["h"])
                mouth = (bx, by - j["d_p"], z * j["h"])
                target[key], arrive[key] = stop, Y
                tail[key] = [("palm", stop), ("palm", mouth), (d + "_mc", (0, j["h"], 0.0))]
                bare("palm", "Cmc_%s" % key, [stop, add(mouth, [0, 0.4, 0])])
    r, meta = thumb_routes
    ty = [round(v, 6) for v in THUMB_Y]
    for jn, k in (("thumb_cmc_flex", 0), ("thumb_mcp", -1), ("thumb_ip", 1)):
        for role in ("F", "E"):
            key = "%s_%s" % (jn, role)
            tail[key] = thumb_pts[(k, role)] + r[(jn, role)]
    for role, s in (("F", -1), ("E", 1)):
        ax, az = ABD_ANCHOR
        tail["thumb_cmc_abd_" + role] = thumb_pts[("abd", role)] + [
            ("thumb_cross", (s * ax, -UJ["c"], az)), ("thumb_cross", (s * ax, UJ["c"], az)),
            ("thumb_cross", (0, UJ["c"], az))]
    for key in [k for k in tail if k.startswith("thumb_")]:
        target[key], arrive[key] = apply(T["thumb_base"], tail[key][0][1]), ty
    # ---- column / ribbon assignment (ordered by the direction of each line's palm target)
    order = {k: math.degrees(math.atan2(v[0], max(v[1], 1.0))) for k, v in target.items()}
    pass_joints = sorted({k[:-2] for k in tail})
    kind = assign_wrist(order, pass_joints)
    # ---- thumb lines that cross the flexion axis beside the hinge (straight on to their guides)
    for key in tail:
        if thumb_radial(key):
            e = target[key]
            # extend the thumb-base guide back along the thumb axis to where it passes closest to the
            # flexion axis, so the free span across the wrist stays short and close to the axis
            ex = (ty[1] * e[1] + ty[2] * e[2]) / (ty[1] ** 2 + ty[2] ** 2)
            ex = max(0.0, ex)
            c0, p0 = tail[key][0]
            start = (p0[0], round(p0[1] - ex, 3), p0[2])
            tail[key] = [(c0, start)] + tail[key]
            THUMB_EXT[key] = (start, p0)
            pts = []
            for yc in (-18.0, -14.0):
                t = (e[1] - yc) / ty[1]
                q = add(e, ty, -t)
                pts.append((round(q[0], 3), round(q[1] - YD, 3), round(q[2], 3)))
            TH_RADIAL[key] = tuple(pts)
    # ---- palm fan: every pass line from the nose to its palm target, then pushed apart
    fan = {}
    for key in sorted(tail):
        if thumb_radial(key):
            continue
        g = WSLOT[key]
        xr, zr = g["rib"]
        e0 = (xr, G_NEAR + PLATE_T, zr)
        tgt = target[key]
        if tgt[0] < xr - 1.0 or tgt[1] < FAN_Y + 6.0:   # ulnar-going, or a near target: fan right away
            fan[key] = bezier(e0, Y, tgt, arrive[key], n=14, k0=0.4, k3=0.3, min0=5.0)
        else:
            f0 = (xr, FAN_Y, zr)
            fan[key] = [e0] + bezier(f0, Y, tgt, arrive[key], n=12, k0=0.45, k3=0.35, min0=8.0)
    FAN_REPORT.update(relax_fan(fan, obstacles=palm_obstacles()))
    # ---- carpal: the thumb lines that cross beside the hinge and the two wrist lines leave the column
    # for their own guides; push them apart from each other and from the ribbon lines (held fixed)
    grp = {}
    for key in sorted(tail):
        g = WSLOT[key]
        (xc, zc) = g["col"]
        if thumb_radial(key):
            p36, p40 = TH_RADIAL[key]
            grp[key] = densify([(xc, KY0, zc), (xc, KY1, zc), p36])[:] + [p40]
        else:
            grp[key] = [q for c, q in wrist_points(key) if c == "carpal"]
    for role in ("F", "E"):
        cp = [q for c, q in wrist_flex_points(role) if c == "carpal"]
        grp["wrist_flex_" + role] = densify(cp[:-1]) + [cp[-1]]
    moving = [k for k in grp if thumb_radial(k) or k.startswith("wrist_flex")]
    obst = []
    for role, zg in (("F", DEV_GROOVES[0]), ("E", DEV_GROOVES[1])):   # deviation crimp pockets
        sx = 1 if role == "F" else -1
        obst.append(((sx * 2.4, WRIST_R, zg), (sx * 5.6, WRIST_R, zg), 1.63 + CH_R + 0.5))   # 2.3 sq box
    rep = relax_fan(grp, fix0=2, fix1=2, frozen=set(grp) - set(moving), obstacles=obst)
    FAN_REPORT.update({"carpal_" + k: v for k, v in rep.items()})
    for k in moving:
        CARPAL_PATH[k] = grp[k]
    # ---- assemble every pass line
    for key in sorted(tail):
        role = key[-1]
        jn = key[:-2]
        w = wrist_points(key)
        if thumb_radial(key):
            chain = [x for x in w if x[0] == "forearm"] + [("carpal", q) for q in CARPAL_PATH[key]]
        else:
            palm_pts = fan[key]
            chain = w + [("palm", q) for q in palm_pts[1:]]
            pb = palm_pts
            if key.startswith("thumb_"):
                # the thumb guide block is on the thumb base: end the palm channel 1.5 mm short of its
                # entry (a short free span), so the palm's channel bosses stay out of the block
                pb = trim_end(palm_pts, 1.5)
            bare("palm", key, [w[-2][1]] + pb)
        bare("forearm_mount", key, [q for c, q in chain if c == "forearm"])
        bare("carpal", key, [q for c, q in chain if c == "carpal"])
        g = WSLOT[key]
        (xc, zc) = g["col"]
        funnel("forearm_mount", key, (xc, Y_COLF, zc), [0, -1, 0])
        funnel("carpal", key + "_col", (xc, KY0, zc), [0, 1, 0])
        if thumb_radial(key):
            p36, p40 = TH_RADIAL[key]
            funnel("carpal", key + "_rad", p40, norm(sub(p36, p40)))
        else:
            xr, zr = g["rib"]
            funnel("carpal", key + "_rib", (xr, KY3, zr), [0, -1, 0])
            funnel("palm", key, (xr, G_NEAR, zr), [0, 1, 0])
        if key in sheath:
            S, u, entry, stop, parent = sheath[key][:5]
            PALM_STOPS[key] = (S, u)
            SHEATHS.append({"name": key, "kind": "hand", "points": [["palm", r3(S)], [parent, r3(entry)],
                                                                    [parent, r3(stop)]]})
            chains = [chain, tail[key]]
        elif key.startswith("thumb_"):
            chains = [chain + tail[key]]
        else:
            chains = [chain + tail[key]]
        tendon_chains(key, jn, role, chains)
    # ---- wrist lines
    for role in ("F", "E"):
        key = "wrist_flex_" + role
        wf = wrist_flex_points(role)
        pts = [x for x in wf if x[0] == "forearm"] + [("carpal", q) for q in CARPAL_PATH[key]] + [wf[-1],
                                                                    ("palm", (WGX[role], WRIST_R, -WZS[role] * 2.4))]
        bare("forearm_mount", key, [q for c, q in pts if c == "forearm"])
        bare("carpal", key, [q for c, q in pts if c == "carpal"])
        tendon_chains(key, "wrist_flex", role, [pts])
        funnel("carpal", key, pts[-3][1], [0, -1, 0])
        key = "wrist_dev_" + role
        sx = 1 if role == "F" else -1
        pts = dev_points(role) + [("carpal", (sx * 2.4, WRIST_R, DEV_SOCK[role][1]))]
        bare("forearm_mount", key, [q for c, q in pts if c == "forearm"])
        tendon_chains(key, "wrist_dev", role, [pts])
        funnel("forearm_mount", key, (pts[1][1][0], YD - 9.3, pts[1][1][2]), [0, -1, 0])
    JOINTS["wrist_flex"] = {"h": WRIST_R, "d_p": 12.0, "d_c": 0.0, "delta0_deg": 180.0, "plane": "yz",
                            "qmax": LIMITS["wrist_flex"][1], "slot": 0.0, "shoulder": 0.0}
    JOINTS["wrist_dev"] = {"h": WRIST_R, "d_p": 10.0, "d_c": 0.0, "delta0_deg": 180.0, "plane": "yx",
                           "qmax": LIMITS["wrist_dev"][1], "slot": 0.0, "shoulder": 0.0}
    for sh in route_forearm_sheaths():
        SHEATHS.append(dict(sh, kind="forearm"))
    return kind


FAN_REPORT = {}
CARPAL_PATH = {}      # relaxed carpal polylines of the lines that leave the column for their own guides
FAN_GAP = 2 * CH_R + 0.6        # channel centre spacing in the palm fan: 0.6 mm printed wall


def _closest(p1, q1, p2, q2):
    d1, d2, r = sub(q1, p1), sub(q2, p2), sub(p1, p2)
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    c, b = dot(d1, r), dot(d1, d2)
    den = a * e - b * b
    s = min(1.0, max(0.0, (b * f - c * e) / den)) if den > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0:
        t, s = 0.0, min(1.0, max(0.0, -c / a))
    elif t > 1:
        t, s = 1.0, min(1.0, max(0.0, (b - c) / a))
    pa, pb = add(p1, d1, s), add(p2, d2, t)
    return s, t, pa, pb


def densify(pts, step=2.5):
    out = [tuple(pts[0])]
    for a, b in zip(pts[:-1], pts[1:]):
        L = math.sqrt(dot(sub(b, a), sub(b, a)))
        n = max(1, int(math.ceil(L / step)))
        out += [tuple(round(a[c] + (b[c] - a[c]) * k / n, 3) for c in range(3)) for k in range(1, n + 1)]
    return out


def relax_fan(fan, iters=600, fix0=2, fix1=2, frozen=(), obstacles=()):
    """Push the palm fan polylines apart until every pair of different lines keeps FAN_GAP between
    centres. The first fix0 and last fix1 points of each line stay where they are (nose slots, guide
    and stop entries with their arrival direction); a light smoothing keeps the bends gentle."""
    import numpy as np
    keys = sorted(fan)
    pts, owner, free = [], [], []
    segs = []
    for li, k in enumerate(keys):
        base = len(pts)
        for idx, q in enumerate(fan[k]):
            pts.append(q)
            owner.append(li)
            free.append(k not in frozen and fix0 <= idx < len(fan[k]) - fix1)
        segs += [(base + m, base + m + 1) for m in range(len(fan[k]) - 1)]
    X = np.array(pts, float)
    free = np.array(free)
    S = np.array(segs)
    own = np.array(owner)[S[:, 0]]
    I, J = np.triu_indices(len(S), 1)
    keep = own[I] != own[J]
    I, J = I[keep], J[keep]
    worst = 0.0
    for it in range(iters):
        p1, q1, p2, q2 = X[S[I, 0]], X[S[I, 1]], X[S[J, 0]], X[S[J, 1]]
        d1, d2, r = q1 - p1, q2 - p2, p1 - p2
        a = np.einsum("ij,ij->i", d1, d1)
        e = np.einsum("ij,ij->i", d2, d2)
        f = np.einsum("ij,ij->i", d2, r)
        c = np.einsum("ij,ij->i", d1, r)
        b = np.einsum("ij,ij->i", d1, d2)
        den = a * e - b * b
        s = np.where(den > 1e-12, np.clip((b * f - c * e) / np.maximum(den, 1e-12), 0, 1), 0.0)
        t = (b * s + f) / e
        s = np.where(t < 0, np.clip(-c / a, 0, 1), np.where(t > 1, np.clip((b - c) / a, 0, 1), s))
        t = np.clip(t, 0, 1)
        pa, pb = p1 + d1 * s[:, None], p2 + d2 * t[:, None]
        dv = pa - pb
        L = np.linalg.norm(dv, axis=1)
        worst = float(L.min())
        bad = L < FAN_GAP
        any_bad = bool(bad.any())
        u = dv[bad] / np.maximum(L[bad], 1e-6)[:, None]
        push = (0.5 * (FAN_GAP - L[bad]) + 0.02)[:, None] * 0.6
        D = np.zeros_like(X)
        sb, tb = s[bad][:, None], t[bad][:, None]
        np.add.at(D, S[I[bad], 0], u * push * (1 - sb))
        np.add.at(D, S[I[bad], 1], u * push * sb)
        np.add.at(D, S[J[bad], 0], -u * push * (1 - tb))
        np.add.at(D, S[J[bad], 1], -u * push * tb)
        if len(obstacles):
            O0 = np.array([o[0] for o in obstacles], float)
            O1 = np.array([o[1] for o in obstacles], float)
            OC = np.array([o[2] for o in obstacles], float)
            for oi in range(len(obstacles)):
                p1, q1 = X[S[:, 0]], X[S[:, 1]]
                d1 = q1 - p1
                d2 = O1[oi] - O0[oi]
                r = p1 - O0[oi]
                a = np.einsum("ij,ij->i", d1, d1)
                e = float(d2 @ d2)
                f = r @ d2
                c = np.einsum("ij,ij->i", d1, r)
                b = d1 @ d2
                den = a * e - b * b
                s = np.where(den > 1e-12, np.clip((b * f - c * e) / np.maximum(den, 1e-12), 0, 1), 0.0)
                t = (b * s + f) / e
                s = np.where(t < 0, np.clip(-c / a, 0, 1), np.where(t > 1, np.clip((b - c) / a, 0, 1), s))
                t = np.clip(t, 0, 1)
                dv = (p1 + d1 * s[:, None]) - (O0[oi] + d2[None, :] * t[:, None])
                L = np.linalg.norm(dv, axis=1)
                worst = min(worst, float((L - OC[oi] + FAN_GAP).min()))
                bad = L < OC[oi]
                bad = bad & free[S[:, 0]] | bad & free[S[:, 1]]
                if bad.any():
                    any_bad = True
                    u = dv[bad] / np.maximum(L[bad], 1e-6)[:, None]
                    push = ((OC[oi] - L[bad]) + 0.02)[:, None] * 0.6
                    np.add.at(D, S[bad, 0], u * push * (1 - s[bad][:, None]))
                    np.add.at(D, S[bad, 1], u * push * s[bad][:, None])
        if not any_bad:
            break
        X[free] += D[free]
        # smoothing
        Xs = X.copy()
        for k0 in range(len(X)):
            if free[k0]:
                Xs[k0] += 0.08 * ((X[k0 - 1] + X[k0 + 1]) / 2 - X[k0])
        X = Xs
    n = 0
    for k in keys:
        m = len(fan[k])
        fan[k] = [tuple(round(float(v), 3) for v in q) for q in X[n:n + m]]
        n += m
    return {"fan_min_centre_mm": round(worst, 3), "fan_required_mm": round(FAN_GAP, 3), "fan_iters": it + 1}


def extend_thumb_guides():
    p = PARTS["thumb_base"]
    for key, (start, entry) in sorted(THUMB_EXT.items()):
        if start[1] < entry[1] - 0.2:
            p.rod("RadialGuide_" + key, start, entry, CH_R + 0.9, "boss", 0.0)
    for key, (start, entry) in sorted(THUMB_EXT.items()):
        if start[1] < entry[1] - 0.2:
            channel(p, "RadialGuide_" + key, add(start, [0, -0.5, 0]), add(entry, [0, 1.0, 0]))
        p.cone("Funnel_" + key, add(start, [0, -0.3, 0]), add(start, [0, 0.7 + FUNNEL_RUN, 0]), 1.3, CH_R - 0.1, "cut")


def tendon_chains(name, joint, role, chains):
    pts = [[c, r3(p)] for ch in chains for c, p in ch]
    TENDONS.append({"name": name, "joint": joint, "role": role, "points": pts,
                    "chains": [[[c, r3(p)] for c, p in ch] for ch in chains], "sheath_end": "forearm"})


# ------------------------------------------------------------------ forearm frame
END_T = 6.0


def stop_blocks():
    """Per drum: the two sheath stops just in front of it. The R line leaves the lower groove at x+R,
    the L line the upper groove at x-R, both toward the wrist (+y)."""
    dz = drum_z()
    out = []
    for i, (x, y) in enumerate(motor_slots()):
        out.append({"slot": i + 1, "drum": (x, y),
                    "R": {"tangent": (x + DRUM_R, y, dz["zF"]), "mouth": (x + DRUM_R, y + STOP_Y[0], dz["zF"]),
                          "socket_end": (x + DRUM_R, y + STOP_Y[1], dz["zF"])},
                    "L": {"tangent": (x - DRUM_R, y, dz["zE"]), "mouth": (x - DRUM_R, y + STOP_Y[0], dz["zE"]),
                          "socket_end": (x - DRUM_R, y + STOP_Y[1], dz["zE"])}})
    return out


def comb_stations():
    return (Y_A0 + FRONT["A"], Y_A0 + FRONT["A"] + FRONT["B"])


def build_forearm_frame(sheath_pts):
    p = Part("forearm_frame")
    zt, t = DECK["z_top"], DECK["t"]
    y_end = Y_BACK
    yb = min(ROWS[-1] - 14.0, PCB["y_front"] - PCB["l"] - 4.0)
    z_pcb_top = zt - t - MOTOR["len"] - 2.0 - PCB["max_h"] - 1.0
    p.box("EndPlate", (-FLANGE["x"], FLANGE["x"]), (y_end - END_T, y_end), (-FLANGE["z"], FLANGE["z"]))
    p.box("Deck", (-DECK["x"], DECK["x"]), (yb, y_end - END_T + 0.1), (zt - t, zt))
    for s, tag in ((-1, "L"), (1, "R")):
        x0, x1 = sorted((s * DECK["x"], s * (DECK["x"] - 2.5)))
        p.box("SideWall" + tag, (x0, x1), (yb, y_end - 0.1), (z_pcb_top - PCB["t"] - 3.0, 21.0))
    p.box("BackWall", (-DECK["x"], DECK["x"]), (yb, yb + 2.5), (z_pcb_top - PCB["t"] - 3.0, 21.0))
    for k, (hx_, hy_) in enumerate(PCB["holes"]):
        x = -PCB["w"] / 2 + hy_
        y = PCB["y_front"] - hx_
        p.cyl("PcbPost%d" % (k + 1), (x, y, (z_pcb_top + zt - t + 0.5) / 2), "+z", PCB_POST_R, zt - t + 0.5 - z_pcb_top)
        p.box("PostRib%d" % (k + 1), (min(x, math.copysign(DECK["x"] - 1, x)), max(x, math.copysign(DECK["x"] - 1, x))),
              (y - 1.2, y + 1.2), (z_pcb_top, zt - t))
    dz = drum_z()
    for b in stop_blocks():
        x, y = b["drum"]
        p.box("StopR%02d" % b["slot"], (x + DRUM_R - 2.4, x + DRUM_R + 2.4), (y + STOP_Y[0], y + STOP_Y[1]),
              (zt - 0.1, dz["zF"] + 2.6))
        p.box("StopL%02d" % b["slot"], (x - DRUM_R - 2.4, x - DRUM_R + 2.4), (y + STOP_Y[0], y + STOP_Y[1]),
              (zt - 0.1, dz["zE"] + 2.6))
    combs = comb_stations()
    comb_q = []      # per comb station: the sheath points it holds (those above the deck)
    for yc in combs:
        qs = {}
        for name, pts in sorted(sheath_pts.items()):
            q = min(pts, key=lambda v: abs(v[1] - yc))
            if abs(q[1] - yc) < 1.01 and q[2] - SH_R - 0.3 > zt + 0.8:
                qs[name] = q
        comb_q.append(qs)
    for i, yc in enumerate(combs):
        # tall enough to hold its highest sheath with 1.5 mm of material over the hole
        top = max([20.0] + [q[2] + SH_R + 0.3 + 1.5 for q in comb_q[i].values()])
        p.box("Comb%d" % (i + 1), (-DECK["x"] + 2.4, DECK["x"] - 2.4), (yc - 1.5, yc + 1.5), (zt - 0.1, top))
    # hardware seated on the frame: motors under the deck (shaft up through it), split drums on the
    # shafts, the controller under the motors
    dzz = drum_z()
    for b in stop_blocks():
        x, y = b["drum"]
        p.place("hw_n20_motor", "motor_%02d" % b["slot"], (x, y, zt - t), "+z", 40.0)
        p.place("drum_lower", "drumL_%02d" % b["slot"], (x, y, dzz["lower"]["bot"]), "+z", 20.0, "-z")
        p.place("drum_upper", "drumU_%02d" % b["slot"], (x, y, dzz["upper"]["bot"]), "+z", 30.0, "-z")
    p.place("hw_handctl_pcb", "pcb", (0, PCB["y_front"], z_pcb_top - PCB["t"]), "+z", 45.0)
    # ---- cuts
    for b in stop_blocks():
        x, y = b["drum"]
        p.cyl("ShaftHole%02d" % b["slot"], (x, y, zt - t / 2), "+z", MOTOR["boss_r"] + 0.3, t + 2, "cut")
        for sx in (-1, 1):
            p.cyl("MotorScrew%02d%s" % (b["slot"], "L" if sx < 0 else "R"), (x + sx * MOTOR["screw_dx"], y, zt - t / 2),
                  "+z", 0.9, t + 2, "cut")
        for side in ("R", "L"):
            f = b[side]
            channel(p, "Sock%s%02d" % (side, b["slot"]), add(f["mouth"], [0, 1.5, 0]), add(f["socket_end"], [0, 0.6, 0]),
                    SH_CH_R)
            channel(p, "Line%s%02d" % (side, b["slot"]), add(f["mouth"], [0, -0.6, 0]), add(f["mouth"], [0, 2.0, 0]))
    for i, yc in enumerate(combs):
        # sheaths stacked in one column (2.2 mm pitch) share a slot; separate holes would merge
        cols = {}
        for name, q in sorted(comb_q[i].items()):
            cols.setdefault(round(q[0], 2), []).append((q[2], name))
        for x, zs in sorted(cols.items()):
            zs.sort()
            runs, run = [], [zs[0]]
            for z in zs[1:]:
                if z[0] - run[-1][0] < 2 * COMB_R + 0.8:
                    run.append(z)
                else:
                    runs.append(run)
                    run = [z]
            runs.append(run)
            for run in runs:
                tag = run[0][1] if len(run) == 1 else "%s_to_%s" % (run[0][1], run[-1][1])
                for z, name in (run if len(run) == 1 else (run[0], run[-1])):
                    p.cyl("Comb%dHole_%s" % (i + 1, name), (x, yc, z), "+y", COMB_R, 3.2, "cut")
                if len(run) > 1:
                    p.box("Comb%dSlot_%s" % (i + 1, tag), (x - COMB_R + 0.1, x + COMB_R - 0.1), (yc - 1.6, yc + 1.6),
                          (run[0][0], run[-1][0]), "cut")
    for name, pts in sorted(sheath_pts.items()):
        q = pts[-1]
        p.cyl("EndHole_%s" % name, (q[0], y_end - END_T / 2, q[2]), "+y", SH_R + 0.25, END_T + 2, "cut")
    for sx in (-1, 1):
        for sz in (-1, 1):
            p.cyl("M3Insert_%d_%d" % (sx, sz), (sx * M3_BOLT[0], y_end - 2.7, sz * M3_BOLT[1]), "+y",
                  2.0, 5.4, "cut")
    for k, (hx_, hy_) in enumerate(PCB["holes"]):
        x = -PCB["w"] / 2 + hy_
        y = PCB["y_front"] - hx_
        p.cyl("PcbInsert%d" % (k + 1), (x, y, z_pcb_top + 2.5), "+z", 2.0, 5.2, "cut")
    PARTS[p.name] = p
    return z_pcb_top


def drum_z():
    """Heights (z) of the flexor (lower) and extensor (upper) groove centres, and of the drum faces."""
    z0 = DECK["z_top"] + 0.4
    lower = {"bot": z0, "f1": z0 + 0.6, "g": z0 + 0.6 + 2.4, "top": z0 + 0.6 + 2.4 + 2.0}
    upper = {"bot": lower["top"] + 0.1}
    upper["f1"] = upper["bot"] + 0.6
    upper["g"] = upper["f1"] + 2.4
    upper["top"] = upper["g"] + 0.6 + 1.2
    return {"zF": (lower["f1"] + lower["g"]) / 2, "zE": (upper["f1"] + upper["g"]) / 2, "lower": lower,
            "upper": upper}


def build_drums():
    dz = drum_z()
    lo, up = dz["lower"], dz["upper"]
    z0 = lo["bot"]
    # lower half: D bore on the motor shaft, flexor groove, thick clamp flange, hub post for the upper half
    p = Part("drum_lower")
    p.cyl("FlangeBottom", (0, 0, lo["bot"] + 0.3 - z0), "+z", DRUM_R + 2.0, 0.6)
    p.cyl("Groove", (0, 0, (lo["f1"] + lo["g"]) / 2 - z0), "+z", DRUM_R - LINE_R, lo["g"] - lo["f1"] + 0.02)
    p.cyl("ClampFlange", (0, 0, (lo["g"] + lo["top"]) / 2 - z0), "+z", DRUM_R + 2.0, lo["top"] - lo["g"])
    p.cyl("HubPost", (0, 0, (lo["top"] + up["top"]) / 2 - z0), "+z", 2.5, up["top"] - lo["top"])
    bore_d = 6.5      # blind bore: the shaft reaches 6.1 mm into the drum (6.0 left it bottoming out); 0.4 mm spare
    p.cyl("ShaftBore", (0, 0, bore_d / 2), "+z", MOTOR["shaft_r"] + 0.05, bore_d, "cut")
    p.box("ShaftFlat", (MOTOR["shaft_r"] - 0.5, MOTOR["shaft_r"] + 0.5), (-1.3, 1.3), (0, bore_d), "boss")   # inside the r2.5 hub post
    p.cyl("ShaftBoreAgain", (0, 0, 3.0), "+z", 0.01, 0.01, "boss")
    p.ops.pop()
    p.cyl("TendonHole", (0, 0, (lo["f1"] + lo["g"]) / 2 - z0), "+x", 0.5, 2 * DRUM_R + 1, "cut")
    p.cyl("KnotPocket", (DRUM_R - 1.0, 0, (lo["f1"] + lo["g"]) / 2 - z0), "+z", 0.9, 1.2, "cut")
    for i in range(2):
        ang = math.radians(90 + 180 * i)
        p.cyl("ClampTap%d" % (i + 1), (3.6 * math.cos(ang), 3.6 * math.sin(ang), (lo["g"] + lo["top"]) / 2 - z0 + 0.5),
              "+z", 0.8, lo["top"] - lo["g"] + 1.0, "cut")
    PARTS[p.name] = p
    # upper half: bore on the hub post, extensor groove, clamp plate with two arc slots
    q = Part("drum_upper")
    zb = up["bot"]
    q.cyl("FlangeBottom", (0, 0, 0.3), "+z", DRUM_R + 2.0, 0.6)
    q.cyl("Groove", (0, 0, (up["f1"] + up["g"]) / 2 - zb), "+z", DRUM_R - LINE_R, up["g"] - up["f1"] + 0.02)
    q.cyl("ClampPlate", (0, 0, (up["g"] + up["top"]) / 2 - zb), "+z", DRUM_R + 2.0, up["top"] - up["g"])
    q.cyl("HubBore", (0, 0, (up["top"] - zb) / 2), "+z", 2.5 + 0.12, up["top"] - zb + 1, "cut")
    q.cyl("TendonHole", (0, 0, (up["f1"] + up["g"]) / 2 - zb), "+x", 0.5, 2 * DRUM_R + 1, "cut")
    q.cyl("KnotPocket", (DRUM_R - 1.0, 0, (up["f1"] + up["g"]) / 2 - zb), "+z", 0.9, 1.2, "cut")
    for i in range(2):
        for k in range(-3, 4):
            ang = math.radians(90 + 180 * i + 12 * k)
            q.cyl("ClampSlot%d_%d" % (i + 1, k + 4), (3.6 * math.cos(ang), 3.6 * math.sin(ang),
                                                         (up["g"] + up["top"]) / 2 - zb),
                  "+z", 1.15, up["top"] - up["g"] + 1, "cut")
    PARTS[q.name] = q
    return dz


# ------------------------------------------------------------------ hardware (reference bodies)
def build_hardware():
    hw = {}
    p = Part("hw_bearing_682zz")
    p.cyl("Outer", (0, 0, 0), "+z", BRG["D"] / 2, BRG["B"])
    p.cyl("Bore", (0, 0, 0), "+z", BRG["d"] / 2, BRG["B"] + 1, "cut")
    PARTS[p.name] = p
    p = Part("hw_bearing_683zz")
    p.cyl("Outer", (0, 0, 0), "+z", BRGW["D"] / 2, BRGW["B"])
    p.cyl("Bore", (0, 0, 0), "+z", BRGW["d"] / 2, BRGW["B"] + 1, "cut")
    PARTS[p.name] = p
    for d_, l_ in ((2, 12), (2, 5), (3, 8)):
        p = Part("hw_pin_%dx%d" % (d_, l_))
        p.cyl("Pin", (0, 0, 0), "+z", d_ / 2, l_)
        PARTS[p.name] = p
    p = Part("hw_n20_motor")
    m = MOTOR
    p.box("Gearbox", (-m["w"] / 2, m["w"] / 2), (-m["h"] / 2, m["h"] / 2), (-9.0, 0))
    p.box("Can", (-m["w"] / 2, m["w"] / 2), (-m["h"] / 2, m["h"] / 2), (-24.0, -9.0))
    p.box("EncoderPcb", (-m["w"] / 2 - 0.5, m["w"] / 2 + 0.5), (-m["h"] / 2 - 1.0, m["h"] / 2 + 1.0), (-m["len"], -24.0))
    p.cyl("Boss", (0, 0, 0.5), "+z", m["boss_r"], 1.0)
    p.cyl("Shaft", (0, 0, m["shaft_len"] / 2), "+z", m["shaft_r"], m["shaft_len"])
    p.box("ShaftFlat", (m["shaft_r"] - 0.5, m["shaft_r"] + 0.5), (-2, 2), (1.5, m["shaft_len"] + 0.5), "cut")   # 2.5 mm D
    PARTS[p.name] = p
    p = Part("hw_spring")                     # extensor series spring, at its preloaded length
    p.cyl("Coil", (0, 0, 0), "+z", SPRING["od"] / 2, SPRING_SHOWN)
    p.cyl("Bore", (0, 0, 0), "+z", SPRING["od"] / 2 - SPRING["wire_d"], SPRING_SHOWN + 1, "cut")
    PARTS[p.name] = p
    p = Part("hw_handctl_pcb")
    p.box("Board", (-PCB["w"] / 2, PCB["w"] / 2), (-PCB["l"], 0), (0, PCB["t"]))
    p.box("ComponentEnvelope", (-PCB["w"] / 2 + 6, PCB["w"] / 2 - 6), (-PCB["l"] + 8, -8), (PCB["t"], PCB["t"] + 4.0))
    for k, (hx_, hy_) in enumerate(PCB["holes"]):
        p.cyl("Hole%d" % (k + 1), (-PCB["w"] / 2 + hy_, -hx_, PCB["t"] / 2), "+z", 1.6, PCB["t"] + 2, "cut")
    PARTS[p.name] = p
    return hw


def build_fit_coupon():
    """Print-and-try coupon: bearing pockets and pin bores at the fit offsets used in the parts,
    plus +-0.05 steps, so the printer's real hole size can be matched before printing the hand."""
    p = Part("fit_coupon")
    p.box("Plate", (-26, 26), (-9, 9), (0, 4))
    for i, df in enumerate((-0.05, 0.0, 0.05, 0.10)):
        x = -19.5 + 13 * i
        p.cyl("Pocket682_%d" % i, (x, -3.5, 4 - (BRG["B"] + POCKET_EXTRA) / 2), "+z",
              BRG["D"] / 2 + (BRG_FIT + df) / 2, BRG["B"] + POCKET_EXTRA, "cut")
        p.cyl("Skin_%d" % i, (x, -3.5, 1), "+z", PIN + SKIN, 3, "cut")
        p.cyl("PressBore_%d" % i, (x, 4.5, 2), "+z", PIN - PRESS + df / 2, 5, "cut")
    PARTS[p.name] = p


# --------------------------------------------------------------- kinematic tree
def build_spec(mc_heads):
    x, y, z = thumb_frame()
    comps = []

    def comp(cid, part, parent, T=None, joint=None, axis=None, limits=None, rest=0.0, couple=None):
        comps.append({"id": cid, "part": part, "parent": parent,
                      "T_parent": [r3(r, 6) for r in (T or ident())],
                      "joint": joint, "axis": axis, "limits": limits, "rest": rest, "couple": couple})

    FLEX, ABD = [-1, 0, 0], [0, 0, 1]
    comp("forearm", "forearm_mount", None)
    comp("forearm_frame", "forearm_frame", "forearm")
    comp("carpal", "carpal", "forearm", trans((0, YD, 0)), "wrist_dev", ABD, LIMITS["wrist_dev"])
    comp("palm", "palm", "carpal", trans((0, -YD, 0)), "wrist_flex", FLEX, LIMITS["wrist_flex"])
    comp("thumb_base", "thumb_base", "palm", frame(x, y, z, P_CMC))
    comp("thumb_cross", "cross_mcp", "thumb_base", None, "thumb_cmc_abd", ABD, LIMITS["thumb_cmc_abd"])
    comp("thumb_mc", "thumb_mc", "thumb_cross", None, "thumb_cmc_flex", FLEX, LIMITS["thumb_cmc_flex"])
    comp("thumb_pp", "thumb_pp", "thumb_mc", trans((0, DIGITS["thumb"]["mc"][0], 0)), "thumb_mcp", FLEX,
         LIMITS["thumb_mcp"])
    comp("thumb_dp", "thumb_dp", "thumb_pp", trans((0, DIGITS["thumb"]["pp"][0], 0)), "thumb_ip", FLEX,
         LIMITS["thumb_ip"])
    for d in FINGERS:
        base = "palm"
        mx, my = MCP[d]
        if d in CMC_HINGE:
            bx, by = CMC_HINGE[d]
            comp(d + "_mc", d + "_mc", "palm", trans((bx, by, 0)), d + "_cmc", FLEX, LIMITS[d + "_cmc"])
            base, (mx, my) = d + "_mc", mc_heads[d]
        lim = LIMITS["mcp_abd"]
        comp(d + "_cross", "cross_mcp", base, trans((mx, my, 0)), d + "_mcp_abd", ABD,
             (lim[0] + REST_YAW[d], lim[1] + REST_YAW[d]), rest=REST_YAW[d])
        comp(d + "_pp", d + "_pp", d + "_cross", None, d + "_mcp_flex", FLEX, LIMITS["mcp_flex"])
        comp(d + "_mp", d + "_mp", d + "_pp", trans((0, DIGITS[d]["pp"][0], 0)), d + "_pip", FLEX, LIMITS["pip"])
        comp(d + "_dp", d + "_dp", d + "_mp", trans((0, DIGITS[d]["mp"][0], 0)), d + "_dip", FLEX, LIMITS["dip"])
    tips = {}
    for d, seg in DIGITS.items():
        L, W, T = seg["dp"]
        tips[d] = {"component": d + "_dp", "pad": r3((0, L - T * 0.55, -T / 2)), "tip": r3((0, L, 0))}
    return {
        "name": "ANTHROHAND-R1", "revision": 3, "side": "left", "units": {"length": "mm", "angle": "deg"},
        "frame": "palm frame: +X radial (thumb side), +Y distal, +Z dorsal; origin = wrist flexion axis "
                 "centre; the deviation axis is %.0f mm proximal (forearm -> carpal -> palm)" % -YD,
        "convention": "T_world(child) = T_world(parent) * T_parent * Rot(axis, q); q=0 is the CAD zero pose",
        "dof": sum(1 for c in comps if c["joint"]), "actuated": 24,
        "feedback": {"position": "hall quadrature encoder on each N20 motor shaft, %d counts per output turn; "
                                 "joint zero from homing to the extension hard stop" % COUNTS_PER_REV,
                     "current": "DRV8876 IPROPI per motor (current mirror), read through 74HC4051 muxes"},
        "bone_lengths_mm": {d: {k: v[0] for k, v in seg.items()} for d, seg in DIGITS.items()},
        "components": comps, "fingertips": tips,
    }


def fk(spec, q=None):
    q = q or {}
    world = {}
    for c in spec["components"]:
        m = world[c["parent"]] if c["parent"] else ident()
        m = mmul(m, c["T_parent"])
        if c["joint"]:
            ang = q.get(c["joint"], c["rest"])
            if c.get("couple") and c["joint"] not in q:
                ang = c["couple"]["ratio"] * q.get(c["couple"]["to"], 0.0)
            m = mmul(m, rot_axis(c["axis"], ang))
        world[c["id"]] = m
    return world


# --------------------------------------------------- tendon length, moment arms, wraps
def tendon_length(spec, world, t):
    """Taut-string length of one tendon half, from its sheath end to its anchor (the loop crimp).
    Inside a link the path follows the channel polyline. Across a hinge the tendon wraps the knuckle hub
    (radius h) in the sense that its side gives it (flexor from below, extensor from above), or crosses as a
    straight chord. Across a universal joint it takes the taut path over the ear rims and the cross."""
    L = 0.0
    for ch in t.get("chains") or [t["points"]]:
        pts = [apply(world[c], p) for c, p in ch]
        comps = [c for c, _ in ch]
        for i in range(len(pts) - 1):
            if comps[i] != comps[i + 1]:
                L += crossing(spec, world, comps[i], comps[i + 1], pts[i], pts[i + 1], t["role"])
            else:
                L += dist(pts[i], pts[i + 1])
    return L


COMP = {}


def joint_frame(world, cid):
    """World frame of a component's joint before its rotation (parent frame * T_parent)."""
    c = COMP[cid]
    return mmul(world[c["parent"]], c["T_parent"]) if c["parent"] else ident()


def to_local(m, p):
    return apply(inv_rigid(m), p)


def directional_wrap(P, C, R, sense):
    """Planar taut path from P to C (C on the circle radius R about the origin) that winds round the
    circle in `sense` (+1 counter-clockwise in (y, z), -1 clockwise). P, C are (y, z)."""
    rho = math.hypot(*P)
    if rho <= R + 1e-6:
        return math.dist(P, C)
    phiP = math.atan2(P[1], P[0])
    t = phiP + sense * math.acos(R / rho)
    phiC = math.atan2(C[1], C[0])
    arc = sense * (phiC - t)
    while arc <= -math.pi / 2:
        arc += 2 * math.pi
    while arc > 1.5 * math.pi:
        arc -= 2 * math.pi
    if arc < 0:
        return math.dist(P, C)
    return math.sqrt(rho * rho - R * R) + R * arc


def hull_path(A, B, pts, side):
    """Shortest planar path from A to B that keeps the obstacle points on the side opposite `side`
    (+1: path passes above them in z, -1: below). Points are (y, z)."""
    lo, hi = sorted((A[0], B[0]))
    cand = [p for p in pts if lo < p[0] < hi]
    seq = sorted([A, B] + cand, key=lambda p: p[0])
    chain = []
    for p in seq:
        while len(chain) >= 2:
            o, a_ = chain[-2], chain[-1]
            cr = (a_[0] - o[0]) * (p[1] - o[1]) - (a_[1] - o[1]) * (p[0] - o[0])
            if side * cr >= 0:
                chain.pop()
            else:
                break
        chain.append(p)
    return sum(math.dist(chain[i], chain[i + 1]) for i in range(len(chain) - 1))


def crossing(spec, world, ca, cb, a_, b_, role):
    """Length of the free span between parent-side point a_ and child-side point b_."""
    child = COMP[cb]
    if child["part"].startswith("cross"):
        return dist(a_, b_)                              # abduction / deviation lines: straight to the cross
    J = joint_frame(world, cb)
    pa, pb = to_local(J, a_), to_local(J, b_)
    dx = pb[0] - pa[0]
    if child["joint"] in JOINTS:                         # hinge (or the wrist pulleys)
        jj = JOINTS[child["joint"]]
        if jj.get("plane") == "yx":                      # joint about z: wrap in the (y, x) plane
            P, C = (pa[1], pa[0]), (pb[1], pb[0])
            dx = pb[2] - pa[2]
        else:
            P, C = (pa[1], pa[2]), (pb[1], pb[2])
        rc = math.hypot(*C)
        R = min((jj["h"], jj.get("h_pass", jj["h"])), key=lambda v: abs(v - rc))
        on_circle = abs(rc - R) < 0.05
        if role == "E" and on_circle:
            plane = directional_wrap(P, C, R, -1)
        elif role == "F" and on_circle:
            plane = directional_wrap(P, C, R, +1)
        else:
            plane = math.dist(P, C)
        return math.sqrt(plane * plane + dx * dx)
    cross_c = COMP.get(child["parent"])
    if not cross_c or not cross_c["part"].startswith("cross"):
        return dist(a_, b_)
    u = UJ
    fo, fo2, a, face = uj_derived(u)
    xt = (pa[0] + pb[0]) / 2
    obst = []
    # cross edges (frame J is the cross frame: flexion plane y-z)
    if abs(xt) < u["c"] + 0.3:
        obst += [(sy * (u["c"] + 0.1), sz * (u["c"] + 0.1)) for sy in (-1, 1) for sz in (-1, 1)]
    # ear rims of the head (fixed to the cross's parent; the cross yaws, so map through world)
    if abs(xt) < u["rm"]:
        H = joint_frame(world, cross_c["id"])
        yr = math.sqrt(u["rm"] ** 2 - xt ** 2)
        for sy in (-1, 1):
            for sz in (-1, 1):
                w = apply(H, (xt, sy * yr, sz * fo2))
                q = to_local(J, w)
                obst.append((q[1], q[2]))
    side = 1 if role == "E" else -1
    plane = hull_path((pa[1], pa[2]), (pb[1], pb[2]), obst, side)
    return math.sqrt(plane * plane + dx * dx)


COUPLED_LIMITS = {
    "note": "Knuckle (MCP) abduction range shrinks as the knuckle flexes, as in the human hand where the "
            "collateral ligaments tighten in flexion: |abd - rest| <= range * max(floor, 1 - flex / flex_zero). "
            "Enforced by the controller; the tendon routing is verified only inside this envelope.",
    "fingers": {"range_deg": 20.0, "flex_zero_deg": 100.0, "floor": 0.3},
    "thumb": {"range_deg": None},
}


def clamp_coupled(spec, q):
    c = COUPLED_LIMITS["fingers"]
    for d in FINGERS:
        fl = max(0.0, q.get(d + "_mcp_flex", 0.0))
        k = max(c["floor"], 1 - fl / c["flex_zero_deg"])
        lo, hi = REST_YAW[d] - c["range_deg"] * k, REST_YAW[d] + c["range_deg"] * k
        j = d + "_mcp_abd"
        if j in q:
            q[j] = min(max(q[j], lo), hi)
    return q


def analyse(spec):
    """Moment arms (mm of tendon per rad of joint) at rest, flexor/extensor mismatch over the range."""
    rest = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
    lim = {c["joint"]: c["limits"] for c in spec["components"] if c["joint"]}
    world0 = fk(spec, rest)
    by = {}
    for t in TENDONS:
        by.setdefault(t["joint"], {})[t["role"]] = t
    acts = []
    order = ["wrist_dev", "wrist_flex", "thumb_cmc_abd", "thumb_cmc_flex", "thumb_mcp", "thumb_ip"]
    for d in FINGERS:
        if d in CMC_HINGE:
            order.append(d + "_cmc")
        order += [d + "_mcp_abd", d + "_mcp_flex", d + "_pip", d + "_dip"]
    slots = motor_slots()
    import random
    rng = random.Random(3)
    samples = []
    for _ in range(600):
        samples.append(clamp_coupled(spec, {j: rng.uniform(*lim[j]) for j in lim}))
    # include the corners a demo actually visits: full fist, full extension, full spread
    for k in range(64):
        samples.append(clamp_coupled(spec, {j: lim[j][(k >> (i % 6)) & 1] for i, j in enumerate(lim)}))
    for i, jn in enumerate(order):
        F, E = by[jn]["F"], by[jn]["E"]
        LF0 = tendon_length(spec, world0, F)
        LE0 = tendon_length(spec, world0, E)
        path = []
        joints_on_path = []
        for j in lim:
            h = 0.5
            qp, qm = dict(rest), dict(rest)
            qp[j] += h
            qm[j] -= h
            wp, wm = fk(spec, qp), fk(spec, qm)
            dF = (tendon_length(spec, wp, F) - tendon_length(spec, wm, F)) / math.radians(2 * h)
            dE = (tendon_length(spec, wp, E) - tendon_length(spec, wm, E)) / math.radians(2 * h)
            if abs(dF) > 1e-6 or abs(dE) > 1e-6:
                joints_on_path.append(j)
                path.append({"joint": j, "arm_mm": round(-dF, 3), "extensor_arm_mm": round(dE, 3)})
        # sign: flexor shortens for positive joint motion of its own joint
        own = [p for p in path if p["joint"] == jn][0]
        swap = own["arm_mm"] < 0
        if swap:
            F, E = E, F
            for p in path:
                p["arm_mm"], p["extensor_arm_mm"] = -p["extensor_arm_mm"], -p["arm_mm"]
            LF0, LE0 = LE0, LF0
            by[jn]["F"], by[jn]["E"] = F, E
            F["role"], E["role"] = "F", "E"
        # mismatch: change of (LF + LE) over random poses (what the extensor spring has to absorb)
        worst_mis, worst_lin, smin, smax = 0.0, 0.0, 0.0, 0.0
        for q in samples:
            w = fk(spec, q)
            lf, le = tendon_length(spec, w, F), tendon_length(spec, w, E)
            ds = (lf + le) - (LF0 + LE0)
            smin, smax = min(smin, ds), max(smax, ds)
            worst_mis = max(worst_mis, abs(ds))
            lin = sum(p["arm_mm"] * math.radians(q[p["joint"]] - rest[p["joint"]]) for p in path)
            worst_lin = max(worst_lin, abs((LF0 - lf) - lin))
        fa = FA[jn]
        x, y = slots[fa["slot"]]
        acts.append({"id": fa["slot"] + 1, "joint": jn, "motor": MOTOR["name"], "drum_radius_mm": DRUM_R,
                     "counts_per_rev": COUNTS_PER_REV, "slot": [x, y], "drum_col_row": [fa["col"], fa["row"]],
                     "lower_groove_line": "%s_%s" % (jn, fa["R"]["role"]), "path": path,
                     "flexor": F["name"], "extensor": E["name"],
                     "pair_mismatch_mm": round(worst_mis, 2), "pair_sum_range_mm": [round(smin, 2), round(smax, 2)],
                     "linear_model_error_mm": round(worst_lin, 2)})
    acts.sort(key=lambda a_: a_["id"])
    return acts


# ------------------------------------------------------------------ assembly sequence
def hardware_placements(spec):
    """Every hardware item, per component that uses the part it is seated in: id, mesh part, component,
    4x4 transform in the component frame (mesh +z along the seat axis), install direction, travel."""
    out = []
    for c in spec["components"]:
        for h in PARTS[c["part"]].hw:
            z = h["axis"]
            # mesh +x: horizontal for a sideways seat; world +x for a vertical one (the PCB, the motors and
            # their screw pair are modelled with +x across the deck; cross(z, x) rolled them 90 degrees)
            x = norm(cross(z, [0, 0, 1])) if abs(z[2]) < 0.9 else norm(cross([0, 1, 0], z))
            y = cross(z, x)
            T = [[x[0], y[0], z[0], h["at"][0]], [x[1], y[1], z[1], h["at"][1]],
                 [x[2], y[2], z[2], h["at"][2]], [0, 0, 0, 1]]
            out.append({"id": "%s/%s" % (c["id"], h["label"]), "part": h["part"], "comp": c["id"],
                        "T": [[round(v, 6) for v in row] for row in T], "dir": r3(h["move"], 6),
                        "dist": h["dist"]})
    return out


def assembly_plan(spec):
    """Ordered build steps, each with the parts it installs, the hardware, and the insertion direction
    (component-local) the animation uses. Directions are along the pin / bearing axes, so a step that
    animates cleanly is one that can actually be done by hand in that order."""
    steps = []

    def step(title, items, note="", hw=()):
        steps.append({"n": len(steps) + 1, "title": title, "items": items, "hardware": list(hw), "note": note})

    hwp = spec.get("hardware_placements", [])

    def hw_of(comps, prefix=None):
        return [h["id"] for h in hwp if h["comp"] in comps and (prefix is None or h["id"].split("/")[1].startswith(prefix))]

    def comp(cid, d, dist):
        return {"part": COMP[cid]["part"], "comp": cid, "dir": d, "dist": dist}

    step("Print and check fits", [{"part": "fit_coupon", "comp": None}],
         "Print cad/ops/fit_coupon. A 682ZZ should press into one of the four pockets by thumb pressure and a "
         "2 mm pin should press into one of the bores; set BRG_FIT / PRESS in cad/generate.py from the one that fits.")
    step("Forearm frame: heat-set inserts (4 x M3 in the end plate, 4 x M3 in the PCB posts)",
         [comp("forearm_frame", [0, 0, -1], 60)])
    step("Motor deck: 24 N20 motors up into the deck from below, 2 x M1.6 x 4 each",
         [], hw=hw_of(["forearm_frame"], "motor_"))
    step("Drums: lower half on each D shaft (flexor tied in its groove), upper half on the hub "
         "(extensor tied), clamp screws loose",
         [], hw=hw_of(["forearm_frame"], "drumL_") + hw_of(["forearm_frame"], "drumU_"))
    step("Controller: HandCtl PCB onto the four posts from below (4 x M3 x 6), motor cables to J1-J24",
         [], hw=hw_of(["forearm_frame"], "pcb"))
    step("Forearm mount: 683ZZ into the two deviation tines, extensor springs into the spring sockets; "
         "mount onto the frame end plate (4 x M3 x 12)",
         [comp("forearm", [0, -1, 0], 50)], hw=hw_of(["forearm"]))
    step("Deviation hinge: 683ZZ into the two carpal flexion tines; carpal lugs between the forearm tines; "
         "3 x 8 half pins pressed through each tine bearing into the carpal lugs",
         [comp("carpal", [0, -1, 0], 35)], hw=hw_of(["carpal"]))
    step("Flexion hinge: palm lugs between the carpal tines; 3 x 8 half pins pressed through each tine "
         "bearing into the palm lugs; 682ZZ into the palm clevis ears and knuckle heads",
         [comp("palm", [0, -1, 0], 45)], hw=hw_of(["palm"]))
    step("Ring and little metacarpals: tongue into the palm clevis, 2 x 12 pin",
         [comp("ring_mc", [0, -1, 0], 25), comp("little_mc", [0, -1, 0], 25)],
         hw=hw_of(["ring_mc", "little_mc"]))
    for d in FINGERS:
        cs = [d + "_cross", d + "_pp", d + "_mp", d + "_dp"]
        step("%s finger: knuckle cross (2 x 12 pin vertical, bearings in the head ears), proximal phalanx over "
             "the cross (two 2 x 5 half pins), then middle and distal phalanges (682ZZ, 2 x 12 pins)" % d.capitalize(),
             [comp(c, [0, -1, 0], 15 if c.endswith("cross") else 25) for c in cs], hw=hw_of(cs))
    x_, y_, z_, cb_, w_ = thumb_mount()
    wl = [dot(w_, x_), dot(w_, y_), dot(w_, z_)]
    cs = ["thumb_cross", "thumb_mc", "thumb_pp", "thumb_dp"]
    step("Thumb: base post into the palm socket (M2.5 set screw from the back of the palm), cross, "
         "metacarpal, phalanges",
         [comp("thumb_base", r3(wl, 6), 30)] + [comp(c, [0, -1, 0], 15 if c.endswith("cross") else 25) for c in cs],
         hw=hw_of(["thumb_base"] + cs))
    step("Tendons: thread each from its anchor pocket back through the link channels, palm fan, flexion "
         "ribbon, carpal and wrist column to its mount socket (ring / little through their short CMC sheath); "
         "crimp at the anchor; forearm sheath over the line from the socket to the drum stop",
         [{"routes": "tendons"}, {"routes": "sheaths"}])
    sp = spring_spec(spec)
    step("Pretension: with the hand homed straight, turn each upper drum half until the extensor spring is "
         "compressed %.1f mm (it then never goes slack: the worst loop shortening is %.1f mm, the worst "
         "lengthening takes it to %.1f mm of its %.1f mm travel), tighten its two M2 clamp screws"
         % (sp["preload_mm"], -sp["pair_sum_min_mm"], sp["max_compression_mm"], sp["travel_mm"]), [])
    return steps


SPRING = {"wire_d": 0.3, "od": 2.5, "free_l": 25.0, "coils_total": 16, "coils_active": 14, "G": 79000.0}
SPRING_SHOWN = 13.5     # length drawn in the assembly: free 25 mm less the 11.5 mm preload


def spring_spec(spec):
    """Extensor series spring: preload so the loop never goes slack over the worst pair-sum shortening
    (plus 1.5 mm), and check the worst lengthening against the travel to solid."""
    lo = min(a["pair_sum_range_mm"][0] for a in spec["actuators"])
    hi = max(a["pair_sum_range_mm"][1] for a in spec["actuators"])
    s = SPRING
    D = s["od"] - s["wire_d"]
    k = s["G"] * s["wire_d"] ** 4 / (8 * D ** 3 * s["coils_active"])
    solid = s["coils_total"] * s["wire_d"]
    pre = math.ceil((-lo + 1.5) * 2) / 2
    out = {"music_wire_d_mm": s["wire_d"], "od_mm": s["od"], "free_length_mm": s["free_l"],
           "coils_total": s["coils_total"], "rate_N_per_mm": round(k, 3), "solid_length_mm": round(solid, 2),
           "travel_mm": round(s["free_l"] - solid, 2), "pair_sum_min_mm": lo, "pair_sum_max_mm": hi,
           "preload_mm": pre, "max_compression_mm": round(pre + hi, 2),
           "preload_N": round(k * pre, 2), "max_force_N": round(k * (pre + hi), 2),
           "socket_depth_mm": SOCK_DEPTH}
    out["ok"] = out["max_compression_mm"] <= out["travel_mm"] - 1.0 and s["free_l"] <= SOCK_DEPTH - 3.0
    return out


# ------------------------------------------------------------------ main
SPEC_T = {}


def main():
    global SPEC_T
    finger_routes = {d: build_digit(d) for d in FINGERS}
    thumb_routes = build_digit("thumb")
    build_cross("cross_mcp", UJ, ABD_ANCHOR)
    mc_data = {d: build_metacarpal(d) for d in CMC_HINGE}
    heads = {d: mc_data[d][0] for d in CMC_HINGE}
    thumb_pts, thumb_stops = build_thumb_base()
    spec = build_spec(heads)
    for c in spec["components"]:
        COMP[c["id"]] = c
    w0 = fk(spec)
    SPEC_T = {cid: m for cid, m in w0.items()}
    plan_routes(finger_routes, thumb_routes, mc_data, thumb_pts)
    extend_thumb_guides()
    build_palm()
    build_carpal()
    build_forearm_mount()
    build_drums()
    fsheath = {s["name"]: s.pop("_pts") for s in SHEATHS if "_pts" in s}
    sheath_check = check_forearm_sheaths([dict(s, _pts=fsheath[s["name"]]) for s in SHEATHS if s["name"] in fsheath])
    z_pcb = build_forearm_frame(fsheath)
    build_hardware()
    build_fit_coupon()
    for p in PARTS.values():
        p.dump()
    for name, pre in CUT_PRUNE.items():
        gone = prune_empty_cuts(name, pre)
        if gone:
            print("%s: cuts that remove nothing left out: %s" % (name, ", ".join(gone)))
    spec["actuators"] = analyse(spec)
    spec["extensor_spring"] = spring_spec(spec)
    print("extensor spring:", spec["extensor_spring"])
    spec["parts"] = sorted(PARTS)
    spec["hinge_geometry"] = {k: v for k, v in HINGES.items()}
    spec["tendon_joints"] = JOINTS
    spec["coupled_limits"] = COUPLED_LIMITS
    spec["wrist"] = {"deviation_axis_y": YD, "flexion_axis_y": 0.0, "column": {"x": COLX, "z": POS},
                     "slots": WSLOT, "socket_scale": SOCK_SCALE, "spring_socket_depth": SOCK_DEPTH}
    spec["hardware"] = {"bearing_hand": BRG, "bearing_wrist": BRGW, "motor": MOTOR, "drum_radius_mm": DRUM_R,
                        "pcb": PCB, "z_pcb_top": round(z_pcb, 3), "motor_slots": motor_slots(),
                        "drum_heights": drum_z(), "actuator_layout": FA}
    spec["hardware_placements"] = hardware_placements(spec)
    os.makedirs(os.path.join(ROOT, "design"), exist_ok=True)
    with open(os.path.join(ROOT, "design", "hand_spec.json"), "w") as f:
        json.dump(spec, f, indent=1)
    world = fk(spec)
    rest = {}
    for c in spec["components"]:
        m = world[c["id"]]
        ax, ang = axis_angle(m)
        rest[c["id"]] = {"part": c["part"], "at": r3([m[0][3], m[1][3], m[2][3]]), "rotate": r3(ax, 6),
                         "angle": round(ang, 4), "matrix": [round(v, 6) for row in m for v in row]}
    with open(os.path.join(ROOT, "cad", "rest_pose.json"), "w") as f:
        json.dump(rest, f, indent=1)
    routes = {"tendons": TENDONS, "sheaths": SHEATHS, "channels": CHANNELS, "joints": JOINTS,
              "forearm_stops": stop_blocks(), "forearm_sheath_check": sheath_check, "line_r": LINE_R,
              "sheath_r": SH_R}
    with open(os.path.join(ROOT, "cad", "routes.json"), "w") as f:
        json.dump(routes, f, indent=1)
    plan = assembly_plan(spec)
    with open(os.path.join(ROOT, "cad", "assembly.json"), "w") as f:
        json.dump(plan, f, indent=1)
    # compact copies for the web viewer (docs/)
    view = {"tendons": [{"name": t["name"], "joint": t["joint"], "role": t["role"], "chains": t["chains"]}
                        for t in TENDONS],
            "sheaths": [{"name": s["name"], "kind": s["kind"], "points": s["points"]} for s in SHEATHS]}
    with open(os.path.join(ROOT, "docs", "routes_view.json"), "w") as f:
        json.dump(view, f, separators=(",", ":"))
    with open(os.path.join(ROOT, "docs", "assembly.json"), "w") as f:
        json.dump(plan, f, separators=(",", ":"))
    print("parts:", len(PARTS), "components:", len(spec["components"]), "dof:", spec["dof"],
          "tendons:", len(TENDONS), "sheaths:", len(SHEATHS))
    print("forearm length (wrist flexion axis to frame back): %.0f mm" % -(ROWS[-1] - 14.0))
    print("palm fan:", FAN_REPORT)
    print("forearm sheaths:", {k: v for k, v in sheath_check.items() if k not in ("overlaps", "drum_or_stop_hits")})
    for a_ in spec["actuators"]:
        own = [p for p in a_["path"] if p["joint"] == a_["joint"]][0]
        print("  act %2d %-16s own arm F %5.2f E %5.2f  pair sum %6.2f..%5.2f mm  linear err %5.2f mm  joints %d" % (
            a_["id"], a_["joint"], own["arm_mm"], own["extensor_arm_mm"], a_["pair_sum_range_mm"][0],
            a_["pair_sum_range_mm"][1], a_["linear_model_error_mm"], len(a_["path"])))
    for n, p in sorted(PARTS.items()):
        print("%-18s %3d ops %6d bytes  %d buried bosses left out" % (n, len(p.ops), len(compact(p.ops)),
                                                                    len(getattr(p, "pruned", []))))


if __name__ == "__main__":
    main()
