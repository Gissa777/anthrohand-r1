#!/usr/bin/env python3
"""Single source of truth for the anatomical robot hand.

Emits, from one parameter table:
  design/hand_spec.json   kinematic tree (frames, joint axes, limits, couplings, meshes)
  cad/ops/<part>.json     Chudware add_features op batches (one per unique part)
  cad/rest_pose.json      world pose of every component at the neutral pose
Pure standard library. Units: mm, degrees. Left hand (mirror the parts for a right hand).
Palm frame: +X radial (thumb side), +Y distal (toward fingertips), +Z dorsal.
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
# MCP joint centres in the palm frame (wrist centre = origin) and metacarpal bases.
MCP = {"index": (27.0, 94.0), "middle": (7.0, 96.0), "ring": (-12.0, 88.0), "little": (-30.0, 80.0)}
MC_BASE = {"index": (18.0, 27.0), "middle": (4.0, 31.0)}          # rigid, part of the palm
CMC_HINGE = {"ring": (-8.5, 34.0), "little": (-21.5, 34.0)}        # mobile 4th / 5th CMC
REST_YAW = {"index": -4.0, "middle": 0.0, "ring": 4.0, "little": 8.0}  # natural finger splay
# Thumb CMC (trapeziometacarpal) centre and resting frame in the palm frame.
P_CMC = (36.0, 18.0, -10.0)
THUMB_Y = norm([0.55, 0.70, -0.46])      # resting direction of the 1st metacarpal
THUMB_Z_HINT = [0.85, -0.25, 0.40]       # thumb dorsum (nail normal): radial-dorsal

LIMITS = {  # degrees; flexion positive
    "wrist_dev": (-20, 30), "wrist_flex": (-70, 80),
    "mcp_abd": (-20, 20), "mcp_flex": (-30, 90), "pip": (0, 105), "dip": (-5, 80),
    "ring_cmc": (0, 15), "little_cmc": (0, 25),
    "thumb_cmc_abd": (-20, 50), "thumb_cmc_flex": (-25, 50), "thumb_mcp": (0, 60), "thumb_ip": (-15, 80),
}
DRUM_R = 6.0       # capstan drum pitch radius on every servo, mm
CH_X, CH_R = 1.25, 0.55   # tendon channel lateral offset and radius
COLLAR = 2.5       # thickness of the annular "pulley" collars at each end of a bone shaft

# Universal-joint (cross) geometry: half cube, gap, lug thickness, ear radius, pin radius
UJ = {"c": 3.5, "g": 0.3, "te": 2.8, "rm": 3.4, "pin": 1.0}
UJW = {"c": 6.0, "g": 0.3, "te": 4.0, "rm": 5.8, "pin": 1.5}      # wrist
PIN = 1.0          # 2 mm dowel pins in the finger hinges
RUN = 0.05         # radial running clearance on the moving bore
TONGUE = 5.0       # hinge tongue width
SLOT_CLEAR = 0.4

def uj_derived(u):
    fo = u["c"] + u["g"]
    fo2 = fo + u["te"]
    ear_reach = math.hypot(u["rm"], fo2)            # farthest ear point from the centre
    a = math.ceil((ear_reach + 0.4) * 10) / 10      # where the child body may start
    face = math.ceil((math.hypot(fo2, u["c"]) + 0.5) * 10) / 10   # parent head face offset
    return fo, fo2, a, face

def neck_hw(u, yaw_deg, clear=0.35, cap=None):
    """Widest arm half-width that clears the child's fork arm (inner face at fo, half thickness c)
    when the child is yawed by yaw_deg and flexed to 90 deg: hw/cos(a) + c*tan(a) <= fo - clear."""
    fo = u["c"] + u["g"]
    a = math.radians(abs(yaw_deg))
    hw = (fo - clear - u["c"] * math.tan(a)) * math.cos(a)
    return min(hw, cap) if cap else hw


def finger_neck(d):
    """Palmar arm neck for a finger knuckle (fingers flex to 90 deg, extend only 30)."""
    yaw = max(abs(LIMITS["mcp_abd"][0] + REST_YAW[d]), abs(LIMITS["mcp_abd"][1] + REST_YAW[d]))
    a = math.radians(yaw)
    aw = UJ["rm"] - 0.4
    nk = (UJ["c"] + 0.35 + aw * math.sin(a)) / math.cos(a)      # where the full-width part must stop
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

def compact(obj):
    """Minified JSON with whole floats written as ints (7.0 -> 7)."""
    import re
    return re.sub(r"(?<=[\[:,])(-?\d+)\.0(?=[,\]}])", r"\1", json.dumps(obj, separators=(",", ":")))

# ------------------------------------------------------------------ op builder
class Part:
    def __init__(self, name):
        self.name, self.ops = name, []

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
        """Cylinder centred on c."""
        self._f("cylinder", label, {"radius": round(r, 4), "height": round(h, 4)}, c, axis, mode)

    def cone(self, label, p0, p1, r0, r1):
        """Frustum from p0 (radius r0) to p1 (radius r1)."""
        d = add(p1, p0, -1)
        h = math.sqrt(dot(d, d))
        self._f("cone", label, {"r1": round(r0, 4), "r2": round(r1, 4), "height": round(h, 4)}, p0, norm(d),
                centered=False)

    def bone(self, label, p0, p1, r_end, r_waist):
        """Hourglass bone shaft: two frustums, wide at the ends, narrow at the middle."""
        mid = [(a + b) / 2 for a, b in zip(p0, p1)]
        over = add(mid, norm(add(p1, p0, -1)), 0.2)
        under = add(mid, norm(add(p1, p0, -1)), -0.2)
        self.cone(label + "Prox", p0, over, r_end, r_waist)
        self.cone(label + "Dist", p1, under, r_end, r_waist)

    def rod(self, label, p0, p1, r, mode="boss"):
        """Cylinder from p0 to p1."""
        d = add(p1, p0, -1)
        h = math.sqrt(dot(d, d))
        self._f("cylinder", label, {"radius": round(r, 4), "height": round(h, 4)}, p0, norm(d), mode,
                centered=False)

    # --- reusable joint halves -------------------------------------------------
    def fork_child(self, u, t_body, anchors=True):
        """Proximal fork that straddles a cross; flexion axis = local X at the origin."""
        fo, fo2, a, _ = uj_derived(u)
        c = u["c"]
        self.box("LugBar", (-fo2, fo2), (0, a + 0.5), (-c, c))
        self.cyl("LugRound", (0, 0, 0), "+x", c, 2 * fo2)
        return a

    def fork_child_cut(self, u, t_body, anchors=True):
        fo, fo2, a, _ = uj_derived(u)
        self.box("ForkGap", (-fo, fo), (-u["c"] - 1.5, a), (-t_body, t_body), "cut")
        self.cyl("FlexPinBore", (0, 0, 0), "+x", u["pin"], 2 * fo2 + 2, "cut")
        if anchors:
            for sx in (-1, 1):
                self.cyl("AbdAnchor%s" % ("L" if sx < 0 else "R"), (sx * (fo + u["te"] / 2), a - 2.6, 0),
                         "+z", 0.6, 2 * u["c"] + 2, "cut")
        return a

    def fork_parent(self, u, mx, my, hb=7.0, eyelets=True, neck=None):
        """Distal head with top/bottom ears for a cross; abduction axis = Z through (mx,my)."""
        fo, fo2, _, face = uj_derived(u)
        aw = u["rm"] - 0.4
        self.box("HeadBlock", (mx - fo2, mx + fo2), (my - face - hb, my - face), (-fo2, fo2))
        for s, tag in ((1, "Dorsal"), (-1, "Palmar")):
            z = (fo, fo2) if s > 0 else (-fo2, -fo)
            # The arm is necked near the joint: when the child flexes towards 90 deg its fork arms swing
            # through this level, and at an abduction angle a full-width arm is in their way.
            # neck = {tag: (half width, length back from the joint centre)}; see neck_hw().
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
            self.box("FlexorEyelet", (mx - 5, mx + 5), (my - face - hb, my - face - 3), (-fo2 - 3.4, -fo2 + 0.2))
            self.box("ExtensorEyelet", (mx - 5, mx + 5), (my - face - hb, my - face - 3), (fo2 - 0.2, fo2 + 2.6))

    def fork_parent_cut(self, u, mx, my, hb=7.0, eyelets=True):
        fo, fo2, _, face = uj_derived(u)
        self.cyl("AbdPinBore", (mx, my, 0), "+z", u["pin"], 2 * fo2 + 2, "cut")
        if eyelets:
            yc = my - face - hb / 2
            for i, dx in enumerate((-2.5, 0.0, 2.5)):
                self.cyl("FlexorGuide%d" % (i + 1), (mx + dx, yc, -fo2 - 1.8), "+y", 0.7, hb + 4, "cut")
            for i, dx in enumerate((-2.5, 0.0, 2.5)):
                self.cyl("ExtensorGuide%d" % (i + 1), (mx + dx, yc, fo2 + 1.3), "+y", 0.7, hb + 4, "cut")
            for sx in (-1, 1):
                self.cyl("AbdGuide%s" % ("L" if sx < 0 else "R"), (mx + sx * (fo + u["te"] / 2), yc, 0),
                         "+y", 0.6, hb + 4, "cut")

    def tongue(self, b, a):
        self.box("TongueNeck", (-TONGUE / 2, TONGUE / 2), (0, a + 0.5), (-b, b))
        self.cyl("TongueRound", (0, 0, 0), "+x", b, TONGUE)

    def clevis(self, px, py, w, b):
        self.cyl("ClevisEars", (px, py, 0), "+x", b, w)

    def clevis_cut(self, px, py, w, b, s):
        self.box("ClevisSlot", (px - TONGUE / 2 - SLOT_CLEAR / 2, px + TONGUE / 2 + SLOT_CLEAR / 2),
                 (py - s, py + b + 1), (-b - 3, b + 3), "cut")
        self.cyl("HingePinBore", (px, py, 0), "+x", PIN, w + 2, "cut")

    def dump(self):
        os.makedirs(os.path.join(ROOT, "cad", "ops"), exist_ok=True)
        with open(os.path.join(ROOT, "cad", "ops", self.name + ".json"), "w") as f:
            f.write(compact(self.ops))


def tendon_holes(p, t, y0, y1, xs, tag):
    """Flexor (palmar) and extensor (dorsal) tendon holes along Y between y0 and y1."""
    zc = t / 2 - 1.8
    for x in xs:
        side = "C" if x == 0 else ("L" if x < 0 else "R")
        p.cyl("%sFlexor%s" % (tag, side), (x, (y0 + y1) / 2, -zc), "+y", CH_R, y1 - y0, "cut")
        p.cyl("%sExtensor%s" % (tag, side), (x, (y0 + y1) / 2, zc), "+y", CH_R, y1 - y0, "cut")


def shaft(p, w, t, y0, y1):
    """Body between y0 and y1: collar, hourglass bone shaft, head block. Returns True if waisted."""
    yh = y1
    if yh - (y0 + COLLAR) < 5.0:                       # too short to waist: plain block
        p.box("Body", (-w / 2, w / 2), (y0, y1), (-t / 2, t / 2))
        return False
    p.box("BaseCollar", (-w / 2, w / 2), (y0, y0 + COLLAR), (-t / 2, t / 2))
    p.bone("Shaft", (0, y0 + COLLAR - 0.2, 0), (0, yh + 0.2, 0), t / 2, max(0.34 * t, 3.4))
    return True


PARTS, HINGES = {}, {}

def build_phalanges():
    for d, seg in DIGITS.items():
        thumb = d == "thumb"
        names = ["mc", "pp", "dp"] if thumb else ["pp", "mp", "dp"]
        jl = ["thumb_mcp", "thumb_ip"] if thumb else ["pip", "dip"]
        dims = [seg[n] for n in names]
        hs = []
        for k in range(2):
            fmax = LIMITS[jl[k]][1]
            ext = max(0, -LIMITS[jl[k]][0])
            hs.append(hinge(dims[k][2] / 2, dims[k + 1][2] / 2, fmax, ext))
        HINGES[d] = hs
        # link 0: fork at the base (universal joint), clevis at the tip
        L, W, T = dims[0]
        p = Part("%s_%s" % (d, names[0]))
        a = p.fork_child(UJ, T)
        yh = L - hs[0][1] - COLLAR
        shaft(p, W, T, a, yh)
        p.box("HeadBlock", (-W / 2, W / 2), (yh, L), (-T / 2, T / 2))
        p.clevis(0, L, W, T / 2)
        p.fork_child_cut(UJ, T)
        p.clevis_cut(0, L, W, T / 2, hs[0][1])
        tendon_holes(p, T, a - 1, L + 1, (-CH_X, CH_X), "Pass")          # next two joints' tendons
        tendon_holes(p, T, a - 1, a + COLLAR + 1, (0,), "Anchor")          # this joint's own pair
        PARTS[p.name] = p
        # link 1: tongue at the base, clevis at the tip
        L, W, T = dims[1]
        p = Part("%s_%s" % (d, names[1]))
        a = hs[0][0]
        p.tongue(T / 2, a)
        yh = L - hs[1][1] - COLLAR
        shaft(p, W, T, a, yh)
        p.box("HeadBlock", (-W / 2, W / 2), (yh, L), (-T / 2, T / 2))
        p.clevis(0, L, W, T / 2)
        p.cyl("TonguePinBore", (0, 0, 0), "+x", PIN + RUN, TONGUE + 2, "cut")
        p.clevis_cut(0, L, W, T / 2, hs[1][1])
        tendon_holes(p, T, -T / 2 - 1, L + 1, (CH_X,), "Pass")           # distal joint's tendons
        tendon_holes(p, T, -T / 2 - 1, a + COLLAR + 1, (-CH_X,), "Anchor")  # this joint's own pair
        PARTS[p.name] = p
        # link 2: tongue at the base, rounded fingertip
        L, W, T = dims[2]
        p = Part("%s_%s" % (d, names[2]))
        a = hs[1][0]
        p.tongue(T / 2, a)
        p.box("Body", (-W / 2, W / 2), (a, L - T / 2), (-T / 2, T / 2))
        p.cyl("Fingertip", (0, L - T / 2, 0), "+x", T / 2, W)
        p.cyl("TonguePinBore", (0, 0, 0), "+x", PIN + RUN, TONGUE + 2, "cut")
        tendon_holes(p, T, -T / 2 - 1, L - T / 2, (CH_X,), "Anchor")
        p.cyl("TendonAnchor", (CH_X, L * 0.62, 0), "+z", 0.8, T + 2, "cut")
        PARTS[p.name] = p


def build_cross(name, u):
    p = Part(name)
    c = u["c"]
    p.box("Cube", (-c, c), (-c, c), (-c, c))
    p.cyl("AbdBore", (0, 0, 0), "+z", u["pin"] + RUN, 2 * c + 2, "cut")
    p.cyl("FlexBore", (0, 0, 0), "+x", u["pin"] + RUN, 2 * c + 2, "cut")
    PARTS[name] = p


def build_metacarpal(d):
    """Mobile 4th / 5th metacarpal: CMC hinge tongue at the origin, MCP head at the far end."""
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
    p.fork_parent(UJ, hx, hy, neck=finger_neck(d))
    p.cyl("TonguePinBore", (0, 0, 0), "+x", PIN + RUN, TONGUE + 2, "cut")
    p.cyl("CmcTendonAnchor", (0, a + 3.5, 0), "+z", 0.7, 2 * b + 2, "cut")
    p.fork_parent_cut(UJ, hx, hy)
    PARTS[p.name] = p
    return hx, hy


def thumb_frame():
    y = THUMB_Y
    z = THUMB_Z_HINT
    z = norm(add(z, y, -dot(z, y)))
    x = cross(y, z)
    return x, y, z


def thumb_mount():
    """Geometry shared by palm socket and thumb base post (palm frame)."""
    x, y, z = thumb_frame()
    _, fo2, _, face = uj_derived(UJ)
    cb_local = (0.0, -face - 4.0, 0.0)                # centre of the base block (thumb frame)
    cb = add(P_CMC, y, cb_local[1])
    w = norm(add((13.0, 23.0, 0.5), cb, -1))          # post direction, toward the carpal block
    return x, y, z, cb, w


def build_thumb_base():
    x, y, z, cb, w = thumb_mount()
    _, fo2, _, face = uj_derived(UJ)
    p = Part("thumb_base")
    p.fork_parent(UJ, 0, 0, hb=8.0, eyelets=False, neck={"Palmar": (1.3, 99), "Dorsal": (1.3, 99)})
    wl = [dot(w, x), dot(w, y), dot(w, z)]            # post direction in the thumb frame
    c0 = (0, -face - 4.0, 0)
    p.rod("MountPost", c0, add(c0, wl, 24.0), 3.4)
    p.fork_parent_cut(UJ, 0, 0, hb=8.0, eyelets=False)
    yc = -face - 4.0
    p.cyl("FlexorGuide", (4.6, yc, -5.2), "+y", 1.1, 10, "cut")       # three thumb flexors share it
    p.cyl("ExtensorGuideR", (4.6, yc, 5.2), "+y", 0.9, 10, "cut")
    p.cyl("ExtensorGuideL", (-4.6, yc, 5.2), "+y", 0.9, 10, "cut")
    PARTS[p.name] = p


def build_palm():
    p = Part("palm")
    fo, fo2, aw, facew = uj_derived(UJW)
    _, f2, _, face = uj_derived(UJ)
    c = UJW["c"]
    # wrist fork (straddles the 12 mm wrist cross)
    p.box("WristLugBar", (-fo2, fo2), (0, aw + 0.5), (-c, c))
    p.cyl("WristLugRound", (0, 0, 0), "+x", c, 2 * fo2)
    # carpus
    p.box("CarpalBlock", (-28, 19), (aw, 30), (-7, 7))
    # rigid 2nd / 3rd metacarpals
    for d in ("index", "middle"):
        mx, my = MCP[d]
        bx, by = MC_BASE[d]
        p.bone("MC_%s_Shaft" % d, (bx, by, 0), (mx, my - face - 4, 0), 5.5, 4.2)
        p.fork_parent(UJ, mx, my, neck=finger_neck(d))
    p.box("PalmWeb", (6, 24), (29, 80), (-2.5, 2.5))
    # 4th / 5th CMC clevises
    for d in ("ring", "little"):
        bx, by = CMC_HINGE[d]
        p.box("CMC_%s_Block" % d, (bx - 6.5, bx + 6.5), (29.5, by), (-5, 5))
        p.clevis(bx, by, 13.0, 5.0)
    # thumb socket boss
    x, y, z, cb, w = thumb_mount()
    p.rod("ThumbBoss", add(cb, w, 10.6), add(cb, w, 27.0), 6.5)
    # ---- cuts
    p.box("WristForkGap", (-fo, fo), (-c - 1.5, aw), (-9, 9), "cut")
    p.cyl("WristFlexPinBore", (0, 0, 0), "+x", UJW["pin"], 2 * fo2 + 2, "cut")
    for d in ("index", "middle"):
        p.fork_parent_cut(UJ, *MCP[d])
    for d in ("ring", "little"):
        bx, by = CMC_HINGE[d]
        a, s = HINGES[d + "_cmc"]
        p.box("CMC_%s_Slot" % d, (bx - TONGUE / 2 - SLOT_CLEAR / 2, bx + TONGUE / 2 + SLOT_CLEAR / 2),
              (by - s, by + 6.5), (-9, 9), "cut")
    p.cyl("CMC_PinBore", (-15.0, CMC_HINGE["ring"][1], 0), "+x", PIN, 28.0, "cut")
    p.rod("ThumbSocket", add(cb, w, 10.4), add(cb, w, 24.4), 3.5, "cut")
    PARTS[p.name] = p


def build_forearm():
    fo, fo2, aw, face = uj_derived(UJW)
    p = Part("forearm_mount")
    wn = round(neck_hw(UJW, max(abs(v) for v in LIMITS["wrist_dev"]), clear=0.4), 2)   # wrist flexes both ways
    p.fork_parent(UJW, 0, 0, hb=7.0, eyelets=False, neck={"Palmar": (wn, 99), "Dorsal": (wn, 99)})
    p.box("Flange", (-20, 20), (-face - 11, -face - 7), (-15, 15))
    p.fork_parent_cut(UJW, 0, 0, hb=7.0, eyelets=False)
    for sx in (-15, 15):
        for sz in (-10, 10):
            p.cyl("M3Hole_%d_%d" % (sx, sz), (sx, -face - 9, sz), "+y", 1.7, 8, "cut")
    PARTS[p.name] = p


SERVO = (20.0, 34.0, 26.0)       # XL330 / XC330 body: width, length, depth (mm)
BAY_X = (-29.0, 0.0, 29.0)
BAY_Y = (-75.0, -115.0, -155.0, -195.0)
SPINE_T = 4.0


def bay_slots():
    """24 servo slots: (index, side, x, y). Side +1 = dorsal face of the spine, -1 = palmar."""
    out, i = [], 0
    for side in (1, -1):
        for y in BAY_Y:
            for x in BAY_X:
                out.append((i, side, x, y))
                i += 1
    return out


def build_drum():
    """Capstan drum that bolts to a servo horn; the tendon pair wraps it in opposite directions."""
    p = Part("capstan_drum")
    p.cyl("Hub", (0, 0, 3.5), "+z", DRUM_R - CH_R, 7.0)
    p.cyl("FlangeBottom", (0, 0, 0.5), "+z", DRUM_R + 2.0, 1.0)
    p.cyl("FlangeTop", (0, 0, 6.5), "+z", DRUM_R + 2.0, 1.0)
    p.cyl("CentreBore", (0, 0, 3.5), "+z", 1.3, 9.0, "cut")
    p.cyl("TendonCrossHole", (0, 0, 3.5), "+x", 0.6, 2 * DRUM_R + 6, "cut")
    for i, (hx, hy) in enumerate(((4.0, 0), (-4.0, 0), (0, 4.0), (0, -4.0))):
        p.cyl("HornScrew%d" % (i + 1), (hx, hy, 3.5), "+z", 1.05, 9.0, "cut")
    PARTS[p.name] = p


def build_forearm_frame():
    """Spine plate carrying 12 servos per face, bolted to the wrist mount flange."""
    _, _, _, face = uj_derived(UJW)
    y0 = -face - 11.0                                    # back of the wrist mount flange
    p = Part("forearm_frame")
    p.box("EndPlate", (-22, 22), (y0 - 4, y0), (-17, 17))
    p.box("Spine", (-45, 45), (-218, y0 - 3.8), (-SPINE_T / 2, SPINE_T / 2))
    p.box("SheathComb", (-45, 45), (-50, -44), (-15, 15))
    for sx in (-15, 15):
        for sz in (-10, 10):
            p.cyl("M3Hole_%d_%d" % (sx, sz), (sx, y0 - 2, sz), "+y", 1.7, 8, "cut")
    n = 0
    for z in (-11.0, -6.0, 6.0, 11.0):
        for k in range(12):
            n += 1
            p.cyl("SheathSeat%02d" % n, (-38.5 + 7.0 * k, -47, z), "+y", 1.05, 8, "cut")
    PARTS[p.name] = p


def build_servo_bank():
    """Reference envelope of the 24 servos and their drums (not a printed part)."""
    p = Part("servo_bank")
    w, l, dpt = SERVO
    for i, side, x, y in bay_slots():
        zc = side * (SPINE_T / 2 + dpt / 2)
        p._f("box", "Servo%02d" % (i + 1), {"length": w, "width": l, "height": dpt}, (x, y, zc), mode="new")
        p._f("cylinder", "Drum%02d" % (i + 1), {"radius": DRUM_R + 2.0, "height": 7.0},
             (x, y + 9.5, side * (SPINE_T / 2 + dpt + 0.5 + 3.5)), mode="new")
    PARTS[p.name] = p


def build_actuators():
    """One servo per joint. Each tendon pair's path is a list of (joint, moment arm mm): the drum
    angle that holds a pose is sum(arm * q) / DRUM_R, so proximal joints are compensated in software."""
    acts = []

    def act(joint, path, model="XL330-M288-T"):
        acts.append({"id": len(acts) + 1, "joint": joint, "servo": model, "drum_radius_mm": DRUM_R,
                     "path": [{"joint": j, "arm_mm": round(r, 2)} for j, r in path]})

    act("wrist_dev", [("wrist_dev", 10.0)], "XC330-M288-T")
    act("wrist_flex", [("wrist_flex", 10.0)], "XC330-M288-T")
    fo = UJ["c"] + UJ["g"]
    abd_arm = fo + UJ["te"] / 2
    tb = [DIGITS["thumb"][k][2] / 2 - 1.8 for k in ("mc", "pp")]
    act("thumb_cmc_abd", [("thumb_cmc_abd", abd_arm)])
    act("thumb_cmc_flex", [("thumb_cmc_flex", 5.2), ("thumb_cmc_abd", 4.6)])
    act("thumb_mcp", [("thumb_mcp", tb[0]), ("thumb_cmc_flex", 5.2), ("thumb_cmc_abd", 4.6)])
    act("thumb_ip", [("thumb_ip", tb[1]), ("thumb_mcp", tb[0]), ("thumb_cmc_flex", 5.2), ("thumb_cmc_abd", 4.6)])
    for d in ("index", "middle", "ring", "little"):
        if d in CMC_HINGE:
            act(d + "_cmc", [(d + "_cmc", 3.5)])
        fb = [DIGITS[d][k][2] / 2 - 1.8 for k in ("pp", "mp")]
        act(d + "_mcp_abd", [(d + "_mcp_abd", abd_arm)])
        act(d + "_mcp_flex", [(d + "_mcp_flex", 7.0)])
        act(d + "_pip", [(d + "_pip", fb[0]), (d + "_mcp_flex", 7.0), (d + "_mcp_abd", -2.5)])
        act(d + "_dip", [(d + "_dip", fb[1]), (d + "_pip", fb[0]), (d + "_mcp_flex", 7.0), (d + "_mcp_abd", 2.5)])
    for a_, (i, side, x, y) in zip(acts, bay_slots()):      # where each drum sits, in the forearm frame
        a_["drum_at"] = [x, y + 9.5, side * (SPINE_T / 2 + SERVO[2] + 0.5 + 3.5)]
        a_["drum_axis"] = [0, 0, side]
    return acts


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
    comp("servo_bank", "servo_bank", "forearm")
    comp("wrist_cross", "cross_wrist", "forearm", None, "wrist_dev", ABD, LIMITS["wrist_dev"])
    comp("palm", "palm", "wrist_cross", None, "wrist_flex", FLEX, LIMITS["wrist_flex"])
    # thumb
    comp("thumb_base", "thumb_base", "palm", frame(x, y, z, P_CMC))
    comp("thumb_cross", "cross_mcp", "thumb_base", None, "thumb_cmc_abd", ABD, LIMITS["thumb_cmc_abd"])
    comp("thumb_mc", "thumb_mc", "thumb_cross", None, "thumb_cmc_flex", FLEX, LIMITS["thumb_cmc_flex"])
    comp("thumb_pp", "thumb_pp", "thumb_mc", trans((0, DIGITS["thumb"]["mc"][0], 0)), "thumb_mcp", FLEX,
         LIMITS["thumb_mcp"])
    comp("thumb_dp", "thumb_dp", "thumb_pp", trans((0, DIGITS["thumb"]["pp"][0], 0)), "thumb_ip", FLEX,
         LIMITS["thumb_ip"])
    for d in ("index", "middle", "ring", "little"):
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
        "name": "ANTHROHAND-R1", "side": "left", "units": {"length": "mm", "angle": "deg"},
        "frame": "palm frame: +X radial (thumb side), +Y distal, +Z dorsal; origin = wrist centre",
        "convention": "T_world(child) = T_world(parent) * T_parent * Rot(axis, q); q=0 is the CAD zero pose",
        "dof": sum(1 for c in comps if c["joint"]), "actuated": 24, "actuators": build_actuators(),
        "feedback": {"position": "12-bit absolute encoder in every servo (4096 counts/rev)",
                     "current": "present-current register in every servo (1 mA units), used as the grip-force signal"},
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
            if c["couple"] and c["joint"] not in q:
                ang = c["couple"]["ratio"] * q.get(c["couple"]["to"], 0.0)
            m = mmul(m, rot_axis(c["axis"], ang))
        world[c["id"]] = m
    return world


def main():
    build_phalanges()
    build_cross("cross_mcp", UJ)
    build_cross("cross_wrist", UJW)
    build_drum()
    build_forearm_frame()
    build_servo_bank()
    heads = {d: build_metacarpal(d) for d in CMC_HINGE}
    build_thumb_base()
    build_palm()
    build_forearm()
    for p in PARTS.values():
        p.dump()
    spec = build_spec(heads)
    spec["parts"] = sorted(PARTS)
    spec["hinge_geometry"] = {k: v for k, v in HINGES.items()}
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
    print("parts:", len(PARTS), "components:", len(spec["components"]), "dof:", spec["dof"])
    print("uj finger (fo, fo2, a, face):", uj_derived(UJ), " wrist:", uj_derived(UJW))
    print("hinges (a, s):", HINGES)
    for n, p in PARTS.items():
        print("%-14s %2d ops %5d bytes" % (n, len(p.ops), len(compact(p.ops))))


if __name__ == "__main__":
    main()
