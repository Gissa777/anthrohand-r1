"""Use the populated HandCtl STEP proxies and replace the 24 ZH placeholders."""

from frame import cq, out, cad, meshes
import numpy as np, json

V = cq.Vector


def box(p, d):
    return cq.Workplane().box(*d).val().translate(tuple(p))


def rod(a, b, r):
    v = V(*b) - V(*a)
    return cq.Solid.makeCylinder(r, v.Length, V(*a), v.normalized())


def export(n, parts):
    s = cq.Compound.makeCompound(parts)
    assert s.isValid(), n
    print(n, len(s.Solids()), flush=True)
    s.exportStep(str(out / (n + ".step")))
    if n == "bundles":
        return
    s.exportStl(
        str(meshes / (n + ".stl")),
        tolerance=0.03,
        angularTolerance=0.27,
        relative=False,
    )


loom = json.loads((out / "loom.json").read_text())
board = []
pins = []
plugs = []
sheaths = []
tails = [[] for _ in range(6)]
for item in cq.importers.importStep(
    str(cad.parent / "electronics/handctl/handctl.step")
).vals():
    part = item.rotate((0, 0, 0), (0, 0, 1), -90).translate((135, -73.5, -66.1))
    b = part.BoundingBox()
    if any(
        abs(b.center.x - p["board"][0]) < 0.5 and abs(b.center.y - p["board"][1]) < 0.5
        for p in loom.values()
    ):
        continue
    board.append(part)
assert len(board) == 264, len(board)
for x in [-31, 31]:
    for y in [-177.5, -329.5]:
        board.append(
            cq.Workplane()
            .circle(3)
            .circle(1.7)
            .extrude(10)
            .val()
            .translate((x, y, -64.5))
        )
export("controller", board)
for key, p in loom.items():
    x, y, z = p["motor"]
    u, v, _ = p["board"]
    # Right-angle side entry, plug, board wafer, plug. Nominal mating envelopes.
    plugs.extend(
        [
            box((x, y - 7.75, -36.5), (10.5, 4.5, 3.5)),
            box((x, y - 3.75, -36.5), (9.5, 3.5, 3.1)),
            box((u, v, -62.25), (3.5, 10.5, 4.5)),
            box((u, v, -58.75), (3.1, 9.5, 2.5)),
        ]
    )
    for j in range(6):
        off = (j - 2.5) * 1.5
        pin = v + off * (1 if int(key) <= 12 else -1)
        pins.extend(
            [
                rod((x + off, y - 10, -36.5), (x + off, y - 6, -36.5), 0.25),
                rod((u, pin, -67.9), (u, pin, -61), 0.25),
            ]
        )

        dx, dy = (j // 2 - 1) * 0.94, (j % 2 - 0.5) * 0.98
        motor = [
            (x + off, y - 2, -36.5),
            (x + off, y - 0.7, -36.5),
            (x + dx, y + dy, -40.4),
            (x + dx, y + dy, -42),
        ]
        boardend = [
            (u, pin, -57.5),
            (u, pin, -56),
            (u + dy, v + dx * (1 if int(key) <= 12 else -1), -52),
            (u + dy, v + dx * (1 if int(key) <= 12 else -1), -51),
        ]
        for pts in [motor, boardend]:
            for a, b in zip(pts, pts[1:]):
                tails[j].append(rod(a, b, 0.34))
    # Approximate six-wire cable as a circular packing envelope along the routed spline
    pts = np.array(p["path"])
    curve = cq.Edge.makeSplineApprox([V(*a) for a in pts], tol=0.24, minDeg=2, maxDeg=3)
    wire = cq.Wire.makeCircle(1.41, curve.startPoint(), curve.tangentAt(0))
    sweep = cq.Solid.sweep(wire, [], curve)
    if not sweep.isValid():
        print("segmented", key, flush=True)
        sheaths.extend(rod(a, b, 1.41) for a, b in zip(pts, pts[1:]))
    else:
        sheaths.append(sweep)
export("zh", plugs)
export("contacts", pins)
for i, t in enumerate(tails):
    export("lead" + str(i + 1), t)
export("bundles", sheaths)
import trimesh as tm


def tube(solid):
    # Use the validated sweep's tessellation without welding vertices of adjacent solids.
    verts, faces = solid.tessellate(0.06, 0.35)
    return tm.Trimesh([v.toTuple() for v in verts], faces)


tm.util.concatenate([tube(s) for s in sheaths]).export(meshes / "bundles.stl")
