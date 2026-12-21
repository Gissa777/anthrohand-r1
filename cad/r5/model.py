from pathlib import Path
import sys, json
import cadquery as cq
import trimesh as tm

OUT = Path(__file__).resolve().parent
CAD = OUT.parent
MESH = CAD.parent / "docs/meshes/r5"
sys.path.insert(0, str(CAD / "r4"))
from build import primitive


def original(n):
    return cq.importers.importStep(str(CAD / "step" / (n + ".step"))).val()


def save(s, n):
    s = s.clean()
    print(n, len(s.Solids()), s.Volume(), s.isValid(), flush=True)
    assert len(s.Solids()) == 1 and s.isValid()
    s.exportStep(str(OUT / (n + ".step")))
    s.exportStl(
        str(MESH / (n + ".stl")), tolerance=0.025, angularTolerance=0.14, relative=False
    )
    m = tm.load(MESH / (n + ".stl"))
    assert m.is_volume and m.body_count == 1


def box(x, y, z, w, l, h, r=0, axis="X"):
    b = cq.Workplane().box(w, l, h)
    if r:
        b = b.edges("|" + axis).fillet(r)
    return b.val().translate((x, y, z))


def forearm():
    s = original("forearm_frame")
    # Drop window stops short of PCB pillars. Keep a bridge under both upper combs.
    s = s.cut(box(0, -153, -1, 56, 64, 27)).cut(box(29, -153, 0, 4.6, 64, 24))
    s = s.cut(box(-26.4, -165, 23.8, 2.7, 5, 4.5))
    # Free the wrist approach and curve side rails around the PCB.
    s = s.cut(box(0, -135, -57, 90, 72, 78, 14))
    s = s.cut(box(0, -253, -27, 90, 134, 32, 15))
    s = s.cut(box(0, -268, 26, 90, 170, 38, 17))
    s = s.cut(box(0, -360, -20, 100, 24, 120))
    s = s.intersect(box(0, -229, -14, 76, 239, 112, 11, "Z"))
    # Flush fastener heads below rotating flanges
    holes = []
    for o in json.loads((CAD / "ops/forearm_frame.json").read_text()):
        f = o["feature"]
        if f["name"].startswith("MotorScrew"):
            x, y, z = f["at"]
            holes.append(cq.Solid.makeCone(0.84, 1.92, 1.08, (x, y, -3.02)))
    s = s.cut(*holes)
    save(s, "forearm_frame")


def thumb():
    fs = {
        o["feature"]["name"]: o["feature"]
        for o in json.loads((CAD / "ops/thumb_base.json").read_text())
    }
    p = fs["MountPost"]
    u = cq.Vector(*p["axis"]).normalized()
    v = cq.Vector(*p["at"])
    # Carry load across the span from the guide to the socket mouth.
    b = cq.Solid.makeCone(4, 5.6, 9.8, v, u)
    b = b.intersect(box(0, -12.4, 0, 40, 8.15, 30))
    # Restore the old off-axis cross-hole within the post, then align a shallow seat with the palm.
    import numpy as np

    sys.path.insert(0, str(CAD))
    import generate as G

    T = np.linalg.inv(
        G.fk(json.loads((CAD.parent / "design/hand_spec.json").read_text()))[
            "thumb_base"
        ]
    )
    center = T @ [*G.thumb_set_screw()[0], 1]
    axis = T[:3, 2]
    seat = cq.Solid.makeCylinder(1.25, 5, tuple(center[:3] + axis * 2.2), tuple(axis))
    s = original("thumb_base").fuse(primitive(p)).fuse(b).cut(seat)
    for k, f in fs.items():
        if k.startswith(("Guide", "RadialGuide")) and f.get("mode") == "cut":
            s = s.cut(primitive(f))
    save(s, "thumb_base")


def palm():
    # Asymmetric dorsal arch bridging the mobile metacarpals without fastening to them.
    wires = []
    for y, x, z, w, h in [
        (26, 5, 14, 6, 1.4),
        (33, 1, 15.2, 20, 2.1),
        (46, -1, 15.9, 30, 2.6),
        (59, 0, 16.3, 32, 2.8),
        (68, 5, 16.8, 26, 2.5),
        (76, 14, 16.5, 14, 2),
        (80, 18, 16, 5, 1.3),
    ]:
        wires.append(cq.Workplane("XZ", origin=(x, y, z)).ellipse(w, h).val())
    hood = cq.Solid.makeLoft(wires)
    foot = (
        cq.Workplane("XY", origin=(0, 0, 2.65))
        .polyline([(11.5, 59), (15.3, 59), (19.2, 73), (13, 73)])
        .close()
        .extrude(13.6)
        .edges("|Z")
        .fillet(1.3)
        .val()
    )
    save(hood.fuse(foot), "fan_dorsal")


if __name__ == "__main__":
    for n in sys.argv[1:]:
        globals()[n]()
