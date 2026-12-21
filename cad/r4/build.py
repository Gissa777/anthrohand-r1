"""Run from any directory. Source dimensions from the R3 Chudware batches."""

import json
from pathlib import Path
import cadquery as cq
import trimesh
import sys

OUT = Path(__file__).resolve().parent
CAD = OUT.parent
MESH = CAD.parent / "docs/meshes/r4"


def save(s, name):
    s = s.clean()
    assert s.isValid() and len(s.Solids()) == 1, name
    s.exportStep(str(OUT / (name + ".step")))
    path = str(MESH / (name + ".stl"))
    s.exportStl(path, tolerance=0.015, angularTolerance=0.12, relative=False)
    m = trimesh.load(path)
    assert m.is_volume and m.body_count == 1, name
    print(name, round(s.Volume(), 2), flush=True)


def primitive(f, r=0):
    p = f["params"]
    v = cq.Vector(*f["at"])
    if f["type"] == "box":
        b = cq.Workplane().box(p["length"], p["width"], p["height"])
        if r:
            b = b.edges("|Y").fillet(r)
        return b.val().translate(v)
    a = f.get("axis", "+z")
    u = cq.Vector(
        *({"+x": [1, 0, 0], "+z": [0, 0, 1]}[a] if isinstance(a, str) else a)
    ).normalized()
    if f["type"] == "torus":
        return cq.Solid.makeTorus(p["major_r"], p["minor_r"], v, u)
    assert f["type"] == "cylinder"
    if f.get("centered", True):
        v = v - u * (p["height"] / 2)
    return cq.Solid.makeCylinder(p["radius"], p["height"], v, u)


def section(y, w, t, r):
    return (
        cq.Sketch()
        .rect(w, t)
        .vertices()
        .fillet(r)
        .reset()
        .faces()
        .val()
        .outerWire()
        .rotate((0, 0, 0), (1, 0, 0), 90)
        .translate((0, y, 0))
    )


def link(name):
    fs = {
        o["feature"]["name"]: o["feature"]
        for o in json.loads((CAD / "ops" / (name + ".json")).read_text())
    }
    s = None
    for key, f in fs.items():
        if key.startswith(("Shaft", "SheathRidge")) or key == "Fingertip":
            continue
        if key == "BaseCollar":
            w, t = f["params"]["length"], f["params"]["height"]
            y = f["at"][1] - 1.25
            h = fs["HeadBlock"]
            end = h["at"][1] - h["params"]["width"] / 2
            # A continuous waist with broad flats over the passing lines
            b = cq.Solid.makeLoft(
                [
                    section(y + (end - y) * a, w * k, t, rad)
                    for a, k, rad in [
                        (0, 1, 2.5),
                        (0.28, 0.92, 2.8),
                        (0.62, 0.87, 2.9),
                        (1, h["params"]["length"] / w, 2.5),
                    ]
                ]
            )
        elif key == "Body" and "Fingertip" in fs:
            w, t = f["params"]["length"], f["params"]["height"]
            blank = primitive(f).fuse(primitive(fs["Fingertip"])).clean()
            # Round both lateral rims, preserving the proximal mating plane.
            b = cq.Workplane(obj=blank).edges("|Y").fillet(2.6).val()
        elif key == "PadSeat":
            x, y, z = f["at"]
            width = w - 5.8
            length = f["params"]["width"] - 1.8
            y -= 0.8
            b = (
                cq.Workplane()
                .box(width, length, 2)
                .edges("|Z")
                .fillet(1.6)
                .val()
                .translate((0, y, -t / 2 - 0.2))
            )
            pad = [
                {"op": "add_feature", "feature": feat}
                for feat in [
                    dict(
                        type="box",
                        name="Contact",
                        params=dict(
                            length=round(width - 0.4, 3),
                            width=round(length - 0.4, 3),
                            height=2,
                        ),
                        at=[0, round(y, 4), round(-t / 2 - 0.3, 4)],
                    ),
                    dict(
                        type="fillet",
                        name="Plan",
                        params=dict(radius=1.4),
                        refs=dict(edges=dict(of="edge", parallel="z")),
                    ),
                    dict(
                        type="fillet",
                        name="Roll",
                        params=dict(radius=0.85),
                        refs=dict(edges=dict(of="edge", side="bottom")),
                    ),
                ]
            ]
            (OUT / (name + "_pad.json")).write_text(json.dumps(pad, indent=2) + "\n")
        else:
            b = primitive(f, 2.5 if key in ("Body", "HeadBlock") else 0)
        s = b if s is None else s.cut(b) if f.get("mode") == "cut" else s.fuse(b)
    save(s, name)


if __name__ == "__main__":
    for n in sys.argv[1:]:
        link(n)
