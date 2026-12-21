from pathlib import Path
import json
import cadquery as cq
import trimesh

out = Path(__file__).resolve().parent
cad = out.parent
meshes = cad.parent / "docs/meshes/r6"


def save(s, n):
    assert s.isValid() and len(s.Solids()) == 1
    s.exportStep(str(out / (n + ".step")))
    p = meshes / (n + ".stl")
    s.exportStl(str(p), tolerance=0.02, angularTolerance=0.13, relative=False)
    assert trimesh.load(p).is_volume


if __name__ == "__main__":
    s = cq.importers.importStep(str(cad / "r5/forearm_frame.step")).val()
    cuts = []
    for op in json.loads((cad / "ops/forearm_frame.json").read_text()):
        f = op["feature"]
        k = f["name"]
        if k.startswith("EndHole"):
            x, y, z = f["at"]
            cuts.append(cq.Solid.makeCone(1.72, 1.26, 1.8, (x, -121.1, z), (0, 1, 0)))
        if k.startswith("Comb") and ("Slot" in k or "Hole" in k):
            x, y, z = f["at"]
            if "Slot" in k:
                cuts.append(
                    cq.Workplane()
                    .box(2.72, 4, f["params"]["height"])
                    .val()
                    .translate((x, y, z))
                )
            else:
                cuts.append(cq.Solid.makeCylinder(1.36, 4, (x, y - 2, z), (0, 1, 0)))
    for part in (cuts[: len(cuts) - 48], cuts[-48:]):
        s = s.cut(*part).clean()
    # Clearance for the two outer rear elbows and plug housings above the insert zone.
    relief = (
        cq.Workplane()
        .box(59.8, 17, 10)
        .edges("|Y")
        .fillet(1.4)
        .val()
        .translate((0, -330, -37))
    )
    s = s.cut(relief).clean()
    save(s, "forearm_frame")
