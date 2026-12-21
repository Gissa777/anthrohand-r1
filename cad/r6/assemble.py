import sys, json
from frame import cad as CAD, out as OUT, cq

sys.path.insert(0, str(CAD / "r5"))
from OCP.gp import gp_Trsf
import numpy as np

sys.path.insert(0, str(CAD))
import generate as G

spec = json.loads((CAD.parent / "design/hand_spec.json").read_text())
from hardware import clamps

spec["hardware_placements"].extend(list(clamps(spec)))
world = G.fk(spec)
assy = cq.Assembly(name="Anthrohand_R6")
cache = {}


def place(i, p, T):
    if p not in cache:
        path = OUT / (p + ".step")
        cache[p] = cq.Compound.makeCompound(
            cq.importers.importStep(
                str(
                    path
                    if path.exists()
                    else next(
                        q
                        for q in (
                            CAD / "r5" / path.name,
                            CAD / "r4" / path.name,
                            CAD / "step" / path.name,
                        )
                        if q.exists()
                    )
                )
            ).vals()
        )
    tr = gp_Trsf()
    tr.SetValues(*np.array(T)[:3].flatten())
    color = (
        "coral"
        if p.endswith("_pad")
        else "slategray"
        if p.startswith(("hw_", "forearm", "drum", "cross"))
        else "ivory"
    )
    color = {
        "controller": "darkgreen",
        "contacts": "gold",
        "bundles": "darkslategray",
        "lead1": "red",
        "lead2": "black",
        "lead3": "green",
        "lead4": "blue",
        "lead5": "orange",
        "lead6": "gray",
    }.get(p, color)
    assy.add(
        cache[p], name=i.replace("/", "_"), loc=cq.Location(tr), color=cq.Color(color)
    )


for c in spec["components"]:
    i, p = c["id"], c["part"]
    place(i, p, world[i])
    if p.endswith("_dp"):
        place(i + "_pad", p + "_pad", world[i])
for name in ("fan_dorsal",):
    place(name, name, world["palm"])
place("mantle", "mantle", world["forearm_frame"])
for ix, h in enumerate(spec["hardware_placements"]):
    if h["part"] == "hw_handctl_pcb":
        continue
    place(str(ix) + "_" + h["id"], h["part"], np.array(world[h["comp"]]) @ h["T"])
for part in ["controller", "zh", "contacts", "bundles"] + [
    "lead" + str(j) for j in range(1, 7)
]:
    place(part, part, np.eye(4))
print(len(assy.children), flush=True)
assy.export(str(OUT / "Anthrohand_R6.step"))
