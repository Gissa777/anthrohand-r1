"""Channel-preserving routing between motor elbows and actual KiCad pin rows."""

from audit import out, spec, np, json
import re
from skimage.graph import route_through_array
from scipy.ndimage import distance_transform_edt, gaussian_filter1d

pcb = (out.parents[1] / "electronics/handctl/handctl.kicad_pcb").read_text()
headers = {}
for f in pcb.split('(footprint "Connector_JST:JST_ZH_B6B-ZR_')[1:]:
    x, y, r = map(float, re.search(r"\(at ([\d.]+) ([\d.]+) ([-\d.]+)", f).groups())
    n = int(re.search('Reference" "J_M(\\d+)"', f)[1])
    headers[n] = [135 - y, -173.5 - (x - 100 + (-3.75 if abs(r) == 180 else 3.75))]
assert len(headers) == 24
origin = np.array([-33, -329, -51])
shape = (67, 150, 10)


def idx(p):
    return tuple(np.rint(p - origin).astype(int))


grid = np.indices(shape).transpose(1, 2, 3, 0) + origin
ports = {}
for a in spec["actuators"]:
    n = a["id"]
    x, y = a["slot"]
    bx, by = headers[n]
    ports[n] = dict(motor=[x, y + 16, -42], board=[bx, by, -51])
for trial in range(10):
    used = np.zeros(shape, bool)
    for p in ports.values():
        for k, v in p.items():
            x, y, z = idx(v)
            used[x, y, z] = True
    for x in [-31, 31]:
        for y in [-177.5, -329.5]:
            used |= (grid[..., 0] - x) ** 2 + (grid[..., 1] - y) ** 2 < 4**2
    order = list(ports)
    if trial:
        np.random.default_rng(trial).shuffle(order)
    for n in order:
        p = ports[n]
        a, b = map(idx, [p["motor"], p["board"]])
        used[a] = used[b] = False
        d = distance_transform_edt(~used)
        cost = np.where(d < 4.2, np.inf, 1 + 1.2 / np.maximum(d, 1))
        try:
            path, total = route_through_array(cost, a, b)
        except ValueError:
            break
        q = np.array(path)
        used[tuple(q.T)] = True
        v = gaussian_filter1d(q.astype(float), 1.6, axis=0, mode="nearest") + origin
        v[0], v[-1] = p["motor"], p["board"]
        p["path"] = v.round(3).tolist()
    else:
        break
else:
    raise RuntimeError(n)
print(trial)
(out / "loom.json").write_text(json.dumps(ports, indent=1))
