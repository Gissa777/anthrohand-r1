import sys
from model import original, save, cq, box
from audit import routes, np

targets = {
    "palm": ["Ch_thumb_cmc_flex_F_16", "Ch_thumb_mcp_F_16"],
    "carpal": ["Ch_wrist_flex_F_27", "Ch_wrist_flex_E_47"],
    "forearm_mount": ["Ch_wrist_dev_F_1", "Ch_wrist_dev_E_1"],
}
for n, labels in targets.items():
    if len(sys.argv) > 1 and n not in sys.argv[1:]:
        continue
    s = original(n)
    for i in routes["channels"][n]:
        if i["label"] not in labels:
            continue
        a, b = np.array(i["p0"]), np.array(i["p1"])
        if n == "forearm_mount":
            a, b = b, a
        u = (b - a) / np.linalg.norm(b - a)
        s = s.cut(
            cq.Solid.makeCylinder(
                0.54, 1.1 if n == "forearm_mount" else 2.4, tuple(b - u * 0.5), tuple(u)
            )
        )
    if n == "forearm_mount":
        s = s.intersect(box(0, -80, 0, 58.82, 90, 44.02, 4.5, "Y"))
    if n == "palm":
        ports = []
        for item in routes["channels"]["palm"]:
            if item["label"].startswith("Stop_"):
                a, b = np.array(item["p0"]), np.array(item["p1"])
                u = (b - a) / np.linalg.norm(b - a)
                ports.append(cq.Solid.makeCylinder(1.24, 6, tuple(b - u), tuple(u)))
        s = s.cut(*ports)
    if n == "palm":
        from model import OUT

        assert s.isValid() and len(s.Solids()) == 1
        s.exportStep(str(OUT / "palm.step"))  # use Chudware validated STL export
    else:
        save(s, n)
