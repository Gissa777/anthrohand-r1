"""Size trial lengths for a floating palm end, assuming 7 mm socket and 2 mm tube."""

from audit import out, json, np
import csv

paths = json.loads((out.parent / "r5/bridges.json").read_text())
motion = json.loads((out / "motion.json").read_text())
with (out / "sleeves.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        [
            "sleeve",
            "trial_length_mm",
            "neutral_insertion_mm",
            "min_insertion_mm",
            "max_insertion_mm",
            "stroke_mm",
        ]
    )
    for n, s in paths.items():
        changes = [
            v[n]["extension_mm"] for v in motion[n.split("_")[0] + "_cmc"].values()
        ]
        lo, hi = min(changes), max(changes)
        # Keep the two insertion limits equidistant from 2 and 6.75 mm
        neutral = (2 + 6.75 + lo + hi) / 2
        length = (
            np.linalg.norm(np.diff(s["points"], axis=0), axis=1).sum()
            + 2 * 1.04
            - (7 - neutral)
        )
        w.writerow(
            [n]
            + [
                round(x, 3)
                for x in [length, neutral, neutral - hi, neutral - lo, hi - lo]
            ]
        )
