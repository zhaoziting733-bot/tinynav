"""Recompute position error independently from the sampled model poses."""
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def reference(t, rate, offset):
    if rate == 0:
        return 2 * t / 3, offset
    radius = 2 / (3 * rate)
    return radius * math.sin(rate * t), offset + radius * (1 - math.cos(rate * t))


def report(source):
    rows, points = [], []
    repeat = 0
    for line in source.read_text().splitlines():
        if line.startswith("REPEAT "):
            repeat = int(line.split()[1])
        if not line.startswith("DATA "):
            continue
        data = json.loads(line[5:])
        assert len(data["xy"]) == 81 and 1 <= repeat <= 3
        rate, offset = data["turn"], data["offset"]
        label = ("Right" if rate < 0 else "Left" if rate else "Straight") + (" + offset" if offset else "")
        mode = "Preview" if data["preview"] else "Default"
        errors = []
        for sample, (x, y) in enumerate(data["xy"]):
            t = sample / 20
            tx, ty = reference(t, rate, offset)
            errors.append(math.hypot(x - tx, y - ty))
            points.append([repeat, label, mode, t, tx, ty, x, y])
        rms = math.sqrt(statistics.mean(e * e for e in errors))
        assert abs(rms - data["rmse"]) < 1e-9 and abs(errors[-1] - data["final"]) < 1e-9
        rows.append([repeat, label, mode, rate, offset, rms, errors[-1], data["count"], data["commands"]])
    paired = defaultdict(dict)
    groups = defaultdict(lambda: defaultdict(list))
    for run, name, mode, _, _, rms, final, _, _ in rows:
        assert mode not in paired[run, name]
        paired[run, name][mode] = rms, final
        groups[name][mode].append(rms)
    assert len(rows) == 30 and len(paired) == 15 and len(groups) == 5
    assert all(len(g[k]) == 3 for g in groups.values() for k in ["Default", "Preview"])
    for name, data in groups.items():
        print(name, *(round(100 * statistics.mean(data[m]), 3) for m in ("Default", "Preview")))
    for idx, kind in enumerate(("RMSE", "Endpoint")):
        old, new = [[v[m][idx] for v in paired.values()] for m in ("Default", "Preview")]
        a, b = statistics.mean(old), statistics.mean(new)
        print(kind, a, b, 100 * (1 - b / a), sum(x < y for x, y in zip(new, old, strict=True)), "improved")
    print("Counts", min(r[7] for r in rows), max(r[7] for r in rows))
    for file, fields, table in [
        ("trials.csv", "repeat,scenario,mode,rate_rad_s,offset_m,rmse_m,final_m,pose_count,twist_count", rows),
        ("positions.csv", "repeat,scenario,mode,t_s,target_x_m,target_y_m,actual_x_m,actual_y_m", points),
    ]:
        with (ROOT / file).open("w", newline="") as out:
            w = csv.writer(out, lineterminator="\n")
            w.writerow(fields.split(","))
            w.writerows(table)


if __name__ == "__main__":
    report(ROOT / "paired.log")
