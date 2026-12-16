"""Offline dev54 calibration. No transport, actuator commands or firmware writes."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from arm2.kinematics import from_ticks

IDS = (11, 12, 13, 14, 15, 1)


def features(axis, target, direction, gravity):
    shoulder, forearm, tool = np.cumsum(np.radians(from_ticks(target)[1:]))
    values = [1, np.sign(direction)]
    if gravity and axis in (12, 13, 14, 15):
        if axis in (12, 13):
            values.extend([np.sin(shoulder), np.cos(shoulder)])
        if axis != 15:
            values.append(np.cos(forearm))
        values.extend([np.cos(tool), np.sin(tool)])
    return values


def fit(x, y):
    """Huber IRLS with ridge regularization on standardized nonconstant terms."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    mean, scale = x.mean(0), x.std(0)
    mean[0] = 0
    scale[scale < 1e-8] = 1
    z = (x - mean) / scale
    penalty = np.eye(z.shape[1]) * 2
    penalty[0, 0] = 0
    beta = np.zeros(z.shape[1])
    for _ in range(30):
        weights = np.minimum(1, 2 / np.maximum(abs(y - z @ beta), 1e-9))
        a = z.T * weights
        update = np.linalg.solve(a @ z + penalty, a @ y)
        if np.max(abs(update - beta)) < 1e-6:
            beta = update
            break
        beta = update
    return lambda point: float(((point - mean) / scale) @ beta)


def read_trial(path):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    starts = [r["data"] for r in rows if r["op"] == "trajectory_begin"]
    ends = [r["data"] for r in rows if r["op"] == "poll" and r["data"]["traj"] == "completed"]
    if len(starts) != 1 or not ends:
        return []
    start, end, last = starts[0], ends[0], rows[-1]["data"]
    if not (start["id"] == end["id"] == last["trajectory"]["id"]
            and last["stationary"] and not last["lease"] and not last["fault_active"]
            and last["feedback_valid"] and last["stop_evidence"]["verified"]):
        return []
    hot = any(not s["valid"] or not 0 < s["raw"][7] < 65
              for r in rows if r["op"] == "status" for s in r["data"]["samples"])
    result = []
    for i, axis in enumerate(IDS):
        u = end["goal"][i] - start["goal"][i]
        if not u:
            continue
        b0 = start["goal"][i] - start["p"][i]
        b1 = end["goal"][i] - last["positions"][i]
        target = [x + g - h for x, g, h in zip(start["p"], end["goal"], start["goal"])]
        result.append(dict(file=path.name, axis=axis, u=u, b0=b0, b1=b1,
                           error=b0-b1, hot=hot, target=target))
    return result


def evaluate(rows, gravity):
    for axis in IDS:
        group = [r for r in rows if r["axis"] == axis]
        for size in sorted({abs(r["u"]) for r in group}):
            train = [r for r in group if abs(r["u"]) != size]
            if min(sum(r["u"] * d > 0 for r in train) for d in (-1, 1)) < 3:
                continue
            def point(r):
                return features(axis, r["target"], r["u"], gravity)
            model = fit([point(r) for r in train], [r["b1"] for r in train])
            for r in group:
                if abs(r["u"]) == size:
                    r["estimate"] = model(point(r)) - r["b0"]
    pairs = {r["file"]: r for r in rows if r["axis"] == 13}
    for r in rows:
        if "estimate" not in r or r["axis"] == 13:
            continue
        if r["axis"] == 12:
            other = pairs[r["file"]]
            if other["u"] != -r["u"] or "estimate" not in other:
                raise ValueError("unpaired shoulder")
            correction = round((r["estimate"] - other["estimate"]) / 2)
            other["candidate"] = -correction
        else:
            correction = round(r["estimate"])
        r["candidate"] = correction
    for r in rows:
        if "candidate" in r:
            r["residual"] = r["error"] + r["candidate"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    raw = [r for f in sorted(args.directory.glob("JD-*.jsonl")) for r in read_trial(f)]
    with args.output.open("w", newline="", encoding="utf-8-sig") as out:
        writer = csv.DictWriter(out, fieldnames=["sample","model","file","axis","u","b0","b1",
                                                  "error","hot","target","estimate","candidate","residual"])
        writer.writeheader()
        for clean in (True, False):
            for gravity in (False, True):
                sample = "filtered" if clean else "all"
                model = "pose" if gravity else "direction"
                rows = [dict(r, sample=sample, model=model) for r in raw if not clean or not r["hot"]]
                evaluate(rows, gravity)
                writer.writerows(rows)
                for axis in IDS:
                    group = [r for r in rows if r["axis"] == axis and "residual" in r]
                    if group:
                        print(sample, model, axis, len(group),
                              *(round(np.mean([abs(r[k]) for r in group]), 3) for k in ("error","residual")))


if __name__ == "__main__":
    main()
