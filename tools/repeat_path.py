"""Offline repeat-path study, never writes servo commands."""
import json
import numpy as np


def elbow_trace(path):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    samples = [r["data"] for r in rows if r["op"] in ("trajectory_append","poll")
               and r["data"]["active"]]
    if not samples or rows[-1]["data"]["trajectory"]["outcome"] != "completed":
        raise ValueError("incomplete")
    target = np.array([s["target"][3] for s in samples])
    positions = np.array([s["p"][3] for s in samples])
    phase = target[0] - target
    if np.any(np.diff(phase) < 0) or phase[-1] < 420:
        raise ValueError("unexpected path")
    keep = np.r_[np.diff(phase) > 0, True]
    return np.interp(np.arange(10,421,10), phase[keep], (positions-target)[keep])


def update(previous, error, gain=0.5):
    if not 0 < gain <= 1 or np.shape(previous) != np.shape(error):
        raise ValueError("invalid update")
    return np.asarray(previous) - gain * np.asarray(error)


if __name__ == "__main__":
    from pathlib import Path
    paths = [Path(f"local/p9-dev54/forward-100-0{i}.jsonl") for i in (1,2)]
    a,b = map(elbow_trace, paths)
    for prior, held in ((a,b),(b,a)):
        residual = held + update(np.zeros_like(prior), prior)
        print("baseline / predicted MAE", np.mean(abs(held)), np.mean(abs(residual)))
