"""Offline replay of one dev54 shoulder Jog. Never authorizes motion."""
import argparse
import json
from pathlib import Path


def pair(values):
    return values[1:3]


def review(rows):
    stops = [i for i, r in enumerate(rows) if r.get("op") == "stop"]
    if len(stops) != 1:
        raise ValueError("expected one stop")
    i = stops[0]
    jog = [r for r in rows[:i] if r.get("op") == "jog"]
    if not jog or any(r.get("op") == "jog" for r in rows[i:]):
        raise ValueError("expected jog before stop")
    base = pair(rows[0]["data"]["positions"])
    goals = [pair(r["data"]["goal"]) for r in jog]
    delta = goals[-1][0] - goals[0][0]
    if not delta or any(sum(g) != 4096 for g in goals):
        raise ValueError("ambiguous shoulder drive")
    sign = 1 if delta > 0 else -1

    def progress(p):
        return [sign * (p[0] - base[0]), sign * (base[1] - p[1])]

    pos = [pair(r["data"]["p"]) for r in jog]
    steps = [progress(p) for p in pos]
    gap = [abs(m - f) for m, f in steps]
    onset = [next((round(1000 * (r["end"] - jog[0]["start"]))
                   for r, step in zip(jog, steps) if step[k] > 0), None) for k in (0, 1)]
    tail = [r["data"] for r in rows[i+1:] if r.get("op") == "status"]
    if not tail:
        raise ValueError("missing stop feedback")
    last = tail[-1]
    evidence = last.get("stop_evidence") or {}
    verified = (evidence.get("verified") and evidence.get("mask") == 63
                and evidence.get("stable_frames", 0) >= 3 and last["stationary"]
                and last["feedback_valid"] and last["state"] == "ready"
                and not last["lease"] and not last["fault_active"])
    stable = []
    for s in reversed(tail):
        if (not s["stationary"] or not s["feedback_valid"] or s["fault_active"]
                or s["lease"] or s["positions"] != last["positions"]):
            break
        stable.append(s)
    span = min((stable[0]["samples"][k]["at_ms"] - stable[-1]["samples"][k]["at_ms"]
                for k in (1, 2)), default=0) if stable else 0
    outcome = ("progress_guard" if max(gap) > 5 else
               "no_motion" if all(p == base for p in pos) else
               "both_reached_12" if min(steps[-1]) >= 12 else "partial")
    return dict(direction=sign, start=base, first_goal=goals[0], onset_ms=onset,
                jog_progress=steps[-1], max_gap=max(gap),
                signed_pair=[sum(p)-4096 for p in (base, pos[-1], pair(last["positions"]))],
                final_progress=progress(pair(last["positions"])), outcome=outcome,
                stop_verified=bool(verified), stable_ms=span,
                stop_ms=evidence["verified_at"]-evidence["requested_at"] if verified else None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path)
    for path in parser.parse_args().paths:
        print(json.dumps(dict(file=path.name, **review(
            [json.loads(line) for line in path.read_text(encoding="utf-8-sig").splitlines()]))))
