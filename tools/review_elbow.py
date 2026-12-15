"""Read the existing three elbow trials. No device access or record exports."""
import argparse
import json
from pathlib import Path


def summarize(path):
    entries = json.loads(path.read_text(encoding="utf-8-sig"))
    frames = [e["value"] for e in entries if e["kind"] == "feedback"]
    end = frames[-1]
    active = [s for s in frames if s["trajectory"]["active"]]
    i = end["ids"].index(14)
    fault, stop = end["fault"], end["stop_evidence"]
    if fault["id"] != 14 or fault["reason"] != "stalled":
        raise ValueError("Unexpected fault")
    start = fault["initial"][i]
    reference = next(s for s in active
                     if s["board_compensation"]["requested_targets"][i] == start-32)
    return dict(
        initial=start,
        initial_drive=active[0]["board_compensation"]["command_targets"][i],
        requested=start-32,
        drive=reference["board_compensation"]["command_targets"][i],
        position=reference["positions"][i],
        progress=start-reference["positions"][i],
        fault_delta=fault["target"][i]-start,
        fault_position=fault["positions"][i],
        fault_progress=start-fault["positions"][i],
        supply_mv=fault["supply_mv"],
        age_ms=fault["at_ms"]-fault["samples"][i]["at_ms"],
        stop_verified=stop["verified"],
        stop_ms=stop["verified_at"]-fault["at_ms"],
        hold=stop["goal"][i],
        final=end["positions"][i],
        active_fault=end["fault_active"],
        lease=end["lease"],
        response_wait=end["trajectory"].get("response_wait"),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    folder = parser.parse_args().directory
    for trial in ("JD-0702", "R52-02", "R53-02"):
        path, = folder.glob(f"*/{trial}-*.json")
        print(trial, json.dumps(summarize(path)))
