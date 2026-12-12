"""Run a simulated transfer batch or inspect a saved teaching result."""

import argparse
from contextlib import closing
import hashlib
import json
from pathlib import Path
import uuid

from ledger import Ledger
from simulation import Scene, Simulator
from transfer import Transfer, metrics


def historical_replay(result_path, program_path=None):
    raw = Path(result_path).read_bytes()
    result = json.loads(raw)
    if result["schema"] != "arm-taught-replay-result/1":
        raise ValueError("Unsupported teaching result")
    segments = result["segments"]
    stages = {stage["name"]: stage["at"] for stage in result["stages"]}
    expected = list(range(26))
    indices = [segment["index"] for segment in segments]
    segment_stages = [
        stage for stage in result["stages"] if stage["name"].startswith("segment-")
    ]
    stage_numbers = [stage["name"].split("-", 2)[1] for stage in segment_stages]
    stage_times = [stage["at"] for stage in segment_stages]
    order_ok = (
        indices == expected
        and stage_numbers == [f"{index:02d}" for index in expected]
        and all(a <= b for a, b in zip(stage_times, stage_times[1:]))
        and stage_times[-1] <= stages["completed"]
    )
    digest = result["source_sha256"]
    program_matches = None
    if program_path is not None:
        program_matches = hashlib.sha256(Path(program_path).read_bytes()).hexdigest() == digest
        if not program_matches:
            raise ValueError("Teaching program does not match the result digest")
    return {
        "schema": "fixed-station-history-review/1",
        "result_sha256": hashlib.sha256(raw).hexdigest(),
        "teaching_program_sha256": digest, "program_hash_matches": program_matches,
        "execution_reported_ok": result["ok"], "segment_count": len(segments),
        "expected_segment_order": order_ok,
        "segments_executed": sum(not segment["skipped"] for segment in segments),
        "segment_to_lift_s": round(stages["completed"] - stage_times[0], 3) if order_ok else None,
        "lift_completed": result["lift_completed"], "automatic_retry": result["automatic_retry"],
        "physical_grasp_verified": result["physical_grasp_verified"],
        "position_tolerance_ticks": result["position_tolerance_ticks"],
        "ab_cycle_verified": False,
        "acceptance_eligible": False,
    }


def batch(ledger, batch_id, count=5, *, simulator_factory=Simulator):
    sample_id = "sim-empty-bottle"
    scene = Scene({"A": sample_id})
    cycles = []
    resets = []
    for index in range(1, count + 1):
        primary = Transfer(
            ledger, simulator_factory(sample_id, scene), f"{batch_id}-AB-{index}", sample_id
        ).run()
        cycles.append(primary)
        if not primary["first_success"] or index == count:
            break
        reset = Transfer(
            ledger, simulator_factory(sample_id, scene, source="B", destination="A"),
            f"{batch_id}-BA-{index}", sample_id,
        ).run()
        resets.append(reset)
        if not reset["first_success"]:
            break
    return {
        "batch_id": batch_id, "simulated": True, "planned_ab": count,
        "batch_passed": len(cycles) == count and all(row["first_success"] for row in cycles),
        "cycles_ab": cycles, "resets_ba": resets, "metrics_ab": metrics(cycles),
        "final_stations": scene.stations,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    simulate = commands.add_parser("simulate")
    simulate.add_argument("--db", type=Path, default=Path("fixed_station_simulation.sqlite3"))
    simulate.add_argument("--batch-id", default=None)
    replay = commands.add_parser("history")
    replay.add_argument("result", type=Path)
    replay.add_argument("--program", type=Path)
    options = parser.parse_args()

    if options.command == "history":
        report = historical_replay(options.result, options.program)
    else:
        ledger = Ledger(options.db)
        with closing(ledger.db):
            report = batch(ledger, options.batch_id or uuid.uuid4().hex)
        if not report["batch_passed"]:
            print(json.dumps(report, indent=2))
            return 1
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
