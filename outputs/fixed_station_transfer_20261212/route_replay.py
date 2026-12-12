"""Replay the nominal CAD legs through the fixed-station simulator."""

import argparse
from contextlib import closing
from dataclasses import dataclass, field
from functools import partial
from hashlib import sha256
import json
import math
from pathlib import Path

from geometry_demo import ROOT, audit, load_model
from ledger import Ledger
from run_offline import batch
from simulation import Result, Scene, Simulator
from transfer import Transfer, metrics


DEFAULT_SCENE = ROOT / "design/round2-scene.example.json"
MOTION_PHASES = {
    "approach": "approach_open", "descend_pick": "descend_open",
    "lift": "lift_loaded", "transfer": "transfer_loaded", "descend_place": "lower_loaded",
    "retreat": "retreat_open", "return_initial": "return_open",
    "retry_lift": "retry_rise_10mm", "retry_descend": "retry_descend_open",
    "skip_retreat": "retreat_open",
}


@dataclass
class RouteSimulator(Simulator):
    routes: dict = field(default_factory=dict)
    last_contact: list | None = None
    last_angles: list | None = None
    skip_return: bool = False

    def execute(self, phase, attempt):
        if phase not in MOTION_PHASES:
            return super().execute(phase, attempt)

        direction = f"{self.source}_to_{self.destination}"
        if phase == "skip_retreat" or (phase == "return_initial" and self.skip_return):
            direction = f"{self.destination}_to_{self.source}"
        path_name = MOTION_PHASES[phase]
        points = self.routes[direction][path_name]["points"]
        start = points[0]
        if self.last_contact is not None and (
            math.dist(self.last_contact, start["contact_B_mm"]) > 1e-6
            or math.dist(self.last_angles, start["joint_deltas_deg"]) > 1e-6
        ):
            return Result("route_discontinuous", {"direction": direction, "leg": path_name})

        began = self.elapsed_ms
        result = super().execute(phase, attempt)
        duration = self.elapsed_ms - began
        count = len(points)
        # Inject the fault midway through the leg and stop advancing its sample clock.
        reached = count - 1 if result.code == "ok" else (count - 1) // 2
        times = [began + round(duration * index / (count - 1)) for index in range(reached + 1)]
        self.elapsed_ms = times[-1]
        end = points[reached]
        self.last_contact = end["contact_B_mm"]
        self.last_angles = end["joint_deltas_deg"]
        self.skip_return |= phase == "skip_retreat"
        actual = dict(result.actual)
        if result.code == "dropped":
            self.scene.held = None
            actual["sample_location"] = "unknown_after_drop"
        if result.code == "ok" and phase in {"lift", "retry_lift"}:
            measure = "lift_mm" if phase == "lift" else "delta_z_mm"
            actual[measure] = end["contact_B_mm"][2] - start["contact_B_mm"][2]
        actual["trajectory"] = {
            "direction": direction, "leg": path_name, "sample_times_ms": times,
            "last_sample_index": reached, "planned_samples": count,
        }
        return Result(result.code, actual)


def scene_fingerprint(scene):
    raw = json.dumps(scene, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return sha256(raw.encode()).hexdigest()


def clearance_report(geometry, error_input=None):
    nominal = geometry["synthetic_clearance_mm"]
    result = {
        "nominal_mm": nominal,
        "minimum_nominal_mm": min(nominal.values()),
        "minimum_nominal_check": min(nominal, key=nominal.get),
        "nominal_rejections": [key for key, value in nominal.items() if value <= 0],
        "additional_error_status": "unavailable",
        "adjusted_checks": {},
        "pending_checks": sorted(nominal),
        "minimum_adjusted_mm": None,
        "adjusted_rejections": [],
    }
    if error_input is None:
        return result
    if (error_input.get("schema") != "fixed-station-additional-error/1"
            or error_input.get("model_profile_sha256") != geometry["model_profile_sha256"]
            or error_input.get("scene_fingerprint") != geometry["scene_fingerprint"]):
        raise ValueError("Additional errors must match the sampled CAD model and scene")
    if not isinstance(error_input.get("source"), str) or not error_input["source"].strip():
        raise ValueError("Name the source and scope of the additional error")
    bounds = error_input.get("checks")
    if not isinstance(bounds, dict) or not bounds or bounds.keys() - nominal.keys():
        raise ValueError("Provide errors for one or more known clearance checks")

    adjusted = {}
    for key, bound in bounds.items():
        if not isinstance(bound, dict):
            raise ValueError(f"{key}: expected an error bound object")
        sample = bound.get("sampled_max_mm")
        upper = bound.get("upper_bound_mm")
        if not all(type(value) in (int, float) and math.isfinite(value) and value >= 0
                   for value in (sample, upper)) or upper < sample:
            raise ValueError(f"{key}: expected a non-negative witness and upper bound")
        adjusted[key] = {
            "sampled_residual_mm": nominal[key] - sample,
            "bounded_residual_mm": nominal[key] - upper,
        }
    minimum = min(adjusted, key=lambda key: adjusted[key]["bounded_residual_mm"])
    return {
        **result, "additional_error_status": "applied", "additional_error": error_input,
        "adjusted_checks": adjusted,
        "pending_checks": sorted(nominal.keys() - adjusted.keys()),
        "minimum_adjusted_mm": adjusted[minimum]["bounded_residual_mm"],
        "minimum_adjusted_check": minimum,
        "adjusted_rejections": [key for key, values in adjusted.items()
                                if values["bounded_residual_mm"] <= 0],
    }


def evidence(ledger, summary):
    return {"summary": summary, "timeline": ledger.events(summary["run_id"])}


def run_scenario(simulator_factory, name, **options):
    sample = "sim-empty-bottle"
    # Use an isolated task ledger so manual-confirmation cases preserve their lock.
    ledger = Ledger(":memory:")
    with closing(ledger.db):
        worker = simulator_factory(sample, Scene({"A": sample}), **options)
        summary = Transfer(ledger, worker, name, sample).run()
        return evidence(ledger, summary)


def replay(scene, error_input=None):
    geometry = audit(load_model(), scene, include_points=True)
    geometry["scene_fingerprint"] = scene_fingerprint(scene)
    margins = clearance_report(geometry, error_input)
    report = {
        "schema": "fixed-station-route-replay/1", "physical_verified": False,
        "geometry": geometry, "clearance": margins,
    }
    if margins["nominal_rejections"] or margins["adjusted_rejections"]:
        return {**report, "status": "clearance_rejected",
                "nominal_batch": None, "fault_scenarios": None}

    routes = {
        direction: {leg["phase"]: leg for leg in legs}
        for direction, legs in geometry["paths"].items()
    }
    make_simulator = partial(RouteSimulator, routes=routes)
    ledger = Ledger(":memory:")
    with closing(ledger.db):
        normal = batch(ledger, "D-R3-NOMINAL", simulator_factory=make_simulator)
        # Batch intentionally runs AB/BA alternately on one shared bottle.
        ordered = sorted(normal["cycles_ab"] + normal["resets_ba"],
                         key=lambda row: (int(row["run_id"].split("-")[-1]), row["source"]))
        timelines = []
        batch_time = 0
        for row in ordered:
            logged = evidence(ledger, row)
            timelines.append({"batch_start_ms": batch_time, **logged})
            batch_time += logged["timeline"][-1]["elapsed_ms"]
        nominal = {
            **normal, "metrics_ba": metrics(normal["resets_ba"]),
            "batch_duration_ms": batch_time, "timelines": timelines,
        }

    scenarios = {
        "single_miss_recovered": run_scenario(make_simulator, "single_miss_recovered", misses=1),
        "second_miss_skipped": run_scenario(make_simulator, "second_miss_skipped", misses=2),
        "drop_aborts": run_scenario(make_simulator, "drop_aborts", fault_at="transfer",
                                     fault_code="dropped"),
        "stop_failure_aborts": run_scenario(make_simulator, "stop_failure_aborts", fault_at="transfer",
                                            stop_works=False),
    }
    expected = {
        "single_miss_recovered": ("completed", None),
        "second_miss_skipped": ("skipped_grasp", None),
        "drop_aborts": ("manual_confirmation", "dropped"),
        "stop_failure_aborts": ("manual_confirmation", "stop_failure"),
    }
    faults_pass = all((scenarios[name]["summary"]["status"], scenarios[name]["summary"]["error"])
                      == result for name, result in expected.items())
    return {
        **report, "status": "passed" if normal["batch_passed"] and faults_pass else "failed",
        "nominal_batch": nominal, "fault_scenarios": scenarios,
        "fault_metrics": metrics([case["summary"] for case in scenarios.values()]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--additional-error", type=Path)
    options = parser.parse_args()
    raw = options.scene.read_bytes()
    additional = (
        json.loads(options.additional_error.read_bytes()) if options.additional_error else None
    )
    report = replay(json.loads(raw), additional)
    report["scene_sha256"] = sha256(raw).hexdigest()
    print(json.dumps(report, separators=(",", ":"), allow_nan=False))
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
