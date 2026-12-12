"""Sample a two-station nominal CAD path and evaluate synthetic clearance budgets."""

import argparse
import json
import math
from pathlib import Path
import sys

from transfer import MIN_LIFT_MM, RETRY_LIFT_MM

ROOT = Path(__file__).resolve().parent
CAD_ROOT = ROOT.parent / "angle_control_20261211"
MAX_POINT_SPACING_MM = 5
MAX_FK_ERROR_MM = 1e-6


def load_model():
    sys.path.insert(0, str(CAD_ROOT))
    from app.cad_tool import load_cad_tool_model
    from app.model import default_config

    return load_cad_tool_model(default_config())


def open_approach_lift(s):
    # Raise the open fingers above the occupied bottle before lateral motion.
    return max(
        s["transfer_lift_mm"],
        s["bottle_height_mm"] - s["grip_height_mm"] + s["fingers_down_from_grip_mm"]
        + s["vertical_allowance_mm"] + s["open_depart_extra_mm"],
    )


def clearance(scene):
    s = scene
    station_separation = math.dist(
        s["support_centers_B_mm"]["A"][:2], s["support_centers_B_mm"]["B"][:2]
    )
    lift = s["transfer_lift_mm"]
    approach_lift = open_approach_lift(s)
    grip = s["grip_height_mm"]
    vertical = s["vertical_allowance_mm"]
    lateral = s["lateral_allowance_mm"]
    lower = min(lift, lift + grip - s["tool_and_cable_down_from_grip_mm"])
    upper = max(lift + s["bottle_height_mm"], lift + grip + s["tool_and_cable_up_from_grip_mm"])
    return {
        "open_jaw_side": (s["open_jaw_width_mm"] - s["max_diameter_in_jaw_sweep_mm"]) / 2 - lateral,
        "finger_over_holder_rim": grip - s["fingers_down_from_grip_mm"] - s["holder_rim_above_support_mm"] - vertical,
        "holder_entry_radial": (s["holder_entry_diameter_mm"] - s["bottle_base_diameter_mm"]) / 2 - s["insertion_radial_error_mm"],
        "holder_seat_radial": (s["holder_seat_diameter_mm"] - s["bottle_base_diameter_mm"]) / 2 - s["insertion_radial_error_mm"],
        "open_fingers_to_neighbor_holder": station_separation - s["holder_outer_diameter_mm"] / 2 - s["open_fingers_projected_half_width_mm"] - lateral,
        "loaded_cross_corridor": s["corridor_half_width_mm"] - s["tool_and_load_projected_corridor_half_width_mm"] - lateral,
        "loaded_above_obstacles": lower - max(s["corridor_obstacle_top_above_support_mm"], s["holder_rim_above_support_mm"]) - vertical,
        "loaded_below_overhead": s["corridor_overhead_above_support_mm"] - upper - vertical,
        "wrist_and_cable_above_support": grip - s["tool_and_cable_down_from_grip_mm"] - vertical,
        "empty_below_overhead": s["corridor_overhead_above_support_mm"] - (approach_lift + grip + s["tool_and_cable_up_from_grip_mm"]) - vertical,
        "empty_depart_above_bottle": approach_lift + grip - s["fingers_down_from_grip_mm"] - s["bottle_height_mm"] - vertical,
    }


def raised(point, distance):
    return (*point[:2], point[2] + distance)


def route(scene, source, destination):
    grip_height = scene["grip_height_mm"]
    centers = scene["support_centers_B_mm"]
    pick, place = (raised(centers[site], grip_height) for site in (source, destination))
    lift = scene["transfer_lift_mm"]
    open_approach = open_approach_lift(scene)
    overhead_pick, overhead_place = (raised(point, open_approach) for point in (pick, place))
    loaded_pick, loaded_place = (raised(point, lift) for point in (pick, place))
    initial = scene["initial_axis_reference_B_mm"]
    retry = raised(pick, RETRY_LIFT_MM)
    return [
        ("approach_open", initial, overhead_pick),
        ("descend_open", overhead_pick, pick),
        ("lift_loaded", pick, loaded_pick),
        ("transfer_loaded", loaded_pick, loaded_place),
        ("lower_loaded", loaded_place, place),
        ("retreat_open", place, overhead_place),
        ("return_open", overhead_place, initial),
        ("retry_rise_10mm", pick, retry),
        ("retry_descend_open", retry, pick),
    ]


def target_tcp(model, contact, offset):
    # At zero pitch, TCP and contact differ by a tool-local shift rotated by base yaw.
    radius = math.hypot(*contact[:2])
    sideways = model.offset[1] + offset[1]
    if radius <= abs(sideways):
        raise ValueError("Contact axis is too close to the base axis for the lateral offset")
    yaw = math.atan2(contact[1], contact[0]) - math.asin(sideways / radius)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    dx = cosine * offset[0] - sine * offset[1]
    dy = sine * offset[0] + cosine * offset[1]
    return (contact[0] - dx, contact[1] - dy, contact[2] - offset[2])


def sample_route(model, scene, source, destination, *, include_points=False):
    seed = [0.] * 4
    branch = None
    offset = scene["tcp_to_bottle_contact_mm"]
    results = []
    for name, start, end in route(scene, source, destination):
        count = max(1, math.ceil(math.dist(start, end) / MAX_POINT_SPACING_MM))
        peak_error = 0.
        peak_step = 0.
        points = []
        for index in range(count + 1):
            point = [a + (b - a) * index / count for a, b in zip(start, end)]
            target = target_tcp(model, point, offset)
            ik = model.inverse_geometric(target, seed, pitch_deg=0)
            angles = ik["joint_deltas_deg"]
            if index:
                peak_step = max(peak_step, max(abs(a - b) for a, b in zip(seed, angles)))
            seed = angles
            if branch is None:
                branch = ik["branch"]
            if ik["branch"] != branch:
                raise ValueError(f"{source}/{name}: nominal IK branch changed")
            fk = model.forward_geometric(seed)
            rotation = fk["rotation"]
            actual = [
                position + sum(a * b for a, b in zip(axis, offset))
                for position, axis in zip(fk["position_mm"], rotation)
            ]
            error = math.dist(actual, point)
            if error > MAX_FK_ERROR_MM or abs(fk["pitch_deg"]) > MAX_FK_ERROR_MM:
                raise ValueError(f"{source}/{name}: nominal contact or pitch error")
            peak_error = max(peak_error, error)
            if include_points:
                points.append({
                    "contact_B_mm": point,
                    "tcp_B_mm": fk["position_mm"],
                    "joint_deltas_deg": angles,
                    "pitch_deg": fk["pitch_deg"],
                })
        leg = {
            "phase": name,
            "distance_mm": round(math.dist(start, end), 6),
            "samples": count + 1,
            "contact_error_max_mm": peak_error,
            "max_sample_joint_change_deg": round(peak_step, 6),
        }
        if include_points:
            leg["points"] = points
        results.append(leg)
    return results


def audit(model, scene, *, include_points=False):
    if scene.get("provenance") != "synthetic dimensions for offline checks":
        raise ValueError("Expected an explicitly synthetic scenario")
    if scene["transfer_lift_mm"] < MIN_LIFT_MM:
        raise ValueError("Loaded lift must be at least the task minimum")
    if scene["support_centers_B_mm"]["A"][2] != scene["support_centers_B_mm"]["B"][2]:
        raise ValueError("The example requires equal support heights")
    margins = {key: round(value, 6) for key, value in clearance(scene).items()}
    return {
        "scope": "nominal sampled CAD and synthetic scalar clearance budgets",
        "model_profile_sha256": model.profile["source_cad_sha256"],
        "physical_verified": False,
        "case": scene["provenance"],
        "max_sample_spacing_mm": MAX_POINT_SPACING_MM,
        "open_approach_height_mm": open_approach_lift(scene),
        "loaded_lift_height_mm": scene["transfer_lift_mm"],
        "retry_lift_height_mm": RETRY_LIFT_MM,
        "synthetic_clearance_mm": margins,
        "synthetic_clearance_positive": all(value > 0 for value in margins.values()),
        "paths": {
            "A_to_B": sample_route(model, scene, "A", "B", include_points=include_points),
            "B_to_A": sample_route(model, scene, "B", "A", include_points=include_points),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=ROOT / "design/round2-scene.example.json")
    args = parser.parse_args()
    scene = json.loads(args.scene.read_text(encoding="utf-8-sig"))
    report = audit(load_model(), scene)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["synthetic_clearance_positive"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
