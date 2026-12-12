"""Compare the revised shallow fixture against the frozen Group B error model."""

import argparse
from hashlib import sha256
from itertools import product
import json
import math
from pathlib import Path
import sys

from geometry_demo import audit, load_model
from route_replay import DEFAULT_SCENE, clearance_report, scene_fingerprint


FROZEN = {
    "tolerance.py": "c86f070f0ee2ae08a5af27a640aae65ffaaf30a43776fde8932dc75b81ec1150",
    "nominal.py": "8c6cd814c2fd4fd4128bbd13bb36b720c3c954e8cac2772ceca9ba03d45d289d",
}
OPEN_PHASES = {"descend_open", "retreat_open", "retry_rise_10mm", "retry_descend_open"}


def load_b(directory):
    for name, expected in FROZEN.items():
        if sha256((directory / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"{name} does not match B commit 7afaba3")
    sys.path.insert(0, str(directory))
    import tolerance
    sys.path.pop(0)
    if tolerance.LIMIT != 8 or len(tolerance.ERRORS) != 81:
        raise ValueError("Expected the frozen four-axis paired-shoulder residual box")
    return tolerance


def worst(rows, metric):
    witness = max(rows, key=lambda row: row["sampled"][metric]["mm"])
    upper = max(rows, key=lambda row: row["upper"][metric])
    return {
        "sampled_max_mm": witness["sampled"][metric]["mm"],
        "upper_bound_mm": upper["upper"][metric],
        "sample_witness": {**witness["point"], **witness["sampled"][metric]},
        "upper_at": upper["point"],
    }


def disturbed_points(b, cad, q, offset):
    for base, shoulder, elbow, wrist in b.ERRORS:
        angles = [
            joint + ticks * b.DEG_PER_TICK
            for joint, ticks in zip(q, (-base, shoulder, elbow, wrist))
        ]
        pose = cad.forward(angles)["T_B_TCP"]
        yield {
            "world": b.apply(pose, offset), "jaw": b.apply(pose, (0, 1, 0), 0),
            "ticks": [base, shoulder, -shoulder, elbow, wrist, 0],
        }


def loose_bottle_witness(b, cad, routes, contact, seat, scene):
    """Independent place and later open-phase residuals for an upright loose bottle."""
    result = None
    for direction, opposite in (("A_to_B", "B_to_A"), ("B_to_A", "A_to_B")):
        lower = routes[direction]["lower_loaded"][-1]
        nominal_seat = lower["contact_B_mm"][:2]
        station = direction[-1]
        floor = scene["support_centers_B_mm"][station][2]
        rim_height = scene["holder_rim_above_support_mm"]
        radial_clearance = (
            scene["holder_seat_diameter_mm"] - scene["bottle_base_diameter_mm"]
        ) / 2
        positions = [
            bottle for bottle in disturbed_points(b, cad, lower["joint_deltas_deg"], seat)
            if floor <= bottle["world"][2] <= floor + rim_height
            and math.dist(bottle["world"][:2], nominal_seat) <= radial_clearance
        ]

        # At the next pick and at the start of withdrawal, the jaws still span the bottle.
        for open_direction, phase, endpoint in (
            (opposite, "descend_open", -1), (direction, "retreat_open", 0),
        ):
            point = routes[open_direction][phase][endpoint]
            jaws = list(disturbed_points(b, cad, point["joint_deltas_deg"], contact))
            for bottle, jaw in product(positions, jaws):
                signed = b.dot(
                    b.sub(jaw["world"][:2], bottle["world"][:2]), jaw["jaw"][:2]
                )
                magnitude = abs(signed)
                if result is None or magnitude > result["mm"]:
                    result = {
                        "mm": magnitude, "place_direction": direction,
                        "open_direction": open_direction, "open_phase": phase,
                        "place_ticks": bottle["ticks"], "open_ticks": jaw["ticks"],
                        "bottle_center_shift_mm": b.sub(bottle["world"][:2], nominal_seat),
                        "bottle_bottom_above_support_mm": bottle["world"][2] - floor,
                    }
    return result


def run(b, model, scene):
    geometry = audit(model, scene, include_points=True)
    if geometry["model_profile_sha256"] != b.CAD_SHA256:
        raise ValueError("D and B CAD fingerprints differ")
    geometry["scene_fingerprint"] = scene_fingerprint(scene)
    cad = b.CadTcpModel.load()
    contact = scene["tcp_to_bottle_contact_mm"]
    seat = [*contact[:2], contact[2] - scene["grip_height_mm"]]
    rows = []
    routes = {}
    for direction, legs in geometry["paths"].items():
        routes[direction] = {leg["phase"]: leg["points"] for leg in legs}
        for leg in legs:
            for index, point in enumerate(leg["points"]):
                q = point["joint_deltas_deg"]
                tcp = cad.forward(q)["position_B_mm"]
                if math.dist(tcp, point["tcp_B_mm"]) > 1e-6:
                    raise ValueError(f"{direction}/{leg['phase']}: nominal FK disagrees with B")
                sampled, upper = b.assess(cad, q, contact, seat)
                rows.append({
                    "point": {"direction": direction, "phase": leg["phase"], "index": index},
                    "phase": leg["phase"], "last": index == leg["samples"] - 1,
                    "sampled": sampled, "upper": upper,
                })
    opened = [row for row in rows if row["phase"] in OPEN_PHASES]
    lowered = [row for row in rows if row["phase"] == "lower_loaded"]
    seated = [row for row in lowered if row["last"]]
    inputs = {
        "schema": "fixed-station-additional-error/1",
        "source": "Group B 7afaba3 assess(), synthetic scene and unchanged paired ±8 tick box",
        "model_profile_sha256": b.CAD_SHA256,
        "scene_fingerprint": geometry["scene_fingerprint"],
        "checks": {
            "open_jaw_side": worst(opened, "jaw_lateral"),
            "holder_entry_radial": worst(lowered, "seat_radial"),
            "holder_seat_radial": worst(seated, "seat_radial"),
        },
    }
    centered = clearance_report(geometry, inputs)
    loose_witness = loose_bottle_witness(b, cad, routes, contact, seat, scene)
    if loose_witness is None:
        raise ValueError("No open-phase pair could be evaluated inside the shallow holder")
    jaw = inputs["checks"]["open_jaw_side"]
    placed = inputs["checks"]["holder_seat_radial"]
    compound_upper = jaw["upper_bound_mm"] + placed["upper_bound_mm"]
    if loose_witness["mm"] > compound_upper + 1e-9:
        raise ValueError("Loose-bottle witness exceeds the sum of analytic bounds")
    loose_jaw = {
        "sampled_max_mm": loose_witness["mm"], "upper_bound_mm": compound_upper,
        "witness": loose_witness,
    }
    loose = clearance_report(geometry, {
        **inputs, "source": "Group B 7afaba3 plus independent placement/open residuals for a loose bottle",
        "checks": {**inputs["checks"], "open_jaw_side": loose_jaw},
    })
    nominal_jaw = geometry["synthetic_clearance_mm"]["open_jaw_side"]
    raw_open_width = scene["max_diameter_in_jaw_sweep_mm"] + 2 * scene["lateral_allowance_mm"]
    return {
        "physical_verified": False, "scene": scene, "centered_bottle": centered,
        "loose_bottle": loose, "segments": sum(map(len, geometry["paths"].values())),
        "samples": len(rows), "perturbations_per_sample": len(b.ERRORS),
        "residual_limit_ticks": b.LIMIT,
        "max_sample_spacing_mm": geometry["max_sample_spacing_mm"],
        "vertical_open_approach_mm": geometry["open_approach_height_mm"],
        "segments_by_direction": {
            direction: {
                leg["phase"]: {
                    "samples": leg["samples"],
                    "max_analytic_mm": {
                        metric: max(row["upper"][metric] for row in rows
                                    if row["point"]["direction"] == direction
                                    and row["phase"] == leg["phase"])
                        for metric in ("jaw_lateral", "seat_radial", "tcp_z")
                    },
                }
                for leg in legs
            }
            for direction, legs in geometry["paths"].items()
        },
        "design_boundaries": {
            "max_additional_recenter_error_mm_exclusive": nominal_jaw - jaw["upper_bound_mm"],
            "loose_min_open_width_witness_mm_exclusive": raw_open_width + 2 * loose_witness["mm"],
            "loose_sufficient_open_width_bound_mm_exclusive": raw_open_width + 2 * compound_upper,
            "min_seat_diameter_mm_exclusive": scene["bottle_base_diameter_mm"] + 2 * (
                scene["insertion_radial_error_mm"] + placed["upper_bound_mm"]
            ),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--b-directory", required=True, type=Path)
    parser.add_argument("--scene", type=Path, required=True)
    options = parser.parse_args()
    model = load_model()
    b = load_b(options.b_directory)
    baseline = json.loads(DEFAULT_SCENE.read_bytes())
    revised = json.loads(options.scene.read_bytes())
    print(json.dumps({
        "schema": "fixed-station-clearance-revision/1",
        "baseline": run(b, model, baseline),
        "revised": run(b, model, revised),
    }, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
