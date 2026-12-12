"""Conditional official feedback-to-CAD angles; pure offline, no device I/O."""

import argparse
import json


IDS = (11, 12, 13, 14, 15, 1)
DEG_PER_TICK = 360.0 / 4096
OFFICIAL_COMMIT = "c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f"
CONDITIONS = (
    "Base, shoulder and elbow retain the factory mounting phase and electrical midpoint; no subsequent reindexing or midpoint reset.",
    "Servo directions retain the official convention: base tick increase is negative CAD Z rotation; shoulder and elbow tick increase is positive local CAD Y rotation.",
    "The saved CAD pose corresponds to official joint angles base=0, shoulder=0, elbow=90 degrees; its upper-link geometric lean is already included.",
    "Inputs are actual single-turn feedback ticks in ID order [11,12,13,14,15,1], not targets; this offline function cannot authenticate their acquisition.",
    "Wrist positive direction assumes the retained original servo direction; its retrofit mounting phase and electrical offset remain unknown.",
)
# Frozen provenance, not runtime file dependencies or proof of physical alignment.
SOURCE_RECORDS = (
    ("official_feedback", "D:/arms/work/robot_control/official-range-1.0.13/official-module.h", "cf7cdd01326e725aaf40abcf792054a9e38b3af26ae1035fefdd5260c4e9b579", "39-52; 244-294; 524-526; 695-717"),
    ("official_config", "D:/arms/work/robot_control/official-range-1.0.13/official-config.h", "3ef848297d91d1b1b8f15a164cd5df5e6c248854b6fdcdbf7f82f04c1da4a552", "61-106; 188-191"),
    ("official_provenance", "D:/arms/work/robot_control/startup-home-review/official-range-task.md", "b8856341fcf12bb7cb0c0312a708a96a62afaa0b00701a29c26ecfa26f4b83d4", "7"),
    ("cad_axes", "D:/arms-worktrees/tcp-01a26545/outputs/tcp_calibration_20261211/field/cad-arm-axis-constraints.json", "01b567b327709a28f81acbef0aa6b98bde8b26ed15245741db4f3e31ea1d3a9d", "255-259"),
    ("wrist_assembly", "D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211/build_assembly.py", "927d88c5a8b6ca0e50bd723b963b30a34eb1ceae341ab60a673b42dc112de576", "103-106; 163-181"),
    ("wrist_phase_review", "D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211/installation-review.md", "ea46c917c69fb76e4391a79b1588feff842cfbf9aec62a8fed7c5b23196cbf6e", "115; 161"),
    ("saved_home", "D:/arms/collaboration/plans/official-home-rerecord-deputy-20261203.md", "b0664c0286537e6d8f45d3dad7c0b10f99bc2a0b251c3075f13bb0d69fd61623", "5; 15"),
)


def map_actual_ticks(actual_ticks):
    """Map six integer feedback ticks to partial conditional CAD angles.

    Accept list/tuple, exactly six built-in ints in [0, 4095]. Encoder range
    validation is not a mechanical travel, shoulder pairing or motion check.
    No wrist zero parameter, FK, file access or production mapping is provided.
    """
    if not isinstance(actual_ticks, (list, tuple)) or len(actual_ticks) != 6:
        raise ValueError("actual_ticks must be a list or tuple of six integers in ID order [11,12,13,14,15,1]")
    for servo_id, tick in zip(IDS, actual_ticks):
        if type(tick) is not int or not 0 <= tick <= 4095:
            raise ValueError(f"ID {servo_id}: actual tick must be an integer in [0, 4095]")

    joints = {}
    for name, index, sign, formula in (
        ("base", 0, -1, "180 - n11*360/4096"),
        ("shoulder", 1, 1, "n12*360/4096 - 180"),
        ("elbow", 3, 1, "(n14*360/4096 - 90) - 90"),
    ):
        joints[name] = {
            "servo_id": IDS[index], "actual_tick": actual_ticks[index],
            "sign": sign, "scale_deg_per_tick": sign * DEG_PER_TICK,
            "zero_tick": 2048, "offset_deg": -sign * 180.0,
            "angle_deg": sign * (actual_ticks[index] - 2048) * DEG_PER_TICK,
            "formula": formula, "status": "nominal_conditional",
        }
    joints["wrist"] = {
        "servo_id": 15, "actual_tick": actual_ticks[4], "sign": 1,
        "scale_deg_per_tick": DEG_PER_TICK, "zero_tick": None,
        "offset_deg": None, "angle_deg": None,
        "status": "nominal_direction_only_phase_unknown",
    }
    return {
        "schema": "official-nominal-cad-mapping/1",
        "status": "nominal_conditional",
        "hardware_xyz_ready": False,
        "measured_mapping_validated": False,
        "conditions_verified": False,
        "conditions": list(CONDITIONS),
        "ids": list(IDS), "actual_ticks": list(actual_ticks),
        "cad_angle_definition": "Degrees relative to saved STEP pose; base about +B.Z, shoulder/elbow/wrist about moving local +Y, right-hand rule.",
        "joints": joints,
        "shoulder_follower": {
            "servo_id": 13, "actual_tick": actual_ticks[2],
            "pair_sum_ticks": actual_ticks[1] + actual_ticks[2],
            "pairing_verified": False,
        },
        "T": {"servo_id": 1, "actual_tick": actual_ticks[5], "conversion": "none_existing_definition_preserved"},
        "current_tcp": None,
        "midpoint_convention": {
            "feedback_zero_tick": 2048, "official_command_midpoint_tick": 2047,
            "difference_ticks": 1, "difference_deg": DEG_PER_TICK,
        },
        "wrist_phase_note": "CAD horns are clocked +45 degrees about +Y; output rotation versus spline reindexing and later midpoint resets are unresolved. No wrist zero is assumed.",
        "official_repository": "https://github.com/waveshareteam/roarm_m2",
        "official_commit": OFFICIAL_COMMIT,
        "sources": [
            {"id": key, "path": path, "sha256": sha256, "lines": lines}
            for key, path, sha256, lines in SOURCE_RECORDS
        ],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("actual_ticks", nargs=6, type=int, metavar="TICK", help="Actual ticks for IDs 11 12 13 14 15 1; JSON to stdout only")
    args = parser.parse_args(argv)
    try:
        result = map_actual_ticks(args.actual_ticks)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(result, ensure_ascii=True, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
