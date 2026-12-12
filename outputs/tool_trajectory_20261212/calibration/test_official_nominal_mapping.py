"""Offline nominal-model tests; no physical calibration claims."""

import json
import math
from pathlib import Path
import subprocess
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import official_nominal_mapping as mapping


HOME = (2040, 2040, 2049, 2140, 2567, 2514)


class OfficialNominalMappingTests(unittest.TestCase):
    def test_matches_official_radian_feedback_then_cad_reference(self):
        for tick in (0, 1, 1024, 2047, 2048, 3072, 4095):
            with self.subTest(tick=tick):
                joints = mapping.map_actual_ticks([tick] * 6)["joints"]
                raw_rad = tick * 2 * math.pi / 4096
                expected = {
                    "base": math.degrees(-raw_rad + math.pi),
                    "shoulder": math.degrees(raw_rad - math.pi),
                    "elbow": math.degrees(raw_rad - math.pi / 2) - 90,
                }
                for name, angle in expected.items():
                    self.assertAlmostEqual(joints[name]["angle_deg"], angle, places=11)

    def test_saved_home_and_independent_follower_are_preserved(self):
        result = mapping.map_actual_ticks(HOME)
        self.assertEqual(result["actual_ticks"], list(HOME))
        self.assertEqual([result["joints"][n]["angle_deg"] for n in ("base", "shoulder", "elbow")], [0.703125, -0.703125, 8.0859375])
        self.assertEqual(result["shoulder_follower"]["actual_tick"], 2049)
        self.assertEqual(result["shoulder_follower"]["pair_sum_ticks"], 4089)
        self.assertFalse(result["shoulder_follower"]["pairing_verified"])

    def test_feedback_midpoint_is_not_command_midpoint(self):
        at_zero = mapping.map_actual_ticks([2048] * 6)
        at_command_middle = mapping.map_actual_ticks([2047] * 6)
        for name, sign in (("base", -1), ("shoulder", 1), ("elbow", 1)):
            self.assertEqual(at_zero["joints"][name]["angle_deg"], 0)
            self.assertEqual(at_command_middle["joints"][name]["angle_deg"], -sign * 0.087890625)
        self.assertEqual(at_zero["midpoint_convention"]["official_command_midpoint_tick"], 2047)

    def test_T_is_raw_and_independent_of_pose(self):
        original = mapping.map_actual_ticks(HOME)
        for tick in (0, 2047, 3150, 4095):
            changed = mapping.map_actual_ticks([*HOME[:5], tick])
            self.assertEqual(changed["joints"], original["joints"])
            self.assertEqual(changed["T"]["actual_tick"], tick)
            self.assertNotIn("angle_deg", changed["T"])

    def test_wrist_never_supplies_zero_angle_or_tcp(self):
        for tick in (0, 2048, 2567, 4095):
            result = mapping.map_actual_ticks([*HOME[:4], tick, HOME[5]])
            self.assertEqual(result["joints"]["wrist"]["sign"], 1)
            for key in ("zero_tick", "offset_deg", "angle_deg"):
                self.assertIsNone(result["joints"]["wrist"][key])
            self.assertIsNone(result["current_tcp"])
            self.assertFalse(result["hardware_xyz_ready"])
            self.assertFalse(result["measured_mapping_validated"])
            self.assertFalse(result["conditions_verified"])
            self.assertEqual(result["status"], "nominal_conditional")
            self.assertTrue(result["conditions"])
        with self.assertRaises(TypeError):
            mapping.map_actual_ticks(HOME, wrist_zero=2048)

    def test_invalid_container_or_length_rejected(self):
        for value in (None, "2048,2048,2048,2048,2048,2048", {}, 2048, [], HOME[:5], HOME + (0,)):
            with self.subTest(value=value), self.assertRaises(ValueError):
                mapping.map_actual_ticks(value)

    def test_invalid_tick_rejected_in_every_channel(self):
        for index in range(6):
            for invalid in (-1, 4096, True, False, 2048.0, "2048", None, float("nan"), float("inf")):
                ticks = list(HOME)
                ticks[index] = invalid
                with self.subTest(index=index, invalid=invalid), self.assertRaises(ValueError):
                    mapping.map_actual_ticks(ticks)

    def test_source_metadata_and_result_do_not_depend_on_source_file_access(self):
        result = mapping.map_actual_ticks(HOME)
        self.assertEqual(len(result["sources"]), 7)
        for source in result["sources"]:
            self.assertRegex(source["sha256"], r"^[0-9a-f]{64}$")
            self.assertTrue(source["lines"])
        json.dumps(result, allow_nan=False)
        self.assertEqual(HOME, (2040, 2040, 2049, 2140, 2567, 2514))

    def run_cli(self, *args):
        return subprocess.run([sys.executable, "-B", mapping.__file__, *map(str, args)], capture_output=True, text=True, check=False)

    def test_cli_emits_same_json_as_function(self):
        completed = self.run_cli(*HOME)
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertEqual(completed.stderr, "")
        self.assertEqual(json.loads(completed.stdout), mapping.map_actual_ticks(HOME))

    def test_cli_rejects_invalid_input_without_result(self):
        for args in (HOME[:5], HOME + (0,), (*HOME[:5], 4096), (*HOME[:5], "1.5"), (*HOME[:5], "true"), (*HOME, "--wrist-zero", 2048)):
            with self.subTest(args=args):
                completed = self.run_cli(*args)
                self.assertEqual(completed.returncode, 2)
                self.assertEqual(completed.stdout, "")
                self.assertIn("error:", completed.stderr)


if __name__ == "__main__":
    unittest.main()
