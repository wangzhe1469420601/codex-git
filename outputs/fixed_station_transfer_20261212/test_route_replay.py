"""Integration checks for CAD waypoint replay and state-machine outcomes."""

import json
import unittest

from route_replay import DEFAULT_SCENE, clearance_report, replay


class RouteReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = json.loads(DEFAULT_SCENE.read_bytes())
        cls.report = replay(cls.scene)

    def test_nine_alternating_runs_reference_real_nominal_samples(self):
        self.assertEqual(self.report["status"], "passed")
        batch = self.report["nominal_batch"]
        self.assertEqual(batch["metrics_ab"]["first_success"], 5)
        self.assertEqual(batch["metrics_ba"]["first_success"], 4)
        self.assertEqual(batch["metrics_ab"]["retry_attempts"], 0)
        self.assertEqual(batch["batch_duration_ms"], 180900)
        self.assertEqual([item["batch_start_ms"] for item in batch["timelines"]],
                         [index * 20100 for index in range(9)])
        origins = [item["summary"]["source"] for item in batch["timelines"]]
        self.assertEqual(origins, ["A", "B"] * 4 + ["A"])
        directions = self.report["geometry"]["paths"]
        for run in batch["timelines"]:
            motion = [event for event in run["timeline"]
                      if "trajectory" in event.get("actual", {})]
            self.assertEqual(len(motion), 7)
            for event in motion:
                trace = event["actual"]["trajectory"]
                points = next(leg["points"] for leg in directions[trace["direction"]]
                              if leg["phase"] == trace["leg"])
                self.assertEqual(trace["last_sample_index"], len(points) - 1)
                self.assertEqual(len(trace["sample_times_ms"]), len(points))
                self.assertEqual(trace["sample_times_ms"][-1], event["elapsed_ms"])

    def test_retry_and_skip_reuse_the_correct_geometry(self):
        recover = self.report["fault_scenarios"]["single_miss_recovered"]
        self.assertTrue(recover["summary"]["retry_success"])
        retry = next(event["actual"] for event in recover["timeline"]
                     if event["phase"] == "retry_lift" and event["status"] == "completed")
        self.assertEqual(retry["delta_z_mm"], 10)
        self.assertEqual(retry["trajectory"]["leg"], "retry_rise_10mm")
        skip = self.report["fault_scenarios"]["second_miss_skipped"]
        self.assertEqual(skip["summary"]["status"], "skipped_grasp")
        for phase in ("skip_retreat", "return_initial"):
            event = next(event for event in skip["timeline"]
                         if event["phase"] == phase and event["status"] == "completed")
            self.assertEqual(event["actual"]["trajectory"]["direction"], "B_to_A")

    def test_drop_and_stop_failure_truncate_the_route_and_pause(self):
        for name in ("drop_aborts", "stop_failure_aborts"):
            with self.subTest(name=name):
                run = self.report["fault_scenarios"][name]
                self.assertTrue(run["summary"]["manual_required"])
                motion = next(event["actual"]["trajectory"] for event in run["timeline"]
                              if event["phase"] == "transfer" and event["status"] == "unknown")
                self.assertLess(motion["last_sample_index"] + 1, motion["planned_samples"])
                self.assertEqual(run["timeline"][-1]["phase"], "manual_confirmation")
                phases = {event["phase"] for event in run["timeline"]}
                self.assertFalse(phases & {"descend_place", "release", "return_initial"})
                self.assertEqual("stop_and_snapshot" in phases, name == "stop_failure_aborts")

    def test_group_b_case_rejects_before_any_task(self):
        error_case = DEFAULT_SCENE.with_name("round3-b-tolerance.json")
        report = replay(self.scene, json.loads(error_case.read_bytes()))
        self.assertEqual(report["status"], "clearance_rejected")
        self.assertIsNone(report["nominal_batch"])
        clearance = report["clearance"]
        self.assertEqual(set(clearance["adjusted_rejections"]),
                         {"open_jaw_side", "holder_seat_radial"})
        self.assertAlmostEqual(clearance["minimum_adjusted_mm"], -4.830828448733385)
        self.assertIn("loaded_above_obstacles", clearance["pending_checks"])

    def test_clearance_budget_and_exact_zero_rejection(self):
        model = self.report["geometry"]
        self.assertIsNone(self.report["clearance"]["minimum_adjusted_mm"])
        self.assertEqual(self.report["clearance"]["minimum_nominal_mm"], 2)
        example = {
            "schema": "fixed-station-additional-error/1",
            "model_profile_sha256": model["model_profile_sha256"],
            "scene_fingerprint": model["scene_fingerprint"],
            "source": "synthetic test",
            "checks": {"holder_seat_radial": {"sampled_max_mm": 1, "upper_bound_mm": 2}},
        }
        adjusted = clearance_report(model, example)
        self.assertEqual(adjusted["minimum_adjusted_mm"], 0)
        self.assertIn("holder_seat_radial", adjusted["adjusted_rejections"])
        rejected = replay(self.scene, example)
        self.assertEqual(rejected["status"], "clearance_rejected")
        self.assertIsNone(rejected["nominal_batch"])
        with self.assertRaises(ValueError):
            clearance_report(model, {**example, "model_profile_sha256": "different"})
        with self.assertRaises(ValueError):
            clearance_report(model, {**example, "scene_fingerprint": "different"})
        with self.assertRaises(ValueError):
            clearance_report(model, {**example, "checks": {
                "holder_seat_radial": {"sampled_max_mm": 2, "upper_bound_mm": 1},
            }})


if __name__ == "__main__":
    unittest.main()
