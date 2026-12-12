"""Offline acceptance and fault scenarios."""

from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from ledger import Ledger
from run_offline import batch, historical_replay
from simulation import Result, Scene, Simulator
from transfer import Transfer, metrics


class TransferTests(unittest.TestCase):
    def setUp(self):
        self.ledger = Ledger(":memory:")
        self.addCleanup(self.ledger.db.close)
        self.scene = Scene({"A": "s1"})

    def run_case(self, **options):
        sim = Simulator("s1", self.scene, **options)
        return Transfer(self.ledger, sim, "run", "s1").run()

    def phases(self, status="running"):
        return [event["phase"] for event in self.ledger.events("run")
                if event["status"] == status]

    def test_complete_first_attempt(self):
        self.assertTrue(self.run_case()["first_success"])
        self.assertEqual(self.scene.stations, {"B": "s1"})
        self.assertEqual(self.phases()[-3:], ["verify_place", "retreat", "return_initial"])

    def test_five_unattended_forward_with_four_reverse_cycles(self):
        result = batch(self.ledger, "batch")
        self.assertTrue(result["batch_passed"])
        self.assertEqual(len(result["resets_ba"]), 4)
        self.assertEqual(result["metrics_ab"]["first_success"], 5)
        self.assertEqual(result["final_stations"], {"B": "sim-empty-bottle"})
        self.assertTrue(all(r["manual_interventions"] == 0 for r in result["cycles_ab"]))

    def test_confirmed_miss_retries_once_and_preserves_first_failure(self):
        result = self.run_case(misses=1)
        self.assertTrue(result["retry_success"])
        self.assertFalse(result["first_success"])
        self.assertEqual(self.phases("failed"), ["grasp_verify"])
        completed = self.ledger.events("run")
        self.assertTrue(any(e.get("actual") == {"delta_z_mm": 10} for e in completed))
        self.assertEqual(self.phases().count("grasp"), 2)
        self.assertEqual(metrics([result])["retry_rate"], 1)

    def test_second_miss_skips_leaving_bottle_at_source(self):
        result = self.run_case(misses=2)
        self.assertEqual(result["status"], "skipped_grasp")
        self.assertEqual(result["grasp_misses"], 2)
        self.assertEqual(self.phases().count("grasp"), 2)
        self.assertEqual(self.phases().count("retry_lift"), 1)
        self.assertEqual(self.phases()[-3:], ["skip_open", "skip_retreat", "return_initial"])
        self.assertEqual(self.scene.stations, {"A": "s1"})

    def test_miss_without_validated_route_pauses(self):
        result = self.run_case(misses=1, retry_path_verified=False)
        self.assertEqual(result["error"], "unverified_miss_or_recovery_path")
        self.assertNotIn("retry_lift", self.phases())

    def test_position_timeout_stops_and_records_joints(self):
        result = self.run_case(fault_at="transfer")
        self.assertEqual(result["error"], "position_timeout")
        self.assertEqual(self.phases()[-1], "stop_and_snapshot")
        stopped = next(e for e in self.ledger.events("run")
                       if e["phase"] == "stop_and_snapshot" and e["status"] == "completed")
        self.assertEqual(len(stopped["actual"]["joints_ticks"]), 6)
        self.assertNotIn("return_initial", self.phases())

    def test_stop_failure_pauses_immediately(self):
        result = self.run_case(fault_at="descend_pick", stop_works=False)
        self.assertEqual(result["error"], "stop_failure")
        self.assertEqual(self.phases()[-1], "stop_and_snapshot")

    def test_critical_faults_cannot_use_grasp_retry(self):
        for code in ("collision", "dropped", "communication_lost", "estop",
                     "stop_failure", "device_unknown"):
            with self.subTest(code=code), TemporaryDirectory() as root:
                ledger = Ledger(Path(root) / "case.sqlite3")
                try:
                    sim = Simulator("s1", Scene({"A": "s1"}), fault_at="grasp_verify", fault_code=code)
                    result = Transfer(ledger, sim, "fault", "s1").run()
                    self.assertEqual(result["error"], code)
                    self.assertEqual(result["status"], "manual_confirmation")
                    self.assertFalse(any(e["phase"] == "retry_lift" for e in ledger.events("fault")))
                    with self.assertRaises(RuntimeError):
                        ledger.start("next", "s2")
                finally:
                    ledger.db.close()

    def test_placement_confirmation_does_not_pass_full_cycle_timeout(self):
        result = self.run_case(slow_ms=6500)
        self.assertLess(result["place_confirmed_ms"], 25000)
        self.assertGreater(result["cycle_ms"], 25000)
        self.assertEqual(result["status"], "cycle_timeout")
        self.assertFalse(result["complete_success"])

    def test_retry_is_counted_in_full_cycle_limit(self):
        result = self.run_case(misses=1, slow_ms=5000)
        self.assertEqual(result["status"], "cycle_timeout")
        self.assertEqual(metrics([result])["retry_rate"], 0)

    def test_exact_cycle_limit_passes(self):
        result = self.run_case(slow_ms=5200)
        self.assertEqual(result["cycle_ms"], 25000)
        self.assertTrue(result["first_success"])

    def test_occupied_destination_never_dispatches_pick(self):
        self.scene.stations["B"] = "other"
        self.assertTrue(self.run_case()["manual_required"])
        self.assertEqual(self.phases(), ["prepare"])

    def test_empty_but_closed_gripper_blocks_approach(self):
        self.scene.gripper_open = False
        sim = Simulator("s1", self.scene)
        self.assertTrue(Transfer(self.ledger, sim, "run", "s1").run()["manual_required"])
        self.assertEqual(self.phases(), ["prepare"])

    def test_tipped_source_bottle_blocks_approach(self):
        self.scene.source_upright = False
        self.assertTrue(self.run_case()["manual_required"])
        self.assertEqual(self.phases(), ["prepare"])

    def test_history_rejects_swapped_stage_numbers(self):
        stages = [
            {"name": f"segment-{index:02d}-base", "at": index} for index in range(26)
        ]
        stages[0]["name"], stages[1]["name"] = stages[1]["name"], stages[0]["name"]
        result = {
            "schema": "arm-taught-replay-result/1",
            "segments": [{"index": index, "skipped": False} for index in range(26)],
            "stages": [*stages, {"name": "completed", "at": 26}],
            "source_sha256": "synthetic", "ok": True, "lift_completed": True,
            "automatic_retry": False, "physical_grasp_verified": False,
            "position_tolerance_ticks": 30,
        }
        with TemporaryDirectory() as root:
            path = Path(root) / "result.json"
            path.write_text(json.dumps(result), encoding="utf-8")
            self.assertFalse(historical_replay(path)["expected_segment_order"])

    def test_ack_alone_never_releases(self):
        class NoFollow(Simulator):
            def execute(self, phase, attempt):
                if phase == "lift":
                    self.elapsed_ms += 1400
                    return Result(actual={"lift_mm": 35})
                return super().execute(phase, attempt)

        sim = NoFollow("s1", self.scene)
        result = Transfer(self.ledger, sim, "run", "s1").run()
        self.assertEqual(result["error"], "evidence_incomplete")
        self.assertNotIn("transfer", self.phases())
        self.assertNotIn("release", self.phases())

    def test_unseparated_placement_never_retreats_or_releases_again(self):
        class StuckToPad(Simulator):
            def execute(self, phase, attempt):
                result = super().execute(phase, attempt)
                if phase == "verify_place":
                    return replace(result, actual={**result.actual, "separated": False})
                return result

        sim = StuckToPad("s1", self.scene)
        result = Transfer(self.ledger, sim, "run", "s1").run()
        self.assertEqual(result["error"], "evidence_incomplete")
        self.assertEqual(self.phases().count("release"), 1)
        self.assertNotIn("retreat", self.phases())

    def test_observed_duration_is_required_independently_of_elapsed_time(self):
        class ShortHold(Simulator):
            def execute(self, phase, attempt):
                result = super().execute(phase, attempt)
                if phase == "lift_hold":
                    return replace(result, actual={**result.actual, "observed_ms": 2999})
                return result

        sim = ShortHold("s1", self.scene)
        self.assertTrue(Transfer(self.ledger, sim, "run", "s1").run()["manual_required"])
        self.assertNotIn("transfer", self.phases())

    def test_release_interruption_is_unknown_across_restart(self):
        with TemporaryDirectory() as root:
            path = Path(root) / "case.sqlite3"
            ledger = Ledger(path)
            ledger.start("run", "s1")
            ledger.event("run", "release", 2, "running", 100, {})
            ledger.db.close()
            reopened = Ledger(path)
            try:
                with self.assertRaises(RuntimeError):
                    reopened.start("next", "s2")
                reopened.recover_interrupted("run")
                self.assertEqual(reopened.events("run")[-1], {
                    "phase": "release", "attempt": 2, "status": "unknown",
                    "elapsed_ms": 100, "code": "runner_interrupted", "last_status": "running",
                })
                with self.assertRaises(RuntimeError):
                    reopened.start("next", "s2")
            finally:
                reopened.db.close()


if __name__ == "__main__":
    unittest.main()
