import copy
import unittest

from handeye.feedback_audit import audit_recording


def fixture():
    ids = [11, 12, 13, 14, 15, 1]
    ticks = [2047, 2049, 2041, 2171, 2568, 2512]
    return {"observed_at": "synthetic_test_fixture", "replies": [
        {"op": "hello", "reply": {"ok": False, "error": "terminal_reply_too_large", "fault_event_id": 1}},
        *[{"op": "safety", "strict_decode": "passed", "reply": {
            "ok": True, "motion_precision": {"feedback_valid": True, "axes": [
                {"id": i, "position": t, "goal_register": 2048, "valid": True,
                 "sample_at_ms": 1000 + frame * 200 + axis * 3}
                for axis, (i, t) in enumerate(zip(ids, ticks))]}}}
          for frame in range(3)]]}


class FeedbackAuditTests(unittest.TestCase):
    def test_actual_position_not_goal_and_physical_flags(self):
        report = audit_recording(fixture())
        pose = report["frames"][0]["pose"]
        self.assertEqual(pose["joint_angles_deg"], dict(base=.087890625, shoulder=.087890625,
                                                       elbow=10.810546875, wrist=.703125))
        self.assertEqual(pose["raw_ticks"][2], 2041)
        self.assertEqual(pose["gripper_tick"], 2512)
        self.assertEqual(report["protocol_errors"][0]["error"], "terminal_reply_too_large")
        for key in ("live_feedback_chain_verified", "physical_mapping_verified",
                    "physical_accuracy_verified", "hardware_xyz_ready", "device_access"):
            self.assertIs(report[key], False)
        self.assertLess(report["max_metrics"]["point_roundtrip_max_m"], 1e-12)

    def test_stale_axis_rejected(self):
        data = fixture()
        data["replies"][2]["reply"]["motion_precision"]["axes"][4]["sample_at_ms"] = 1012
        with self.assertRaisesRegex(ValueError, "timestamps must advance"):
            audit_recording(data)

    def test_bad_feedback_rejected(self):
        for kind in ("invalid", "order", "missing_axis", "fractional_tick", "decode"):
            with self.subTest(kind=kind):
                data = copy.deepcopy(fixture())
                entry = data["replies"][1]
                axes = entry["reply"]["motion_precision"]["axes"]
                if kind == "invalid": axes[0]["valid"] = False
                if kind == "order": axes[0]["id"] = 12
                if kind == "missing_axis": axes.pop()
                if kind == "fractional_tick": axes[0]["position"] = 2047.5
                if kind == "decode": entry["strict_decode"] = "failed"
                with self.assertRaises(ValueError): audit_recording(data)

    def test_no_frames_rejected(self):
        data = fixture()
        data["replies"] = data["replies"][:1]
        with self.assertRaisesRegex(ValueError, "three"):
            audit_recording(data)


if __name__ == "__main__":
    unittest.main()
