"""Bounded observer tests using only an in-memory transport; no hardware."""

from copy import deepcopy
import json
import unittest

from read_power_return import observe


BASE_OPERATIONS = ["hello", "status", "status"]
SENSITIVE_KEYS = ("session_id", "session", "token", "press_id")


def snapshot(**changes):
    value = {
        "firmware": "2.0.0-rc.9-dev.14",
        "lease": False,
        "state": "ready",
        "stationary": True,
        "torque_on": True,
        "fault_active": False,
        "fault_event_id": 0,
        "positions": [2040, 2040, 2049, 2140, 2567, 2514],
        "samples_format": "current_raw",
        "samples": [{"id": 11, "position": 2040}],
    }
    value.update(changes)
    return value


class FakeTransport:
    def __init__(self, replies=(), *, open_error=None):
        self.replies = list(replies)
        self.open_error = open_error
        self.open_count = 0
        self.close_count = 0
        self.calls = []

    def open(self):
        self.open_count += 1
        if self.open_error is not None:
            raise self.open_error

    def request(self, operation, **fields):
        self.calls.append((operation, fields))
        index = len(self.calls) - 1
        if index >= len(self.replies):
            raise AssertionError("Unexpected extra request")
        reply = self.replies[index]
        if isinstance(reply, Exception):
            raise reply
        return deepcopy(reply)

    def close(self):
        self.close_count += 1


class ReadPowerReturnTests(unittest.TestCase):
    def run_observer(self, replies=(), *, open_error=None, **options):
        link = FakeTransport(replies, open_error=open_error)
        pauses = []
        report = observe(link, pause=pauses.append, **options)
        self.assertEqual(link.open_count, 1)
        self.assertEqual(link.close_count, 1)
        self.assertTrue(report["serial_closed"])
        self.assertEqual(report["motion_commands"], 0)
        self.assertEqual(report["recovery_commands"], 0)
        self.assertEqual(report["operations"], [op for op, _ in link.calls])
        return report, link, pauses

    def assert_success(self, report):
        self.assertTrue(report["read_completed"])
        self.assertNotIn("error", report)

    def test_default_only_three_reads_and_no_inferred_goal_registers(self):
        replies = [snapshot() for _ in range(3)]
        report, link, pauses = self.run_observer(replies)
        self.assert_success(report)
        self.assertEqual(link.calls, [(op, {}) for op in BASE_OPERATIONS])
        self.assertEqual(pauses, [0.25, 0.25])
        self.assertEqual(report["observations"], replies)
        self.assertNotIn("safety", report)
        self.assertNotIn("fault_event", report)
        self.assertNotIn("goal_position", json.dumps(report))

    def test_active_fault_reads_only_matching_event_after_three_reads(self):
        event = {"event_id": 17, "reason": "synthetic_fault"}
        report, link, _ = self.run_observer(
            [snapshot(), snapshot(), snapshot(fault_active=True, fault_event_id=17), event]
        )
        self.assert_success(report)
        self.assertEqual(link.calls, [(op, {}) for op in BASE_OPERATIONS]
                         + [("fault_event", {"event_id": 17})])
        self.assertEqual(report["fault_event"], event)
        self.assertNotIn("safety", report)

    def test_lease_or_wrong_version_stops_at_each_snapshot_and_closes(self):
        for change in ({"lease": True}, {"firmware": "2.0.0-rc.9-dev.13"}):
            for index in range(3):
                with self.subTest(change=change, index=index):
                    replies = [snapshot() for _ in range(3)]
                    replies[index].update(change)
                    report, link, pauses = self.run_observer(replies)
                    self.assertFalse(report["read_completed"])
                    self.assertEqual(report["error"]["type"], "ValueError")
                    self.assertEqual(link.calls, [(op, {}) for op in BASE_OPERATIONS[:index + 1]])
                    self.assertEqual(len(report["observations"]), index + 1)
                    self.assertEqual(pauses, [0.25] * index)

    def test_open_failure_is_not_retried_and_closes(self):
        report, link, pauses = self.run_observer(open_error=OSError("Synthetic open failure"))
        self.assertFalse(report["read_completed"])
        self.assertEqual(report["error"]["type"], "OSError")
        self.assertEqual(link.calls, [])
        self.assertEqual(pauses, [])

    def test_request_failure_at_each_read_is_not_retried_and_closes(self):
        expected = [(op, {}) for op in BASE_OPERATIONS] + [("fault_event", {"event_id": 17})]
        for index in range(4):
            with self.subTest(index=index):
                replies = [snapshot(fault_active=True, fault_event_id=17) for _ in range(3)]
                replies.append({"event_id": 17})
                replies[index] = TimeoutError("Synthetic transport timeout")
                report, link, pauses = self.run_observer(replies)
                self.assertFalse(report["read_completed"])
                self.assertEqual(report["error"]["type"], "TimeoutError")
                self.assertEqual(link.calls, expected[:index + 1])
                self.assertEqual(len(report["observations"]), min(index, 3))
                self.assertEqual(pauses, [0.25] * min(index, 2))

    def test_nested_sensitive_fields_are_redacted_without_mutating_replies(self):
        private = {key: "synthetic-private-" + key for key in SENSITIVE_KEYS}
        nested = {**private, "keep": "visible", "items": [{**private, "keep": 7}]}
        replies = [snapshot(**private, nested=nested, fault_active=True, fault_event_id=17)
                   for _ in range(3)]
        replies.append({"event_id": 17, **private, "nested": nested})
        original = deepcopy(replies)
        report, _, _ = self.run_observer(replies)
        self.assert_success(report)
        encoded = json.dumps(report)
        for key in SENSITIVE_KEYS:
            self.assertNotIn('"' + key + '"', encoded)
            self.assertTrue(private[key] not in encoded, "Synthetic private value leaked")
        self.assertEqual(report["fault_event"]["nested"], {"keep": "visible", "items": [{"keep": 7}]})
        self.assertEqual(replies, original)

    def test_exception_message_does_not_leak_sensitive_session_fields(self):
        # Synthetic values only. Keep this regression failing until the owner fixes it.
        marker = "synthetic-private-session-marker"
        error = TimeoutError(json.dumps({"session_id": marker, "reason": "timeout"}))
        report, link, _ = self.run_observer([error])
        self.assertFalse(report["read_completed"])
        self.assertEqual(link.calls, [("hello", {})])
        self.assertEqual(report["error"]["type"], "TimeoutError")
        self.assertTrue(marker not in json.dumps(report), "Exception message bypassed session redaction")

    def test_read_goals_without_fault_appends_safety_and_redacts_diagnostic(self):
        diagnostic = {"available": True, "servos": [{"id": 11, "goal_position": 2040}]}
        safety = {"motion_precision": diagnostic, "session_id": "synthetic-private-safety"}
        report, link, pauses = self.run_observer([snapshot() for _ in range(3)] + [safety], read_goals=True)
        self.assert_success(report)
        self.assertEqual(link.calls, [(op, {}) for op in BASE_OPERATIONS + ["safety"]])
        self.assertEqual(report["safety"], {"motion_precision": diagnostic})
        self.assertEqual(pauses, [0.25, 0.25])
        self.assertNotIn("fault_event", report)
        self.assertTrue(all("goal_position" not in sample
                            for status in report["observations"] for sample in status["samples"]))

    def test_read_goals_with_active_fault_prioritizes_event_and_skips_safety(self):
        event = {"event_id": 17}
        report, link, _ = self.run_observer(
            [snapshot(), snapshot(), snapshot(fault_active=True, fault_event_id=17), event],
            read_goals=True,
        )
        self.assert_success(report)
        self.assertEqual(link.calls, [(op, {}) for op in BASE_OPERATIONS]
                         + [("fault_event", {"event_id": 17})])
        self.assertEqual(report["fault_event"], event)
        self.assertNotIn("safety", report)


if __name__ == "__main__":
    unittest.main(verbosity=2)
