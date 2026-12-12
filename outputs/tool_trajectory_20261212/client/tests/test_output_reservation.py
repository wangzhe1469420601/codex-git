"""CLI destination checks must finish before the execution function is called."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import feedback_control as cli


class OutputReservationTests(unittest.TestCase):
    def argv(self, output):
        return ["--axis", "elbow", "--target-ticks", "2040", "--execute", "--port", "FAKE",
                "--workspace-clear", "--physical-stop-ready", "--output", str(output)]

    def test_existing_record_rejected_before_execute_and_not_overwritten(self):
        with tempfile.TemporaryDirectory(prefix="output-test-", dir=ROOT) as name:
            output = Path(name)/"existing.json"
            output.write_text("previous evidence\n", encoding="utf-8")
            with mock.patch.object(cli, "execute", return_value={"ok": True}) as execute:
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    try:
                        cli.main(self.argv(output))
                    except SystemExit:
                        pass
                execute.assert_not_called()
            self.assertEqual(output.read_text(encoding="utf-8"), "previous evidence\n")

    def test_unusable_parent_rejected_before_execute(self):
        with tempfile.TemporaryDirectory(prefix="output-test-", dir=ROOT) as name:
            parent = Path(name)/"not-a-directory"
            parent.write_text("keep parent", encoding="utf-8")
            with mock.patch.object(cli, "execute", return_value={"ok": True}) as execute:
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit):
                        cli.main(self.argv(parent/"record.json"))
                execute.assert_not_called()
            self.assertEqual(parent.read_text(encoding="utf-8"), "keep parent")

    def test_exclusive_reservation_exists_before_execute_and_same_handle_gets_result(self):
        with tempfile.TemporaryDirectory(prefix="output-test-", dir=ROOT) as name:
            output = Path(name)/"new.json"

            def execute(plan, args, *, output_handle):
                self.assertFalse(output_handle.closed)
                self.assertIn("x", output_handle.mode)
                self.assertEqual(json.loads(output.read_text(encoding="utf-8"))["execution_state"], "reserved")
                return dict(plan, ok=True, device_access=True, result={"status": "reached"})

            with mock.patch.object(cli, "execute", side_effect=execute) as call:
                with mock.patch.object(Path, "write_text", side_effect=AssertionError("Must use reserved handle")):
                    with contextlib.redirect_stdout(io.StringIO()):
                        self.assertEqual(cli.main(self.argv(output)), 0)
                self.assertEqual(call.call_count, 1)
            self.assertTrue(json.loads(output.read_text(encoding="utf-8"))["ok"])

    def test_execution_exception_is_saved_in_reserved_file(self):
        with tempfile.TemporaryDirectory(prefix="output-test-", dir=ROOT) as name:
            output = Path(name)/"failed.json"
            with mock.patch.object(cli, "execute", side_effect=RuntimeError("offline injected failure")):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(cli.main(self.argv(output)), 1)
            record = json.loads(output.read_text(encoding="utf-8"))
            self.assertFalse(record["ok"])
            self.assertEqual(record["execution_state"], "execution_exception")
            self.assertEqual(record["failure"]["type"], "RuntimeError")
            self.assertIsNone(record["device_access"])


if __name__ == "__main__": unittest.main(verbosity=2)
