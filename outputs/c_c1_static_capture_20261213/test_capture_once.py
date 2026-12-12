import subprocess
import sys
import tempfile
import unittest
from capture_once import supervise


class Supervision(unittest.TestCase):
    def test_normal_exit(self):
        with tempfile.TemporaryFile() as out:
            r = supervise([sys.executable, "-c", "print('ok')"], None, out, out, 3)
        self.assertEqual(r["exit_code"], 0)
        self.assertTrue(r["process_exited"])
        self.assertFalse(r["timed_out"])

    def test_kills_only_own_timeout_child(self):
        with tempfile.TemporaryFile() as out:
            r = supervise([sys.executable, "-c", "import time; time.sleep(5)"], None, out, out, .1)
        self.assertTrue(r["timed_out"])
        self.assertTrue(r["process_exited"])


if __name__ == "__main__":
    unittest.main()
