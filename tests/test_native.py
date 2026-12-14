from pathlib import Path
import subprocess
import unittest
from arm2.wire import WireSession

EXE = Path("firmware/dev50test.exe")


@unittest.skipUnless(EXE.exists(),"build native protocol harness first")
class TestNative(unittest.TestCase):
    def test_session(self):
        with subprocess.Popen([str(EXE)],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as proc:
            class Pipe:
                def write(self, data):
                    n = proc.stdin.write(data)
                    proc.stdin.flush()
                    return n

                def readline(self,n):
                    return proc.stdout.readline(n)
            w = WireSession(Pipe())
            try:
                w.hello()
                w.begin(confirm=True, workspace_clear=True,physical_stop_ready=True,full_range=True)
                self.assertEqual(len(w.jog([10,20,0,0])["p"]),6)
                with self.assertRaises(ValueError):
                    w.jog_degrees([5,0,0,0])
                self.assertTrue(w.jog_degrees([-1,2,0,0])["ok"])
                self.assertEqual(w.stop()["status"]["state"],"stopping")
            finally:
                proc.stdin.close()

