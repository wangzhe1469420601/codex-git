"""No port enumeration or physical device access."""
from pathlib import Path
import subprocess
import unittest

from arm2.serial_backend import SerialLink, Observer, ManualController, DEV53, UNIFIED, WireError
from arm2.wire import decode_line, encode_line


class HarnessPort:
    def __init__(self, executable, **kwargs):
        self.exe = executable
        self.sent = []
        self.closed = False
        self.buffer = b""
        self.corrupt = False

    def open(self):
        assert self.dtr is self.rts is False
        self.proc = subprocess.Popen([self.exe],stdin=subprocess.PIPE,stdout=subprocess.PIPE)

    def write(self,data):
        self.sent.append(decode_line(data)["op"])
        self.proc.stdin.write(data)
        self.proc.stdin.flush()
        return len(data)

    @property
    def in_waiting(self):
        return len(self.buffer)

    def reset_input_buffer(self):
        self.buffer = b""

    def read(self,size):
        if not self.buffer:
            self.buffer = self.proc.stdout.readline()
            if self.corrupt:
                r = decode_line(self.buffer)
                r["seq"] += 1
                self.buffer = encode_line(r)
        n=min(101,size)
        part,self.buffer = self.buffer[:n],self.buffer[n:]
        return part

    def close(self):
        self.closed = True
        self.proc.stdin.close()
        self.proc.wait(timeout=2)
        self.proc.stdout.close()


class TestSerial(unittest.TestCase):
    def test_standby_missing_usb_then_reopen_the_same_port(self):
        path = Path("firmware/unified.exe")
        if not path.is_file():
            self.skipTest("compile unified.exe")
        attempts = []
        class PlugPort(HarnessPort):
            is_open = False
            def open(self):
                attempts.append(self.port)
                if len(attempts) == 1:
                    raise OSError("device_missing")
                super().open()
                self.is_open = True

        link = SerialLink("fixture", UNIFIED, lambda **kw: PlugPort(path, **kw),
                          allow_disconnected=True)
        self.addCleanup(link.close)
        controller = ManualController(link, confirm=True, workspace_clear=True,
                                      physical_stop_ready=True, full_range=True, standby=True)
        self.assertTrue(controller.command({"cmd":"status"})["state"]["can_reconnect"])
        state = controller.command({"cmd":"reconnect", "port":"wrong"})["state"]
        self.assertEqual(attempts, ["fixture", "fixture"])
        self.assertEqual(link.device.sent, ["status"])
        self.assertFalse(state["lease"])
        self.assertEqual(state["mode"], "ready")

    def test_fast_snapshot_updates_cached_pose(self):
        link = object.__new__(SerialLink)
        link.state = {
            "trajectory": {"outcome": "tracking"},
            "read_only": False,
            "firmware": UNIFIED,
            "fault": None,
        }
        state = link.apply_fast_snapshot({
            "p": [2050, 2051, 2045, 2055, 2560, 2510],
            "goal": [2050] * 6,
            "target": [2050] * 6,
            "state": "manual",
            "reason": "",
            "lease": True,
            "active": True,
            "fault": False,
            "frame": 8,
            "verified": False,
            "voltage": 12100,
            "traj": "running",
            "id": 3,
            "count": 0,
        })
        self.assertEqual(state["mode"], "manual")
        self.assertTrue(state["lease"])
        self.assertEqual(state["ticks"], [2050, 2051, 2045, 2055, 2560, 2510])
        self.assertEqual(state["trajectory"]["id"], 3)

    def connect(self, exe="reference53.exe", version=DEV53):
        path = Path("firmware") / exe
        if not path.is_file():
            self.skipTest("compile "+exe)
        def factory(**kw):
            self.device = HarnessPort(path,**kw)
            return self.device
        link = SerialLink("offline",version,factory)
        self.addCleanup(link.close)
        return link

    def test_read_only(self):
        link = self.connect()
        obs = Observer(link)
        self.assertTrue(obs.command({"cmd":"status"})["state"]["read_only"])
        for op in ("stop","home","begin","jog","grip"):
            with self.assertRaises(ValueError):
                obs.command({"cmd":op})
        with self.assertRaisesRegex(WireError,"unsupported"):
            link.wire.fast("poll")
        self.assertEqual(self.device.sent,["status"])
        self.device.corrupt = True
        obs.next_poll = 0
        obs.step()
        self.assertTrue(self.device.closed)
        with self.assertRaisesRegex(ValueError,"disconnected"):
            obs.command({"cmd":"status"})

    def test_version(self):
        with self.assertRaisesRegex(WireError,"identity"):
            self.connect("unified.exe",DEV53)
        self.assertTrue(self.device.closed)

    def test_unified(self):
        link = self.connect("unified.exe",UNIFIED)
        self.assertIn("jog",link.state["capabilities"])

    def test_reconnect(self):
        link = self.connect()
        link.wire.seq = 0
        self.assertEqual(link.read_status()["mode"], "ready")
        self.assertEqual(self.device.sent, ["status","status","hello","status"])

    def test_compact(self):
        link = self.connect()
        link.acquire(confirm=True, workspace_clear=True, physical_stop_ready=True, full_range=True)
        w = link.wire
        w.trajectory_begin(1,link.state["ticks"],40,2,800,300)
        r = w.heartbeat(compact=True)
        self.assertIn("status_delta",r)
        self.assertEqual(r["status"]["firmware"],DEV53)
        self.assertTrue(r["status"]["trajectory"]["active"])
        self.assertNotIn("status_delta",w.stop())
