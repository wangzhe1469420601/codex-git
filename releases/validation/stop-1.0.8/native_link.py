"""Production Python -> production firmware API -> fake bus. No device access."""
import json
import hashlib
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
APP = Path(r"D:\arms\outputs\robot_control\Arm-Studio-1.0")
sys.path.insert(0, str(APP))
from app import Application
from backend.control import ControlService
from backend.transport import DeviceError, FirmwareClient
from backend.kinematics import AXES, LEADERS, TICK_DEG


class NativeLink:
    def __init__(self, stalled=False, wire_delay=False, drop_command=None, pose='center', stop_delay=0):
        env = dict(os.environ)
        env["PATH"] = r"C:\Users\admin\Documents\x86_64-8.1.0-release-posix-sjlj-rt_v6-rev0\mingw64\bin" + os.pathsep + env.get("PATH", "")
        self.process = subprocess.Popen(
            [str(ROOT / "native_protocol_fixture.exe")] + (["--stall"] if stalled else []) + ["--pose="+pose],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, bufsize=1, env=env, creationflags=subprocess.CREATE_NO_WINDOW)
        self.replies = queue.Queue()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        self.lock = threading.Lock()
        self.clock = time.monotonic()
        self.advance_ms = 0
        self.closed = False
        self.commands = []
        self.last_feedback = None
        self.wire_delay = wire_delay
        self.drop_command = drop_command
        self.inactive_elbow_offset = 0
        self.stop_delay = stop_delay

    def _read(self):
        for line in self.process.stdout:
            self.replies.put(line)

    def exchange(self, message, timeout=5):
        with self.lock:
            now = time.monotonic()
            elapsed = int((now - self.clock) * 1000) + self.advance_ms
            self.clock, self.advance_ms = now, 0
            self.commands.append(message["T"])
            self.process.stdin.write(json.dumps({"elapsed_ms": elapsed, "request": message, "inactive_elbow_offset": self.inactive_elbow_offset}) + "\n")
            self.process.stdin.flush()
            try:
                line = self.replies.get(timeout=max(timeout, 2))
                reply = json.loads(line)
            except queue.Empty:
                raise RuntimeError("Native firmware fixture response timeout") from None
            self.last_feedback = {k: v for k, v in reply.items() if k not in {"session", "token", "req"}}
            if self.wire_delay:
                # 8N1 wire time plus an explicit 40 ms fake bus allowance.
                delay = (len(line.encode()) + len(json.dumps(message).encode())) / 11520 + .04
                if message['T'] == 532:
                    delay += self.stop_delay
                time.sleep(delay)
                if delay > timeout:
                    raise DeviceError("Simulated UART response exceeded request deadline")
            if self.drop_command == message["T"]:
                self.drop_command = None
                raise DeviceError("Injected response loss after firmware accepted command")
            return reply

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.process.stdin.close()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()  # Only this test's own fake-bus process.
            self.process.wait(timeout=3)
        self.reader.join(timeout=1)
        self.process.stdout.close()
