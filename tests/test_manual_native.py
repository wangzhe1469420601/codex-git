"""Exercise the manual dispatcher and dev54 C++ protocol over subprocess pipes.

Build firmware/native/protocol_cli.cpp into local/current-protocol.exe, or set
ARM2_PROTOCOL_CLI to the current native build. No sockets or serial ports.
"""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from arm2 import serial_backend, service
from arm2.kinematics import fk, from_ticks
from arm2.serial_backend import ManualController, SerialLink, UNIFIED
from arm2.service import ControlServer
from arm2.wire import decode_line
from test_serial_backend import HarnessPort


EXE = Path(os.getenv("ARM2_PROTOCOL_CLI", "local/current-protocol.exe")).resolve()
pytestmark = pytest.mark.skipif(not EXE.is_file(), reason="build the dev54 native protocol CLI")
START = [2123, 2109, 1998, 2064, 2566, 2509]


class NativePort(HarnessPort):
    def __init__(self, **kwargs):
        super().__init__(EXE, **kwargs)
        self.batches = []

    def write(self, data):
        request = decode_line(data)
        if request["op"] == "trajectory_append":
            self.batches.append(request)
        return super().write(data)


@pytest.fixture
def native(monkeypatch):
    elapsed_ms = 0

    def now():
        return 10. + elapsed_ms / 1000

    # No HTTP listener. Keep the production dispatcher, tick and controller.
    monkeypatch.setattr(service.ThreadingHTTPServer, "__init__", lambda *args: None)
    monkeypatch.setattr(service, "time", SimpleNamespace(monotonic=now))
    monkeypatch.setattr(serial_backend, "monotonic", now)
    monkeypatch.setattr(serial_backend, "sleep", lambda seconds: None)
    link = SerialLink("fixture", UNIFIED, factory=NativePort)
    try:
        # Seed both position and register feedback before manual takeover.
        link.wire.fast("sim", _sim=dict(step_ms=10, samples=40, goals=START))
        controller = ManualController(link, confirm=True, workspace_clear=True,
                                      physical_stop_ready=True, full_range=True)
        server = ControlServer(0, controller)

        def send(cmd, **fields):
            request = dict(cmd=cmd, owner="test", epoch=server.epoch)
            return server.dispatch(request | fields)["state"]

        def step(allowed_error=None):
            nonlocal elapsed_ms
            elapsed_ms += 10
            board = link.wire.fast("sim", _sim=dict(step_ms=10))
            assert not board["fault"], board
            server.tick()
            state = send("status_fast")
            assert not state["fault"] and state["last_error"] in (None, allowed_error), state
            return state

        assert send("status_fast")["ticks"] == START
        yield send, step, link.device
    finally:
        link.close()


@pytest.mark.parametrize("axis", range(3), ids=["X", "Y", "Z"])
@pytest.mark.parametrize("direction", (-1, 1))
def test_native_tcp_hold_and_release(native, axis, direction):
    send, step, device = native
    v = [0, 0, 0]
    v[axis] = 12 * direction
    origin = fk(from_ticks(START))
    epoch = send("status_fast")["epoch"]
    for i in range(300):
        if i % 4 == 0:
            command = send("tcp", frame="B", v=v)
            assert command["epoch"] == epoch
        state = step()
        assert state["active"] and state["lease"]
    assert 0 < state["peak_jog_gap_ms"] < 110
    assert send("release")["epoch"] != epoch
    for _ in range(100):
        state = step()
    assert state["mode"] == "manual" and state["lease"] and state["verified"]
    assert not state["active"] and state["owner"] is None
    assert device.sent.count("release") == 1
    delta = [b-a for a, b in zip(origin, state["pose"])]
    assert delta[axis] * direction > 24, delta
    assert max(abs(delta[i]) for i in range(3) if i != axis) < 3, delta
    assert abs(delta[3]) < .3, delta


def test_native_movel_refills_beyond_capacity(native):
    send, step, device = native
    x, y, z, _ = fk(from_ticks(START))
    target = [x - 5, y, z, 0.]
    assert send("movel", pose=target)["active"]
    for _ in range(900):
        state = step()
        assert state["lease"] and state["trajectory"]["queued"] <= 32
        if not state["active"]:
            break
    assert state["trajectory"]["state"] == "completed"
    assert state["mode"] == "manual" and state["owner"] is None
    assert len(device.batches) > 4 and device.batches[-1]["final"]
    points = [point for batch in device.batches for point in batch["points"]]
    assert len(points) > 32
    assert [p["point_seq"] for p in points] == list(range(1, len(points)+1))
    assert state["ticks"] == points[-1]["targets"]
    assert state["pose"] == pytest.approx(target, abs=.6)


def test_native_stalled_page_releases_before_watchdog(native):
    send, step, device = native
    old_epoch = send("tcp", frame="B", v=[-12, 0, 0])["epoch"]
    for _ in range(15):
        state = step("jog_input_expired")
    assert state["last_error"] == "jog_input_expired"
    assert state["epoch"] != old_epoch
    for _ in range(85):
        state = step("jog_input_expired")
    assert state["mode"] == "manual" and state["lease"] and state["verified"]
    assert not state["active"] and state["owner"] is None
    assert device.sent.count("release") == 1
    with pytest.raises(ValueError, match="stale_control"):
        send("tcp", frame="B", v=[-12, 0, 0], epoch=old_epoch)
    assert device.sent.count("jog") > 1
    assert "jog" not in device.sent[device.sent.index("release"):]


def test_native_jog_then_movel_shares_trajectory_sequence(native):
    send, step, device = native
    for i in range(100):
        if i % 4 == 0:
            send("jog", v=[2, 0, 0, 0])
        state = step()
    prior_id = state["trajectory"]["id"]
    send("release")
    for _ in range(80):
        state = step()
    assert state["verified"]
    x, y, z, pitch = state["pose"]
    target = [x, y, z + 8, pitch]
    move = send("movel", pose=target)
    assert move["trajectory"]["id"] > prior_id
    for _ in range(500):
        state = step()
        if not state["active"]:
            break
    assert state["trajectory"]["state"] == "completed"
    assert state["pose"] == pytest.approx(target, abs=.6)
