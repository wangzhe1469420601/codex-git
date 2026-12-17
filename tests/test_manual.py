"""Real HTTP controller and wire contract with a deterministic test clock."""
from types import SimpleNamespace

import pytest

from arm2.kinematics import fk, from_ticks
from arm2.serial_backend import ManualController, SerialLink, UNIFIED, WireError
from arm2.service import ControlServer

TICKS = [2123, 2109, 1998, 2064, 2566, 2509]


class Wire:
    firmware = UNIFIED
    session_id = "test"

    def __init__(self, clock):
        self.clock = clock
        self.calls = []
        self.reply = dict(p=TICKS, goal=TICKS, target=TICKS, frame=1,
                          state="manual", fault=False, lease=True, reason="",
                          voltage=12100, verified=False, active=False,
                          traj="stopped", count=0, id=7)
        self.fail = None

    def jog(self, v):
        return self.fast("jog", v=v)

    def release(self):
        return self.fast("release")

    def fast(self, op, **data):
        self.calls.append((self.clock.now, op, data))
        if self.fail == op:
            raise WireError("blocked_by_board", {"ok": False})
        s = self.reply
        s["frame"] += 1
        if op == "jog":
            if not s["active"]:
                s["id"] += 1
            s.update(active=True, traj="running", verified=False)
        elif op in ("stop", "release"):
            s.update(active=False, traj="stopped", verified=True, count=0,
                     lease=op == "release", state="manual" if op == "release" else "ready")
        elif op == "trajectory_begin":
            assert data["trajectory_id"] > s["id"]
            s.update(active=True, id=data["trajectory_id"], traj="buffering", verified=False)
        elif op == "trajectory_append":
            assert s["id"] == data["trajectory_id"]
            assert len(data["points"]) <= 8
            s["count"] += len(data["points"])
            assert s["count"] <= 32
        return s.copy()


@pytest.fixture
def rig(monkeypatch):
    clock = SimpleNamespace(now=10.)
    monkeypatch.setattr("arm2.service.time.monotonic", lambda: clock.now)
    monkeypatch.setattr("arm2.serial_backend.monotonic", lambda: clock.now)
    link = object.__new__(SerialLink)
    link.wire = Wire(clock)
    link.read_status = lambda: link.wire.calls.append((clock.now, "status", {}))
    link.acquire = lambda **kw: link.state.update(mode="manual", lease=True)
    link.state = dict(ticks=TICKS, q=from_ticks(TICKS), pose=fk(from_ticks(TICKS)),
                      mode="ready", fault=None, lease=False, trajectory={"id": 7},
                      feedback_valid=True, powered=True, torque_on=True, stationary=True)
    c = ManualController(link, confirm=True, workspace_clear=True,
                         physical_stop_ready=True, full_range=True)
    with ControlServer(0, c) as server:
        def send(cmd, **fields):
            return server.dispatch(dict({"cmd": cmd, "owner": "panel", "epoch": server.epoch}, **fields))
        yield clock, server, link.wire, send


def test_worker_refreshes_jog_but_never_extends_abandoned_press(rig):
    clock, server, wire, send = rig
    initial = send("jog", v=[2, 0, 0, 0])["state"]["epoch"]
    for i in range(1, 22):
        clock.now = 10 + i / 100
        server.tick()
        send("status_fast")
    jogs = [t for t, op, _ in wire.calls if op == "jog"]
    stops = [t for t, op, _ in wire.calls if op == "release"]
    assert len(jogs) >= 2 and len(stops) == 1
    assert 0 < stops[0] - jogs[-1] < .15
    assert stops[0] <= 10.15 and initial != server.epoch
    with pytest.raises(ValueError, match="stale_control"):
        send("jog", epoch=initial, v=[2, 0, 0, 0])
    assert send("status_fast")["state"]["lease"]


def test_late_request_cannot_revive_stalled_worker(rig):
    clock, server, wire, send = rig
    old = send("jog", v=[1, 0, 0, 0])["state"]["epoch"]
    clock.now += .16
    with pytest.raises(ValueError, match="stale_control"):
        send("jog", epoch=old, v=[1, 0, 0, 0])
    assert [c[1] for c in wire.calls] == ["jog", "release"]


def test_reordered_hold_cannot_shorten_newer_deadline(rig, monkeypatch):
    clock, server, wire, send = rig
    send("jog", v=[1, 0, 0, 0])
    clock.now = 10.035
    # First renewal is waiting behind serial I/O. The later one wins the lock.
    from contextlib import contextmanager
    original = server.lock
    @contextmanager
    def delayed():
        monkeypatch.setattr(server, "lock", original)
        clock.now = 10.070
        send("jog", v=[2, 0, 0, 0])
        yield
    monkeypatch.setattr(server, "lock", delayed())
    send("jog", v=[2, 0, 0, 0])
    assert server.expires == pytest.approx(10.210)
    # Neither repeated packet may write a second serial command on arrival.
    assert [op for _, op, _ in wire.calls] == ["jog"]
    clock.now = 10.211
    server.tick()
    assert [op for _, op, _ in wire.calls] == ["jog", "release"]


def test_identical_renewal_does_not_wait_for_serial_io(rig, monkeypatch):
    from threading import Thread, Event
    clock, server, wire, send = rig
    args = dict(v=[2, 0, 0, 0])
    send("jog", **args)
    snapshot = wire.fast
    entered, resume, replied = Event(), Event(), Event()
    def stalled(op, **kw):
        entered.set()
        resume.wait(2)
        return snapshot(op, **kw)
    monkeypatch.setattr(wire, "fast", stalled)
    clock.now = 10.09
    worker = Thread(target=server.tick)
    worker.start()
    assert entered.wait(1)
    clock.now = 10.118
    results = []
    def renew():
        results.append(send("jog", **args))
        replied.set()
    browser = Thread(target=renew)
    browser.start()
    try:
        assert replied.wait(.5), "renewal blocked on serial transaction"
        assert results[0]["event"] == "renewed"
        assert server.expires == pytest.approx(10.258)
    finally:
        clock.now = 10.146
        resume.set()
        worker.join(1)
        browser.join(1)
    assert send("status_fast")["state"]["active"]
    assert send("release")["state"]["verified"]
    assert [op for _, op, _ in wire.calls] == ["jog", "jog", "release"]


def test_release_fences_renewals_before_acquiring_serial_lock(rig, monkeypatch):
    from contextlib import contextmanager
    clock, server, wire, send = rig
    epoch = send("jog", v=[1, 0, 0, 0])["state"]["epoch"]
    original = server.lock

    @contextmanager
    def wait_for_serial():
        monkeypatch.setattr(server, "lock", original)
        clock.now += .065
        with pytest.raises(ValueError, match="stale_control"):
            send("jog", v=[1, 0, 0, 0], epoch=epoch)
        server.tick()
        yield

    monkeypatch.setattr(server, "lock", wait_for_serial())
    assert send("release")["state"]["verified"]
    assert [op for _, op, _ in wire.calls] == ["jog", "release"]
    assert server.epoch != epoch
    assert send("jog", v=[1, 0, 0, 0])["state"]["active"]


def test_long_tcp_hold_and_repeat_after_release(rig):
    clock, server, wire, send = rig
    epoch = server.epoch
    for i in range(1001):
        clock.now = 10 + i / 100
        if i % 10 == 0:
            state = send("tcp", v=[-12, 0, 0], frame="B")["state"]
            assert state["epoch"] == epoch and state["active"]
        server.tick()
    jogs = [t for t, op, data in wire.calls if op == "jog"]
    assert max(b-a for a, b in zip(jogs, jogs[1:])) < .1
    assert all(c[1] == "jog" and c[2]["v"] == [2, -32, 40, -8] for c in wire.calls)
    state = send("release")["state"]
    assert state["epoch"] != epoch and state["verified"] and state["lease"]
    assert not state["active"] and state["owner"] is None
    assert send("tcp", v=[0, 0, 12])["state"]["active"]


def test_move_after_jog_refills_and_is_interruptible(rig):
    clock, server, wire, send = rig
    send("jog", v=[1, 0, 0, 0])
    send("release")
    x, y, z, _ = fk(from_ticks(TICKS))
    state = send("movel", pose=[x - 5, y, z, 0])["state"]
    assert state["active"] and state["trajectory"]["id"] == 9
    for _ in range(12):
        clock.now += .055
        server.tick()
    assert wire.reply["count"] == 32
    wire.reply["count"] -= 8
    for _ in range(4):
        clock.now += .055
        server.tick()
    points = [p for _, op, data in wire.calls if op == "trajectory_append" for p in data["points"]]
    assert len(points) == 40
    prev = TICKS
    for p in points:
        assert sum(p["targets"][1:3]) == sum(TICKS[1:3])
        assert max(abs(a-b) for a, b in zip(prev, p["targets"])) <= 3
        prev = p["targets"]
    assert not send("stop", owner="other")["state"]["lease"]
    clock.now += .2
    server.tick()
    assert wire.calls[-1][1] == "status"
    assert not send("status_fast")["state"]["active"]


def test_invalid_motion_never_captures_control(rig):
    clock, server, wire, send = rig
    with pytest.raises(ValueError):
        send("tcp", v=[0, 0, 0])
    assert send("status_fast")["state"]["owner"] is None
    assert not wire.calls
    send("jog", v=[2, 0, 0, 0])
    with pytest.raises(ValueError, match="busy"):
        send("grip", tick=2500)
    with pytest.raises(ValueError, match="busy"):
        send("release", owner="other")
    send("release")


def test_rejected_worker_renewal_discards_intent(rig):
    clock, server, wire, send = rig
    original = send("jog", v=[2, 0, 0, 0])["state"]["epoch"]
    wire.fail = "jog"
    for i in range(1, 25):
        clock.now += .01
        server.tick()
    assert [op for _, op, _ in wire.calls].count("jog") == 2
    state = send("status_fast")["state"]
    assert state["last_error"] == "blocked_by_board"
    assert state["owner"] is None and server.epoch != original


def test_fault_visible_while_live_serial_status_is_readable(rig):
    clock, server, wire, send = rig
    wire.reply.update(fault=True, state="fault", reason="jog_timeout", lease=False, traj="fault")
    clock.now += .1
    server.tick()
    state = send("status_fast")["state"]
    assert state["fault"] == "jog_timeout" and not state["lease"]
    with pytest.raises(ValueError, match="jog_timeout"):
        send("jog", v=[2, 0, 0, 0])
    with pytest.raises(ValueError):
        send("rearm")
    assert [op for _, op, _ in wire.calls] == ["poll"]


@pytest.mark.parametrize("cmd", ["stop", "release", "expire"])
def test_failed_brake_is_not_retried_or_downgraded(rig, cmd):
    clock, server, wire, send = rig
    send("jog", v=[1, 0, 0, 0])
    wire.fail = "stop" if cmd == "stop" else "release"
    if cmd == "expire":
        clock.now += .145
        server.tick()
    else:
        with pytest.raises(WireError):
            send(cmd)
    server.tick()
    state = send("status_fast")["state"]
    assert [op for _, op, _ in wire.calls] == ["jog", wire.fail]
    assert state["fault"] == "stop_unconfirmed:blocked_by_board"
    assert state["owner"] is None and state["active"] is None


def test_rejected_first_jog_does_not_send_release(rig):
    clock, server, wire, send = rig
    wire.fail = "jog"
    with pytest.raises(WireError):
        send("tcp", v=[-5, 0, 0])
    assert [op for _, op, _ in wire.calls] == ["jog"]
    assert send("status_fast")["state"]["owner"] is None


def test_busy_rejection_preserves_current_owners_release(rig):
    clock, server, wire, send = rig
    epoch = send("movej", q=from_ticks(TICKS))["state"]["epoch"]
    with pytest.raises(ValueError, match="busy"):
        send("jog", owner="other", v=[1, 0, 0, 0])
    assert send("release", epoch=epoch)["state"]["verified"]


def test_frozen_feedback_cancels_remaining_trajectory_once(rig):
    clock, server, wire, send = rig
    x, y, z, _ = fk(from_ticks(TICKS))
    send("movel", pose=[x - 5, y, z, 0])
    for _ in range(18):
        clock.now += .06
        wire.reply["frame"] = 2
        server.tick()
    ops = [op for _, op, _ in wire.calls]
    assert ops.count("release") == 1
    assert "trajectory_append" not in ops[ops.index("release"):]
    state = send("status_fast")["state"]
    assert state["last_error"] == "feedback_lost"
    assert state["owner"] is None


def test_stop_interrupts_rearm_before_begin(rig, monkeypatch):
    from threading import Thread
    clock, server, wire, send = rig
    send("stop")
    link = server.controller.link
    stopper = Thread(target=lambda: send("stop", owner="other"))
    def read_during_rearm():
        if not stopper.is_alive():
            stopper.start()
        assert server.stop_requested.wait(1)
        return link.state
    monkeypatch.setattr(link, "acquire", SerialLink.acquire.__get__(link))
    monkeypatch.setattr(link, "read_status", read_during_rearm)
    with pytest.raises(ValueError, match="stop_requested"):
        send("rearm")
    stopper.join(1)
    assert not stopper.is_alive()
    assert [op for _, op, _ in wire.calls] == ["stop", "stop"]


def test_x_minus_recorded_lag_slows_elbow_and_releases_on_divergence(rig):
    # COM3 trajectory 8. Only recorded observations are replayed here.
    clock, server, wire, send = rig
    wire.reply["p"] = [2051, 2074, 2033, 2077, 2562, 2509]
    server.tick()
    epoch = send("tcp", v=[-4, 0, 0])["state"]["epoch"]
    assert wire.calls[-1][2]["v"] == [0, -11, 13, -2]
    wire.reply["p"] = [2051, 2074, 2033, 2081, 2562, 2509]
    clock.now += .055
    server.tick()
    send("tcp", v=[-4, 0, 0])
    wire.reply["p"] = [2051, 2074, 2034, 2083, 2562, 2509]
    clock.now += .055
    server.tick()
    vector = [data["v"] for _, op, data in wire.calls if op == "jog"][-1]
    assert vector[:2] == [0, -11] and vector[3] == -2
    assert 0 < vector[2] < 13
    assert [op for _, op, _ in wire.calls].count("release") == 1
    state = send("status_fast")["state"]
    assert state["last_error"] == "tcp_tracking_error"
    assert state["tcp_tracking"]["lateral_mm"] == pytest.approx(2.97, abs=.01)
    assert not state["active"] and state["lease"] and state["verified"]
    with pytest.raises(ValueError, match="stale_control"):
        send("tcp", epoch=epoch, v=[-4, 0, 0])


def test_tracking_ignores_forward_distance_and_checks_pitch(rig):
    clock, server, wire, send = rig
    send("tcp", v=[-4, 0, 0])
    # A wrist change alone tilts the gripper with little lateral travel.
    wire.reply["p"] = [*TICKS[:4], TICKS[4]+8, TICKS[5]]
    clock.now += .055
    server.tick()
    assert send("status_fast")["state"]["last_error"] == "tcp_tracking_error"
    assert wire.calls[-1][1] == "release"


def test_speed_change_preserves_line_tracking(rig):
    clock, server, wire, send = rig
    send("tcp", v=[-4, 0, 0])
    wire.reply["p"] = [*TICKS[:3], TICKS[3]+4, *TICKS[4:]]
    clock.now += .055
    server.tick()
    tracking = send("tcp", v=[-5, 0, 0])["state"]["tcp_tracking"]
    assert tracking["lateral_mm"] > 1.8 and tracking["reduced"]


def test_start_in_standby_does_not_write_hold_or_take_lease(rig):
    clock, server, wire, send = rig
    link = server.controller.link
    link.state.update(mode="ready", lease=False, active=False)
    controller = ManualController(link, confirm=True, workspace_clear=True,
                                  physical_stop_ready=True, full_range=True, standby=True)
    controller.step()
    assert not link.state["lease"] and link.state["mode"] == "ready"
    assert [op for _, op, _ in wire.calls] == ["status"]
    assert controller.command(dict(cmd="rearm"))["state"]["lease"]


def test_standby_observes_unleased_startup_home_until_ready(rig):
    clock, server, wire, send = rig
    link = server.controller.link
    link.state.update(mode="waiting_power", lease=False, active=False)
    link.close = lambda: wire.calls.append((clock.now, "close", {}))
    c = ManualController(link, confirm=True, workspace_clear=True,
                         physical_stop_ready=True, full_range=True, standby=True)
    for mode in ("checking", "homing", "homing", "ready"):
        clock.now += 1.1
        link.state.update(mode=mode, active=mode=="homing", startup_home=mode=="homing")
        c.step()
        assert c.command({"cmd":"status_fast"})["state"]["mode"] == mode
        if mode != "ready":
            with pytest.raises(ValueError, match="not_ready"):
                c.command({"cmd":"rearm"})
    assert [op for _, op, _ in wire.calls] == ["status"]*4
    assert not link.state["lease"]
    link.state.update(mode="homing", active=True, startup_home=False)
    clock.now += 1.1
    c.step()
    assert c.command({"cmd":"status"})["state"]["mode"] == "disconnected"


def test_usb_reconnect_never_replays_motion_or_auto_acquires(rig):
    clock, server, wire, send = rig
    link = server.controller.link
    link.port = "COM_TEST"
    epoch = send("tcp", v=[-4, 0, 0])["state"]["epoch"]
    server.controller._fail(OSError("WriteFile failed"))
    state = send("status_fast")["state"]
    assert state["mode"] == "disconnected" and state["can_reconnect"]
    assert state["ticks"] is state["lease"] is state["active"] is None
    assert state["serial_port"] == "COM_TEST"
    def reopen():
        wire.calls.append((clock.now, "status", {}))
        link.state.update(mode="ready", active=False, lease=False, feedback_valid=True)
        return link.state
    link.reopen = reopen
    link.acquire = lambda **kw: pytest.fail("unrequested takeover")
    fresh = send("reconnect", port="other")["state"]
    assert fresh["mode"] == "ready" and fresh["epoch"] != epoch
    assert fresh["owner"] is None and not fresh["can_reconnect"]
    assert fresh["last_error"] is None and not fresh["lease"]
    for cmd in ("jog", "tcp", "release", "rearm"):
        with pytest.raises(ValueError, match="stale_control"):
            send(cmd, epoch=epoch)
    with pytest.raises(ValueError, match="already_connected"):
        send("reconnect")
    for i in range(3):
        clock.now += 1.1
        server.tick()
    assert all(op == "status" for _, op, _ in wire.calls[1:])


def test_reconnect_failed_then_busy_then_unpowered(rig):
    clock, server, wire, send = rig
    c = server.controller
    c._fail(OSError("lost"))
    c.link.close = lambda: wire.calls.append((clock.now, "close", {}))
    def missing():
        raise OSError("port_missing")
    c.link.reopen = missing
    with pytest.raises(OSError, match="port_missing"):
        send("reconnect")
    assert send("status_fast")["state"]["can_reconnect"]
    c.link.reopen = lambda: c.link.state
    with pytest.raises(WireError, match="busy"):
        send("reconnect")
    c.link.state.update(lease=False, active=False, mode="waiting_power", powered=False)
    state = send("reconnect")["state"]
    assert state["mode"] == "waiting_power" and not state["lease"]
    c.link.state.update(lease=True, mode="manual")
    c.link.read_status = lambda: c.link.state
    clock.now += 1.2
    server.tick()
    assert send("status_fast")["state"]["mode"] == "disconnected"
    assert set(op for _, op, _ in wire.calls) == {"close"}
