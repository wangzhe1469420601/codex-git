"""Composed production Python/C++ protocol checks. Physical serial is forbidden."""
from pathlib import Path
from unittest.mock import patch
import hashlib
import io
import json
import shutil
import tempfile
import time
import unittest

from native_link import APP, ROOT, NativeLink, ControlService, FirmwareClient, DeviceError, AXES, LEADERS, TICK_DEG


class InitialIntegration(unittest.TestCase):
    def prepare_manual_fault(self, client, link):
        first=client.refresh()
        current=client.continuous_start(0,1,100,first['servos'][0]['position_ticks'])
        for _ in range(12):
            link.advance_ms=100
            current=client.continuous_keepalive()
        current=client.continuous_stop()
        self.assertGreater(abs(current['servos'][0]['position_ticks']-first['servos'][0]['origin_ticks']),64)
        link.inactive_elbow_offset=-6
        client.refresh()
        result=client.manual_range_disable()
        self.assertEqual(result['reason'],'manual_session_end_position_deviation')
        return result

    def test_explicit_recovery_preserves_origins_after_wide_motion(self):
        service,link,sid=self.connect()
        self.enable(service,sid)
        client=service._client
        fault=self.prepare_manual_fault(client,link)
        result=client.recover_manual_hold()
        self.assertEqual(result['reason'],'manual_hold_recovered')
        self.assertFalse(result['manual_range_enabled'])
        self.assertEqual(result['bus_writes'],fault['bus_writes']+1)
        for old,new in zip(fault['servos'],result['servos']):
            self.assertEqual(new['origin_ticks'],old['origin_ticks'])
            self.assertEqual(new['goal_ticks'],old['position_ticks'])
            self.assertEqual(new['torque_enabled_raw'],1)
        self.assertEqual(link.commands.count(542),1)
        service._accept_snapshot(result)

    def test_recovery_lost_reply_never_retries_the_write(self):
        service,link,sid=self.connect()
        self.enable(service,sid)
        self.prepare_manual_fault(service._client,link)
        link.drop_command=542
        with self.assertRaisesRegex(DeviceError,'response loss'):
            service._client.recover_manual_hold()
        self.assertEqual(link.commands.count(542),1)
        self.assertEqual(link.last_feedback['reason'],'manual_hold_recovered')
        self.assertTrue(all(m['torque_enabled_raw']==1 for m in link.last_feedback['servos']))

    def test_lost_stop_reply_releases_service_and_port(self):
        service,link,sid=self.connect(drop_command=532)
        self.enable(service,sid)
        pending=[]
        service._launch_continuous=lambda press:pending.append(press)
        payload=dict(session_id=sid,press_id='native-lost-stop',axis='base',direction=1,speed_deg_s=3.515625)
        service.command('jog_start',payload)
        service._wait_continuous=lambda *args:service.command('jog_stop',payload)
        service._run_continuous(pending.pop())
        self.assertFalse(service.status()['connected'])
        self.assertIsNone(service._client)
        self.assertTrue(link.closed)
        self.assertEqual(link.commands.count(530),1)
        self.assertEqual(link.commands.count(532),1)
        self.assertTrue(service.status()['torque_verified'])

    def test_session_defers_inactive_offset_until_explicit_end(self):
        service, link, sid = self.connect()
        self.enable(service, sid)
        client = service._client
        first = client.refresh()
        origins = [m['origin_ticks'] for m in first['servos']]
        goals = [m['goal_ticks'] for m in first['servos']]
        link.inactive_elbow_offset = -6
        current = client.refresh()
        service._accept_snapshot(current)
        self.assertIn('ID 14', service.status()['motion_warning'])
        for _ in range(2):
            current = client.continuous_start(0, 1, 60, current['servos'][0]['position_ticks'])
            for _ in range(10):
                link.advance_ms = 100
                current = client.continuous_keepalive()
                self.assertTrue(current['continuous_active'])
            current = client.continuous_stop()
            self.assertEqual(current['state'], 'ready')
            self.assertEqual(current['servos'][3]['goal_ticks'], goals[3])
            self.assertEqual(current['servos'][3]['position_ticks'], goals[3]-6)
        service._accept_snapshot(current)
        writes = current['bus_writes']
        result = service.command('end', {'session_id': sid})
        self.assertFalse(result['end_verified'])
        self.assertFalse(result['connected'])
        self.assertTrue(result['continuous_supported'])
        self.assertFalse(result['manual_range']['firmware_enabled'])
        self.assertEqual(result['control_issue']['code'], 'manual_session_end_position_deviation')
        self.assertEqual(link.last_feedback['bus_writes'], writes)
        self.assertEqual([m['origin_ticks'] for m in link.last_feedback['servos']], origins)
        self.assertTrue(all(m['torque_enabled_raw']==1 for m in link.last_feedback['servos']))
        self.assertTrue(link.closed)

    def setUp(self):
        self.guard = patch("serial.Serial", side_effect=AssertionError("Hardware forbidden"))
        self.guard.start()
        self.temp = tempfile.TemporaryDirectory(dir=ROOT)
        self.root = Path(self.temp.name)
        shutil.copytree(APP / "profiles", self.root / "profiles")
        self.services = []
        self.links = []

    def tearDown(self):
        for service in self.services:
            service.shutdown()
        for link in self.links:
            link.close()
        self.temp.cleanup()
        self.guard.stop()

    def connect(self, pose="center", link=None, **link_options):
        if link is None:
            link = NativeLink(pose=pose, **link_options)
            self.links.append(link)
        service = ControlService(self.root)
        self.services.append(service)
        service.client_factory = lambda *_: FirmwareClient(link)
        service.command("mode", {"mode": "hardware"})
        state = service.command("begin", {"owner": "manual", "workspace_clear": True, "stop_ready": True})
        return service, link, state["session_id"]

    def enable(self, service, sid):
        return service.command("manual_range_enable", {"session_id": sid, "confirm_range": True,
                                                       "workspace_clear": True, "stop_ready": True})

    def save(self, service, sid, actual=False):
        return service.command("initial_save", {"session_id": sid, "confirm_save": True,
                                                 "accept_actual": actual})

    @staticmethod
    def by_id(snapshot):
        return {m["id"]: m for m in snapshot["servos"]}

    def test_enable_disable_is_no_motion_no_origin_change(self):
        service, link, sid = self.connect()
        before = service._client.refresh()
        state = self.enable(service, sid)
        self.assertTrue(state["manual_range"]["enabled"])
        current = service._client.refresh()
        self.assertEqual(current["bus_writes"], before["bus_writes"])
        self.assertEqual([m["origin_ticks"] for m in current["servos"]], [m["origin_ticks"] for m in before["servos"]])
        self.assertEqual([m["goal_ticks"] for m in current["servos"]], [m["goal_ticks"] for m in before["servos"]])
        self.assertEqual(link.commands.count(540), 1)
        state = service.command("manual_range_disable", {"session_id": sid})
        self.assertFalse(state["manual_range"]["enabled"])
        self.assertEqual(service._client.refresh()["bus_writes"], before["bus_writes"])

    def test_all_five_axes_both_directions_travel_more_than_64_ticks(self):
        for axis in range(5):
            for direction in (-1, 1):
                with self.subTest(axis=axis, direction=direction):
                    service, link, sid = self.connect()
                    self.enable(service, sid)
                    client = service._client
                    before = client.refresh()
                    motors = self.by_id(before)
                    start = motors[LEADERS[axis]]["position_ticks"]
                    current = client.continuous_start(axis, direction, 100, start)
                    for _ in range(12):
                        self.assertTrue(current["continuous_active"])
                        link.advance_ms = 100
                        current = client.continuous_keepalive()
                    current = client.continuous_stop()
                    selected = {12, 13} if axis == 1 else {LEADERS[axis]}
                    distance = self.by_id(current)[LEADERS[axis]]["position_ticks"] - start
                    self.assertGreater(distance * direction * (-1 if axis == 0 else 1), 64)
                    self.assertFalse(current["continuous_active"])
                    for motor in current["servos"]:
                        old = motors[motor["id"]]
                        self.assertEqual(motor["origin_ticks"], old["origin_ticks"])
                        self.assertEqual(motor["torque_enabled_raw"], 1)
                        self.assertLessEqual(motor["manual_min_ticks"], motor["goal_ticks"])
                        self.assertGreaterEqual(motor["manual_max_ticks"], motor["goal_ticks"])
                        if motor["id"] not in selected:
                            self.assertEqual(motor["goal_ticks"], old["goal_ticks"])
                    writes = current["bus_writes"]
                    link.advance_ms = 600
                    self.assertEqual(client.refresh()["bus_writes"], writes)
                    service.command("end", {"session_id": sid})

    def move_to_boundary(self, service, link, axis, direction):
        client = service._client
        before = client.refresh()
        expected = self.by_id(before)[LEADERS[axis]]["position_ticks"]
        current = client.continuous_start(axis, direction, 100, expected)
        for _ in range(120):
            if not current["continuous_active"]:
                break
            link.advance_ms = 250
            current = client.continuous_keepalive()
        self.assertFalse(current["continuous_active"])
        self.assertEqual(current["state"], "ready")
        self.assertIn("boundary", current["continuous_reason"])
        return current

    def test_latest_shoulder_pair_stops_at_joint_limit_without_auto_alignment(self):
        service, link, sid = self.connect(pose="latest")
        self.enable(service, sid)
        current = self.move_to_boundary(service, link, 1, 1)
        motors = self.by_id(current)
        self.assertEqual(motors[12]["position_ticks"], 3060)
        self.assertEqual(motors[13]["position_ticks"], 1024)
        self.assertEqual(motors[12]["origin_ticks"], 2385)
        self.assertEqual(motors[13]["origin_ticks"], 1699)
        self.assertEqual(motors[12]["position_ticks"] + motors[13]["position_ticks"], 4084)

    def test_gripper_uses_both_factory_endpoints_and_factory_angles(self):
        for direction, endpoint in ((-1, 2047), (1, 3150)):
            with self.subTest(direction=direction):
                service, link, sid = self.connect()
                self.enable(service, sid)
                current = self.move_to_boundary(service, link, 4, direction)
                self.assertEqual(self.by_id(current)[1]["position_ticks"], endpoint)
                service.command("refresh", {"session_id": sid})
                angle = service.status()["axes"][4]["angle_deg"]
                self.assertAlmostEqual(angle, endpoint*TICK_DEG-90, places=3)
                service.command("end", {"session_id": sid})

    def test_exact_target_save_is_readonly_persistent_and_restart_never_moves(self):
        service, link, sid = self.connect(pose="target")
        before = service._client.refresh()
        count = len(link.commands)
        self.save(service, sid)
        self.assertGreaterEqual(len(link.commands)-count, 3)
        self.assertTrue(all(cmd == 520 for cmd in link.commands[count:]))
        self.assertEqual(service._client.snapshot["bus_writes"], before["bus_writes"])
        saved = json.loads((self.root / "data/initial-position-hardware.json").read_text(encoding="utf-8"))
        self.assertTrue(saved["target_matched"])
        self.assertEqual(saved["positions"]["12"], 3072)
        self.assertEqual(saved["positions"]["13"], 1024)
        self.assertEqual(saved["angles"]["shoulder"], 90)
        self.assertEqual(saved["angles"]["elbow"], 90)
        self.assertAlmostEqual(saved["angles"]["gripper"], 175.4296875, places=3)
        self.assertEqual(saved["angle_convention"], "roarm-existing-gripper-a-factory-v1")
        text = json.dumps(saved).lower()
        for forbidden in ("session_id", "press_id", "token", "authorization"):
            self.assertNotIn(forbidden, text)
        count = len(link.commands)
        restarted = ControlService(self.root)
        self.services.append(restarted)
        self.assertIsNone(restarted.status()["initial_position"])
        restarted.command("mode", {"mode": "hardware"})
        self.assertEqual(restarted.status()["initial_position"]["positions"], saved["positions"])
        self.assertFalse(restarted.status()["connected"])
        self.assertFalse(restarted.status()["manual_range"]["enabled"])
        self.assertEqual(len(link.commands), count)

    def test_latest_pose_requires_explicit_actual_override(self):
        service, link, sid = self.connect(pose="latest")
        before = service._client.refresh()["bus_writes"]
        with self.assertRaises((DeviceError, ValueError)):
            self.save(service, sid)
        self.assertFalse((self.root / "data/initial-position-hardware.json").exists())
        self.save(service, sid, actual=True)
        saved = json.loads((self.root / "data/initial-position-hardware.json").read_text(encoding="utf-8"))
        self.assertFalse(saved["target_matched"])
        self.assertAlmostEqual(saved["angles"]["shoulder"], 29.619140625, places=3)
        self.assertEqual(saved["positions"]["13"], 1699)
        self.assertEqual(service._client.snapshot["bus_writes"], before)

    def test_new_desktop_session_does_not_adopt_orphaned_wide_grant(self):
        first, link, sid = self.connect()
        self.enable(first, sid)
        second, _, second_sid = self.connect(link=link)
        self.assertFalse(second.status()["manual_range"]["enabled"])
        count = link.commands.count(530)
        with self.assertRaises((DeviceError, ValueError)):
            second.command("jog_start", {"session_id": second_sid, "press_id": "orphan-test",
                                           "axis": "base", "direction": 1, "speed_deg_s": 5})
        self.assertEqual(link.commands.count(530), count)

    def test_wide_motion_host_release_under_uart_bandwidth_budget(self):
        service, link, sid = self.connect(wire_delay=True, stop_delay=.2)
        self.enable(service, sid)
        payload = {"session_id": sid, "press_id": "uart-test"}
        service.command("jog_start", {**payload, "axis": "base", "direction": 1, "speed_deg_s": 8.7890625})
        until = time.monotonic()+1.6
        while time.monotonic() < until and service.status()["busy"]:
            service.command("jog_keepalive", payload)
            time.sleep(.08)
        service.command("jog_stop", payload)
        until = time.monotonic()+3
        while service.status()["busy"] and time.monotonic()<until:
            time.sleep(.02)
        self.assertFalse(service.status()["busy"])
        self.assertEqual(link.commands.count(530), 1)
        self.assertFalse(service.status()["continuous"]["active"])
        self.assertEqual(service.status()["state"], "ready")
        self.assertTrue(service.status()["torque_verified"])


if __name__ == "__main__":
    output = io.StringIO()
    result = unittest.TextTestRunner(stream=output, verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(InitialIntegration))
    (ROOT/"native-integration.log").write_text(output.getvalue(), encoding="utf-8")
    paths = list((Path(r"D:\arms\outputs\firmware\servo-console-0.3.8")/"firmware/include").glob("*.h"))
    paths += list((APP/"backend").glob("*.py"))
    report = {"passed":result.wasSuccessful(),"tests":result.testsRun,"failures":len(result.failures),"errors":len(result.errors),
              "hardware_access":False,"real_cpp_controller_and_python_transport":True,
              "sources":{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}}
    (ROOT/"native-integration.json").write_text(json.dumps(report,indent=2), encoding="utf-8")
    print(output.getvalue())
    raise SystemExit(0 if result.wasSuccessful() else 1)
