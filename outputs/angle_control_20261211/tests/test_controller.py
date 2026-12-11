"""Integrated behavior under the same configured mapping used by the GUI."""
from concurrent.futures import TimeoutError
from pathlib import Path
import tempfile
import threading
import time
import unittest
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app.controller import AngleController
from app.model import default_config,save_config,HOME_TICKS,tick_to_angle,load_config
from app.mock_driver import MockDriver

class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        self.path=Path(self.directory.name)/'arm.json';save_config(self.path,default_config())
        self.drivers=[]
        def factory(mode,config):
            driver=MockDriver(config,motion_duration_s=.07);self.drivers.append(driver);return driver
        self.controller=AngleController(self.path,driver_factory=factory,log_directory=self.directory.name)
        self.addCleanup(self.cleanup)
    def cleanup(self):
        c=self.controller
        if c.driver:
            try:c.disconnect().result(3)
            except Exception:pass
        c.shutdown()
    def connect(self):self.controller.connect().result(2);return self.controller.driver
    def wait(self,predicate):
        deadline=time.monotonic()+1
        while not predicate():
            if time.monotonic()>deadline:self.fail('Condition deadline')
            time.sleep(.002)
    def test_construction_and_connection_do_not_reset(self):
        self.assertFalse(self.drivers);d=self.connect();self.assertFalse(d.motion_log)
    def test_hardware_confirmation_before_factory(self):
        with self.assertRaises(ValueError):self.controller.connect('hardware')
        self.assertFalse(self.drivers)
    def test_tick_angle_round_trip_controls_integer_target(self):
        self.connect();angle=tick_to_angle(self.controller.config,'base',2700)
        self.controller.move_axis('base',angle).result(2)
        self.assertEqual(self.controller.snapshot()['positions'][0],2700)
    def test_multi_axis_updates_all_targets_and_pairs_shoulders(self):
        self.connect();angles=dict(base=1,shoulder=-3,elbow=-3,wrist=1,gripper=-1)
        self.controller.move_pose(angles).result(2)
        q=self.controller.snapshot();self.assertEqual(sum(q['positions'][1:3]),4096)
        for axis,angle in angles.items():self.assertLess(abs(q['angles_deg'][axis]-angle),.05)
    def test_bad_angle_and_speed_never_dispatch(self):
        d=self.connect()
        for value in (1000,float('nan'),True):
            with self.assertRaises(ValueError):self.controller.move_axis('base',value)
        with self.assertRaises(ValueError):self.controller.move_axis('base',1,speed_deg_s=100)
        self.assertFalse(d.motion_log)
    def test_reset_requires_confirmation_and_uses_config(self):
        d=self.connect();self.controller.move_axis('base',10).result(2)
        count=len(d.motion_log)
        with self.assertRaises(ValueError):self.controller.reset()
        self.assertEqual(len(d.motion_log),count)
        self.controller.reset(confirmed=True).result(2)
        self.assertEqual(self.controller.snapshot()['positions'],list(HOME_TICKS))
        self.assertEqual(d.motion_log[-1]['speed_ticks_s'],40)
    def test_custom_safe_pose_is_persisted_without_motion(self):
        d=self.connect();angles=dict(base=2,shoulder=-2,elbow=-4,wrist=1,gripper=0)
        self.controller.save_safe_pose(angles,confirmed=True)
        self.assertFalse(d.motion_log)
        cfg=load_config(self.path);self.assertEqual(cfg['safe_pose']['type'],'custom')
        self.controller.reset(confirmed=True).result(2)
        self.assertEqual(self.controller.snapshot()['positions'],cfg['safe_pose']['targets_ticks'])
        self.assertLessEqual(d.motion_log[-1]['speed_ticks_s'],40)
    def test_stop_interrupts_inflight_reset_keeps_torque(self):
        d=self.connect();self.controller.move_axis('base',10).result(2)
        d.motion_duration_s=.5;future=self.controller.reset(confirmed=True)
        self.wait(lambda:not self.controller.snapshot()['stationary'])
        self.controller.stop().result(2);result=future.result(2)
        self.assertTrue(result['interrupted']);self.assertTrue(all(self.controller.snapshot()['torques']))
        self.assertTrue(self.controller.snapshot()['stationary'])
    def test_stop_cancels_queued_target_before_dispatch(self):
        d=self.connect();gate=threading.Event()
        blocker=self.controller.worker.submit(gate.wait,1)
        future=self.controller.move_axis('base',20)
        self.controller.stop().result(2);gate.set();blocker.result(2);future.result(2)
        self.assertFalse([m for m in d.motion_log if m['op']=='move_axis'])
    def test_each_injected_error_latches_and_no_automatic_reset_or_retry(self):
        # Each subcase is an isolated explicitly reconnected Mock session.
        for code in ('timeout','disconnect','servo_error','arrival_timeout','stale'):
            with self.subTest(code=code):
                d=self.connect();self.controller.inject_error(code)
                with self.assertRaises(Exception):self.controller.move_axis('base',5).result(2)
                if self.controller.stop_future:
                    try:self.controller.stop_future.result(2)
                    except Exception:pass
                self.assertIsNotNone(self.controller.failure)
                before=len(d.motion_log)
                with self.assertRaises(RuntimeError):self.controller.move_axis('base',0)
                self.assertEqual(len(d.motion_log),before)
                self.assertFalse([m for m in d.motion_log if m['op']=='home'])
                self.controller.disconnect().result(2)
                self.assertEqual(len([m for m in d.motion_log if m['op']=='stop']),1)
                if code in ('timeout','disconnect','stale'):
                    self.assertFalse([e for e in self.controller.events if e['kind']=='stopped' and e['at']>self.controller.events[-3]['at']])
    def test_stop_unverified_is_not_reported_as_stopped(self):
        self.connect();self.controller.inject_error('disconnect')
        with self.assertRaises(Exception):self.controller.move_axis('base',1).result(2)
        try:self.controller.stop_future.result(2)
        except Exception:pass
        self.assertFalse([e for e in self.controller.events if e['kind']=='stopped'])
    def test_snapshot_does_not_create_or_connect_driver(self):
        for _ in range(10):self.assertIsNone(self.controller.snapshot())
        self.assertFalse(self.drivers)
    def test_explicit_connect_can_follow_failed_connection_with_no_port_owner(self):
        original=self.controller.factory
        def failure(*args):raise OSError('COM3 unavailable')
        self.controller.factory=failure
        with self.assertRaises(OSError):self.controller.connect().result(2)
        self.assertIsNone(self.controller.driver)
        self.controller.factory=original
        self.controller.connect().result(2)
        self.assertEqual(self.controller.phase,'ready')
        self.assertFalse(self.controller.driver.motion_log)

if __name__=='__main__':unittest.main()
