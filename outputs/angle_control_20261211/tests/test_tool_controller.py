"""Tool requests exercise real orchestration and mock feedback, never devices."""
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app.controller import AngleController
from app.mock_driver import MockDriver
from app.model import HOME_TICKS, default_config, save_config


class ToolControllerTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.path = Path(self.directory.name) / 'arm.json'
        save_config(self.path, default_config())
        self.driver = MockDriver(motion_duration_s=.08)
        self.controller = AngleController(self.path, driver_factory=lambda *_: self.driver,
                                          log_directory=self.directory.name)
        self.controller.connect().result(2)

    def tearDown(self):
        if self.controller.driver:
            self.controller.disconnect().result(4)
        self.controller.shutdown()
        self.directory.cleanup()

    def test_positive_t_opens_without_spatial_joint_motion(self):
        before = self.controller.snapshot()['positions']
        self.controller.move_gripper_tool(3).result(3)
        after = self.controller.snapshot()['positions']
        self.assertLess(after[5], before[5])
        self.assertEqual(after[:5], before[:5])
        self.controller.move_gripper_tool(-3).result(3)
        self.assertEqual(self.controller.snapshot()['positions'], before)

    def test_invalid_t_rejected_without_dispatch(self):
        for delta in (1000, True, float('nan'), float('inf'), 0, .000001):
            with self.subTest(delta=delta), self.assertRaises(ValueError):
                self.controller.move_gripper_tool(delta)
        self.assertFalse(self.driver.motion_log)

    def test_xyz_hardware_gate_precedes_planning_or_dispatch(self):
        self.controller.mode = 'hardware'
        with self.assertRaisesRegex(ValueError, 'encoder_mapping_unverified'):
            self.controller.move_tool([1, 0, 0])
        self.assertFalse(self.driver.motion_log)
        self.assertFalse(self.controller.tool_info()['enabled'])

    def test_stale_feedback_rejected_without_dispatch(self):
        self.driver._feedback_valid = False
        with self.assertRaisesRegex(ValueError, 'feedback'):
            self.controller.move_gripper_tool(2)
        self.assertFalse(self.driver.motion_log)
        self.driver._feedback_valid = True

    def test_hardware_t_refreshes_idle_cache_on_worker_before_motion(self):
        self.controller.mode='hardware'
        snapshot=self.driver.snapshot
        self.driver.snapshot=lambda:dict(snapshot(),feedback_age_ms=300)
        calls=[]
        def fresh(**kwargs):
            calls.append('fresh')
            with self.driver._lock:
                self.driver._positions[5]+=2
            return dict(snapshot(),feedback_age_ms=0)
        self.driver.read_tool_feedback=fresh
        self.controller.move_gripper_tool(3).result(2)
        self.assertEqual(calls,['fresh'])
        self.assertEqual(self.driver.snapshot()['positions'][5],2516-round(3*4096/360))
        self.assertEqual(self.driver.snapshot()['positions'][:5],list(HOME_TICKS[:5]))

    def test_invalid_xyz_rejected_before_any_motion(self):
        for delta in ([10000, 0, 0], [float('nan'), 0, 0], [True, 0, 0]):
            with self.subTest(delta=delta), self.assertRaises(ValueError):
                self.controller.move_tool(delta)
        self.assertFalse(self.driver.motion_log)

    def test_release_cancels_queued_press_before_target_write(self):
        gate = threading.Event()
        blocker = self.controller.worker.submit(gate.wait, 2)
        try:
            future = self.controller.tool_press('T', 1)
            stop = self.controller.tool_release()
            stop.result(2)
        finally:
            gate.set()
        blocker.result(2)
        future.result(2)
        self.assertEqual([r['op'] for r in self.driver.motion_log], ['stop'])
        self.assertEqual(self.controller.snapshot()['positions'], list(HOME_TICKS))

    def test_stop_during_tool_trajectory_prevents_later_targets(self):
        future = self.controller.tool_press('X', 1)
        deadline = time.monotonic() + 2
        while not self.driver.motion_log and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertTrue(self.driver.motion_log)
        self.controller.tool_release().result(2)
        future.result(2)
        count = len(self.driver.motion_log)
        time.sleep(.05)
        self.assertEqual(len(self.driver.motion_log), count)
        self.assertTrue(self.controller.snapshot()['torque_on'])
        self.assertFalse(any(row['op'] == 'home' for row in self.driver.motion_log))

    def test_preview_has_no_motion_side_effect(self):
        plan = self.controller.preview_tool([5, 0, 0])
        self.assertEqual(plan['start_ticks'], list(HOME_TICKS))
        self.assertFalse(self.driver.motion_log)
        self.assertEqual(self.controller.phase, 'ready')

    def test_changed_start_between_plan_and_dispatch_is_rejected(self):
        gate = threading.Event()
        blocker = self.controller.worker.submit(gate.wait, 2)
        future = self.controller.move_tool([5, 0, 0])
        with self.driver._lock:
            self.driver._positions[0] += 5
        gate.set(); blocker.result(2)
        with self.assertRaisesRegex(ValueError, 'start_pose_changed'):
            future.result(2)
        if self.controller.stop_future:
            self.controller.stop_future.result(2)
        self.assertFalse(any(row['op'] != 'stop' for row in self.driver.motion_log))

    def test_continuous_xyz_hold_has_one_active_motion_until_release(self):
        future = self.controller.tool_press('Y', 1, speed_deg_s=200*360/4096)
        deadline = time.monotonic() + 2
        observed = []
        while len(set(observed)) < 5 and time.monotonic() < deadline:
            observed.append(tuple(self.controller.snapshot()['positions']))
            time.sleep(.025)
        self.assertGreaterEqual(len(set(observed)), 5)
        self.assertFalse(future.done())
        self.assertFalse(self.controller.snapshot()['stationary'])
        snapshot = self.controller.snapshot()
        for axis,index in (('base',0),('shoulder',1),('elbow',3),('wrist',4),('gripper',5)):
            expected = (snapshot['targets'][index]-HOME_TICKS[index])*360/4096
            self.assertAlmostEqual(snapshot['target_angles_deg'][axis],expected)
        self.assertEqual([row['op'] for row in self.driver.motion_log], ['tool_stream'])
        self.controller.tool_release().result(2);future.result(2)
        self.assertEqual([row['op'] for row in self.driver.motion_log], ['tool_stream', 'stop'])

    def test_geometry_rejection_during_hold_freezes_and_stops_without_retry(self):
        from unittest.mock import patch
        model = self.controller._tool_model()
        original = model.plan
        count = 0
        def reject_second(*args, **kwargs):
            nonlocal count
            count += 1
            if count > 1:
                raise ValueError('unreachable: synthetic boundary')
            return original(*args, **kwargs)
        model.plan = reject_second
        with patch.object(self.controller, '_tool_model', return_value=model):
            future=self.controller.tool_press('X',1,speed_deg_s=200*360/4096)
        with self.assertRaisesRegex(ValueError, 'unreachable'):
            future.result(3)
        self.controller.stop_future.result(2)
        self.assertEqual(count,2)
        self.assertTrue(self.controller.snapshot()['stationary'])
        self.assertTrue(self.controller.snapshot()['torque_on'])
        self.assertEqual([row['op'] for row in self.driver.motion_log], ['tool_stream','stop'])
        self.assertEqual(self.controller.phase,'fault')

    def test_release_during_replanning_keeps_cancellation_not_boundary_fault(self):
        from unittest.mock import patch
        model=self.controller._tool_model();original=model.plan
        entered=threading.Event();resume=threading.Event();count=0
        def blocked_boundary(*args,**kwargs):
            nonlocal count
            count+=1
            if count>1:
                entered.set();resume.wait(2)
                raise ValueError('unreachable: no longer active')
            return original(*args,**kwargs)
        model.plan=blocked_boundary
        with patch.object(self.controller,'_tool_model',return_value=model):
            future=self.controller.tool_press('X',1,speed_deg_s=200*360/4096)
        try:
            self.assertTrue(entered.wait(2))
            self.controller.tool_release().result(2)
        finally:
            resume.set()
        self.assertEqual(future.result(2)['status'],'interrupted')
        self.assertIsNone(self.controller.failure)


if __name__ == '__main__':
    unittest.main()
