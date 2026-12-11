"""Offline angle/pose control tests; no serial device is opened."""
from copy import deepcopy
import json
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from backend.control import ControlService
from backend.kinematics import IDS, from_ticks

ROOT = Path(__file__).resolve().parents[1]


class AngleControlTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT / 'profiles', self.root / 'profiles')
        self.service = ControlService(self.root)
        self.service.client_factory = lambda *_: self.fail('Unexpected serial access')
        self.sid = self.service.command('begin', {})['session_id']

    def tearDown(self):
        self.service.shutdown()
        self.temp.cleanup()

    def move(self, targets, **extra):
        return self.service.command('angle_move', dict(session_id=self.sid,
            targets=targets, unit='ticks', speed_ticks_s=100, acceleration_raw=5, **extra))

    def positions(self):
        return {str(m['id']): m['position_ticks'] for m in self.service._simulation_snapshot()['servos']}

    def save(self, positions=None):
        payload = dict(session_id=self.sid, confirm_save=True)
        if positions is not None:
            payload['positions'] = positions
        return self.service.command('safe_pose_save', payload)

    def reset(self, **extra):
        record=self.service.status()['angle_control']['safe_pose']
        payload=dict(session_id=self.sid,confirm_reset=True,workspace_clear=True,stop_ready=True,
                     expected_positions=deepcopy(record['positions']) if record else None)
        payload.update(extra)
        return self.service.command('safe_reset', payload)

    def test_status_has_all_axes_and_no_invented_home(self):
        status = self.service.status()['angle_control']
        self.assertTrue(status['supported'])
        self.assertEqual([v['key'] for v in status['axes']], ['base','shoulder','elbow','wrist','gripper'])
        self.assertIsNone(status['safe_pose'])

    def test_single_axis_and_degrees_use_existing_mapping(self):
        before = self.positions()
        self.move({'base': int(before['11']) + 2})
        self.assertEqual(self.positions()['11'], int(before['11']) + 2)
        target = int(before['14']) + 1
        self.service.command('angle_move', dict(session_id=self.sid,
            targets={'elbow':from_ticks(2,target)}, unit='degrees', speed_ticks_s=100, acceleration_raw=5))
        self.assertEqual(self.positions()['14'], target)

    def test_multiaxis_and_shoulder_preserve_existing_pair_sum(self):
        self.service._simulation_pair_sum = 4100
        before = self.positions()
        result = self.move({'base':before['11']+2, 'shoulder':before['12']+2, 'wrist':before['15']-2})
        after = self.positions()
        self.assertEqual(after['12']+after['13'],4100)
        self.assertEqual(after['13'],before['13']-2)
        self.assertEqual(result['angle_control']['axes'][0]['target_ticks'],after['11'])

    def test_limits_and_invalid_payloads_rejected_before_motion(self):
        before = self.positions()
        for targets in ({'base':4096},{'gripper':2000},{'shoulder':948}, {'bogus':3}, {'base':True}, {}, {'base':1.2}):
            with self.subTest(targets=targets), self.assertRaises(ValueError):
                self.move(targets)
        self.assertEqual(self.positions(),before)
        self.assertIsNone(self.service.status()['angle_control']['fault'])

    def test_speed_and_acceleration_validated(self):
        for field,value in [('speed_ticks_s',19),('speed_ticks_s',101),('acceleration_raw',0),('acceleration_raw',11),('acceleration_raw',True)]:
            payload = dict(session_id=self.sid,targets={'base':2048},unit='ticks',speed_ticks_s=100,acceleration_raw=5)
            payload[field] = value
            with self.subTest(field=field,value=value), self.assertRaises(ValueError):
                self.service.command('angle_move',payload)

    def test_save_explicit_six_targets_and_restart_load(self):
        values = self.positions()
        values['12'],values['13'] = 2040,2049
        self.save(values)
        path = self.root/'data/safe-pose-simulation.json'
        self.assertTrue(path.is_file())
        self.assertEqual(self.service.status()['angle_control']['safe_pose']['positions'],values)
        other=ControlService(self.root)
        try:
            self.assertEqual(other.status()['angle_control']['safe_pose']['positions'],values)
            self.assertIsNone(other.status()['session_id'])
        finally:
            other.shutdown()

    def test_save_requires_confirmation_and_complete_six_targets(self):
        for payload in (dict(session_id=self.sid), dict(session_id=self.sid,confirm_save=True,positions={'11':2048})):
            with self.assertRaises(ValueError):
                self.service.command('safe_pose_save',payload)
        self.assertFalse((self.root/'data/safe-pose-simulation.json').exists())

    def test_reset_requires_all_confirmations_and_saved_pose(self):
        with self.assertRaises(ValueError):
            self.reset()
        self.save()
        for field in ('confirm_reset','workspace_clear','stop_ready'):
            payload=dict(session_id=self.sid,confirm_reset=True,workspace_clear=True,stop_ready=True,
                         expected_positions=self.positions())
            payload[field]=False
            with self.subTest(field=field),self.assertRaises(ValueError):
                self.service.command('safe_reset',payload)

    def test_reset_returns_saved_six_independent_targets(self):
        self.service._simulation_pair_sum=4100
        saved=self.positions()
        self.save()
        self.move({'shoulder':saved['12']+2,'base':saved['11']+2})
        self.reset()
        self.assertEqual(self.positions(),saved)
        for field,value in [('speed_ticks_s',81),('acceleration_raw',6)]:
            with self.assertRaises(ValueError):
                self.reset(**{field:value})

    def test_stop_interrupts_motion_without_torque_release(self):
        errors=[]
        start=self.positions()['11']
        worker=threading.Thread(target=lambda:self._capture(errors,lambda:self.move({'base':start+300})))
        worker.start()
        deadline=time.monotonic()+2
        while self.service.status()['state']!='moving' and time.monotonic()<deadline:
            time.sleep(.005)
        self.service.command('stop',{})
        worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertTrue(errors)
        self.assertLess(self.positions()['11'],start+300)
        self.assertTrue(self.service.status()['torque_enabled'])
        self.assertIsNone(self.service.status()['angle_control']['fault'])

    def _capture(self, errors, function):
        try:
            function()
        except Exception as exc:
            errors.append(exc)

    def test_stale_queued_target_never_moves(self):
        epoch=self.service.capture_epoch()
        self.service.command('stop',{})
        before=self.positions()
        with self.assertRaises(ValueError):
            self.service.command('angle_move',dict(session_id=self.sid,targets={'base':2050},unit='ticks'),expected_epoch=epoch)
        self.assertEqual(self.positions(),before)

    def test_mock_motion_failure_latches_and_no_retry(self):
        calls=[]
        def failed(*args):
            calls.append(args)
            raise TimeoutError('mock feedback timeout')
        self.service._simulate_pose=failed
        with self.assertRaises(TimeoutError):
            self.move({'base':2049})
        self.assertIn('mock feedback timeout',self.service.status()['angle_control']['fault'])
        with self.assertRaises(ValueError):
            self.move({'base':2050})
        self.assertEqual(len(calls),1)

    def test_hardware_unsupported_pose_rejected_before_writes(self):
        self.service.command('end',{'session_id':self.sid})
        self.service.command('mode',{'mode':'hardware'})
        self.service._session_id=self.sid
        self.service._client=type('OldClient',(),{'pose_control_supported':False,'close':lambda s:None})()
        with self.assertRaisesRegex(ValueError,'固件'):
            self.move({'base':2048})
        self.service._client=None

    def test_saved_pose_has_mode_and_device_identity(self):
        self.save()
        path=self.root/'data/safe-pose-simulation.json'
        saved=json.loads(path.read_text(encoding='utf-8'))
        saved['device_profile']='other'
        path.write_text(json.dumps(saved),encoding='utf-8')
        other=ControlService(self.root)
        try:
            self.assertIsNone(other.status()['angle_control']['safe_pose'])
        finally:
            other.shutdown()

    def test_feedback_failure_latches_without_sending_a_target(self):
        self.service.command('end',{'session_id':self.sid})
        self.service.command('mode',{'mode':'hardware'})
        self.service._session_id=self.sid
        calls=[]
        class DisconnectedClient:
            pose_control_supported=True
            def refresh(self):
                calls.append('refresh')
                raise TimeoutError('feedback disconnected')
            def move_pose(self,*args):
                calls.append('move')
            def close(self):
                pass
        self.service._client=DisconnectedClient()
        with self.assertRaises(TimeoutError):
            self.move({'base':2048})
        with self.assertRaisesRegex(ValueError,'feedback disconnected'):
            self.move({'base':2049})
        self.assertEqual(calls,['refresh'])
        self.assertFalse(self.service.status()['torque_verified'])
        self.service._client=None

    def test_non_object_safe_pose_json_is_ignored_without_startup_crash(self):
        path=self.root/'data/safe-pose-simulation.json'
        path.parent.mkdir(exist_ok=True)
        for value in ([],None,17,'invalid'):
            with self.subTest(value=value):
                path.write_text(json.dumps(value),encoding='utf-8')
                other=ControlService(self.root)
                try:
                    self.assertIsNone(other.status()['angle_control']['safe_pose'])
                finally:
                    other.shutdown()

    def test_latched_angle_fault_blocks_all_movement_and_pose_save_entries(self):
        self.service._angle_fault='test fault latched'
        self.service._state='ready'  # A later read must not clear the local fault.
        self.assertFalse(self.service.status()['motion_ready'])
        dispatched=[]
        for action,method in (('plan','_plan'),('execute','_execute'),('angle_move','_angle_move'),
                              ('safe_reset','_safe_reset'),('saved_home','_saved_home'),
                              ('safe_pose_save','_safe_pose_save'),('initial_save','_initial_save'),
                              ('manual_range_enable','_manual_enable')):
            setattr(self.service,method,lambda payload:dispatched.append(payload))
            with self.subTest(action=action),self.assertRaisesRegex(ValueError,'test fault latched'):
                self.service.command(action,{'session_id':self.sid})
        self.assertEqual(dispatched,[])
        with self.assertRaisesRegex(ValueError,'test fault latched'):
            self.service.command('jog_start',dict(session_id=self.sid,press_id='new-after-fault',
                axis='base',direction=1,speed_deg_s=5))
        # Stopping and ending remain available; only a new explicit session clears it.
        self.service.command('stop',{})
        self.assertEqual(self.service._angle_fault,'test fault latched')
        self.service.command('end',{'session_id':self.sid})
        self.assertEqual(self.service._angle_fault,'test fault latched')
        self.service.command('mode',{'mode':'simulation'})
        self.assertEqual(self.service._angle_fault,'test fault latched')
        self.service.command('begin',{})
        self.assertIsNone(self.service._angle_fault)

    def test_reset_requires_exact_confirmed_six_target_binding(self):
        self.save()
        before=self.positions()
        for expected in (None,{},dict(before,**{'11':before['11']+1}),dict(before,**{'11':float(before['11'])})):
            with self.subTest(expected=expected),self.assertRaisesRegex(ValueError,'confirmed'):
                self.reset(expected_positions=expected)
        self.assertEqual(self.positions(),before)

    def test_reset_rejects_pose_changed_after_confirmation(self):
        self.save()
        confirmed=deepcopy(self.service.status()['angle_control']['safe_pose']['positions'])
        revised=dict(confirmed,**{'11':confirmed['11']+1})
        self.save(revised)
        before=self.positions()
        with self.assertRaisesRegex(ValueError,'confirmed'):
            self.reset(expected_positions=confirmed)
        self.assertEqual(self.positions(),before)


if __name__=='__main__':
    unittest.main()

