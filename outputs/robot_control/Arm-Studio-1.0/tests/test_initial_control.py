"""Initial-position persistence and manual authorization tests without devices."""
from pathlib import Path
from copy import deepcopy
import json
import shutil
import tempfile
import unittest
from unittest.mock import patch

from backend.control import ControlService
from backend.transport import FirmwareClient, DeviceError
from backend.kinematics import AXES, IDS, TICK_DEG, to_ticks, from_ticks
from backend import initial_position
from test_initial_transport import WideLink

ROOT = Path(__file__).resolve().parents[1]


class InitialControlTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT/'profiles',self.root/'profiles')
        self.service = ControlService(self.root)
        self.service.client_factory = lambda *_: self.fail('Unexpected hardware access')
        self.session = self.service.command('begin',{})['session_id']

    def tearDown(self):
        self.service.shutdown()
        self.temp.cleanup()

    def test_explicit_wide_mode_and_save_actual(self):
        self.assertFalse(self.service.status()['manual_range']['enabled'])
        result = self.service.command('manual_range_enable',dict(session_id=self.session,confirm_range=True))
        self.assertTrue(result['manual_range']['enabled'])
        before = self.service._angles
        self.service.command('initial_save',dict(session_id=self.session,confirm_save=True,accept_actual=True))
        self.assertEqual(before,self.service._angles)
        saved = self.service.status()['initial_position']
        self.assertFalse(saved['target_matched'])
        self.assertTrue((self.root/'data/initial-position-simulation.json').exists())

    def hardware(self,orphan=False):
        self.service.command('end',dict(session_id=self.session))
        self.service.command('mode',dict(mode='hardware'))
        self.link=WideLink()
        self.link.value['manual_range_enabled']=orphan
        self.service.client_factory=lambda *_:FirmwareClient(self.link)
        self.session=self.service.command('begin',dict(workspace_clear=True,stop_ready=True))['session_id']
        self.service._sample_wait=lambda _:None

    def enable(self,**changes):
        return self.service.command('manual_range_enable',dict(session_id=self.session,confirm_range=True,
                                   workspace_clear=True,stop_ready=True,**changes))

    def save(self,accept=True):
        return self.service.command('initial_save',dict(session_id=self.session,confirm_save=True,accept_actual=accept))

    def test_new_controls_require_session_and_explicit_flags(self):
        for action,fields in [('manual_range_enable',{}),('initial_save',{}),('manual_range_enable',{'confirm_range':1}),
                              ('initial_save',{'confirm_save':True,'accept_actual':1})]:
            with self.assertRaises(ValueError):self.service.command(action,dict(session_id=self.session,**fields))
        for action in ('manual_range_enable','manual_range_disable','initial_save'):
            with self.assertRaises(ValueError):self.service.command(action,dict(session_id='wrong-session'))
        self.hardware()
        for flags in ({'workspace_clear':True},{'stop_ready':True},{}):
            with self.assertRaises(ValueError):
                self.service.command('manual_range_enable',dict(session_id=self.session,confirm_range=True,**flags))
        self.assertNotIn(540,[c['T'] for c in self.link.calls])

    def test_actual_shoulder_range_and_gripper_factory_display(self):
        self.hardware()
        state=self.enable()
        self.assertEqual(state['manual_range']['limits_deg']['shoulder'],[-90,88.9453125])
        self.assertEqual(state['manual_range']['limits_deg']['gripper'],[89.912109375,186.85546875])
        self.assertEqual(state['axes'][4]['angle_deg'],175.4297)
        self.assertEqual(state['axes'][4]['ticks'],3020)

    def test_wide_mode_blocks_discrete_and_automatic_actions(self):
        self.enable()
        with self.assertRaisesRegex(ValueError,'Unknown control action'):
            self.service.command('jog',dict(session_id=self.session,axis='base',delta_deg=1))
        for action in ('plan','execute'):
            with self.assertRaisesRegex(ValueError,'大范围'):
                self.service.command(action,dict(session_id=self.session,axis='base',delta_deg=1))

    def test_save_hardware_is_only_three_readonly_samples(self):
        self.hardware()
        self.enable()
        before=deepcopy(self.link.value)
        calls=len(self.link.calls)
        waits=[]
        self.service._sample_wait=lambda duration:waits.append(duration)
        result=self.save()
        self.assertEqual([c['T'] for c in self.link.calls[calls:]],[520,520,520])
        self.assertEqual(waits,[.1,.1])
        record=result['initial_position']
        self.assertEqual(record['positions'],{str(m['id']):m['position_ticks'] for m in before['servos']})
        self.assertEqual(record['angles']['gripper'],175.4296875)
        self.assertEqual(record['requested_angles'],{'shoulder':90,'elbow':90})
        self.assertFalse(record['target_matched'])
        self.assertEqual(self.link.value['bus_writes'],before['bus_writes'])
        for old,new in zip(before['servos'],self.link.value['servos']):
            for field in ('position_ticks','goal_ticks','origin_ticks','torque_enabled_raw'):
                self.assertEqual(old[field],new[field])
        encoded=(self.root/'data/initial-position-hardware.json').read_text(encoding='utf-8')
        for field in ('token','session','session_id','press_id','manual_range_enabled'):
            self.assertNotIn(field,encoded)

    def test_off_target_requires_separate_actual_pose_acceptance(self):
        self.hardware()
        with self.assertRaisesRegex(ValueError,'保存实际姿态'):self.save(accept=False)
        self.assertFalse((self.root/'data/initial-position-hardware.json').exists())
        self.assertEqual(self.link.value['servos'][1]['position_ticks'],2385)

    def test_target_match_uses_existing_angles_without_zero_changes(self):
        self.hardware()
        for motor in self.link.value['servos']:
            if motor['id'] in (12,13,14):
                position={12:3072,13:1024,14:2048}[motor['id']]
                motor.update(position_ticks=position,goal_ticks=position)
        before=[m['origin_ticks'] for m in self.link.value['servos']]
        record=self.save(accept=False)['initial_position']
        self.assertTrue(record['target_matched'])
        self.assertEqual(record['angles']['shoulder'],90)
        self.assertEqual(record['angles']['elbow'],90)
        self.assertEqual(before,[m['origin_ticks'] for m in self.link.value['servos']])

    def test_save_rejects_unhealthy_stale_moving_and_changing_samples(self):
        self.hardware()
        original=deepcopy(self.link.value)
        for kind in ('fault','paused','torque','moving','speed','stale','same_sample','goal_error','bus_writes','drift','goal_changed'):
            self.link.value=deepcopy(original)
            count=0
            def alter(request,reply):
                nonlocal count
                if request['T']!=520:return
                count+=1
                motor=reply['servos'][0]
                if kind=='fault':reply['state']='fault'
                elif kind=='paused':reply['paused']=True
                elif kind=='torque':motor['torque_enabled_raw']=0
                elif kind=='moving':motor['moving_raw']=1
                elif kind=='speed':motor['speed_steps_s']=3
                elif kind=='stale':motor['sample_ms']=reply['sample_ms']-101
                elif kind=='same_sample':
                    reply['sample_ms']=1000
                    for item in reply['servos']:item['sample_ms']=1000
                elif kind=='goal_error':motor['goal_ticks']+=5
                elif kind=='bus_writes':reply['bus_writes']+=count
                elif kind=='drift':motor['position_ticks']+=(-1,0,2)[count-1]
                elif kind=='goal_changed':motor['goal_ticks']+=count
            self.link.rewrite=alter
            with self.subTest(kind=kind):
                with self.assertRaises(DeviceError):self.save()
                self.assertFalse((self.root/'data/initial-position-hardware.json').exists())
        self.link.rewrite=None

    def test_stop_during_save_prevents_persistence_without_writes(self):
        self.hardware()
        calls=len(self.link.calls)
        self.service._sample_wait=lambda _:self.service.command('stop',{})
        with self.assertRaisesRegex(ValueError,'cancelled'):self.save()
        self.assertFalse((self.root/'data/initial-position-hardware.json').exists())
        self.assertTrue(all(c['T']==520 for c in self.link.calls[calls:]))

    def test_end_during_last_sample_cancels_save(self):
        self.hardware()
        count=0
        def end(request,reply):
            nonlocal count
            if request['T']==520:
                count+=1
                if count==3:self.service.request_end(dict(session_id=self.session))
        self.link.rewrite=end
        with self.assertRaisesRegex(ValueError,'cancelled'):self.save()
        self.assertFalse((self.root/'data/initial-position-hardware.json').exists())
        self.link.rewrite=None

    def test_stop_after_temp_write_preserves_old_record(self):
        self.hardware()
        self.save()
        path=self.root/'data/initial-position-hardware.json'
        before=path.read_bytes()
        original=initial_position.prepare_record
        def stop(root,record):
            result=original(root,record)
            self.service.command('stop',{})
            return result
        with patch('backend.initial_position.prepare_record',side_effect=stop):
            with self.assertRaisesRegex(ValueError,'cancelled'):self.save()
        self.assertEqual(path.read_bytes(),before)
        self.assertEqual(list(path.parent.glob('*.tmp')),[])

    def test_replace_and_flush_failures_keep_previous_record(self):
        self.hardware()
        self.save()
        path=self.root/'data/initial-position-hardware.json'
        before=path.read_bytes()
        previous=self.service.status()['initial_position']
        for operation in ('os.replace','os.fsync'):
            with patch('backend.initial_position.'+operation,side_effect=OSError('Injected atomic save failure')):
                with self.assertRaises(OSError):self.save()
            self.assertEqual(path.read_bytes(),before)
            self.assertEqual(self.service.status()['initial_position'],previous)
            self.assertEqual(list(path.parent.glob('*.tmp')),[])

    def test_restart_loads_reference_only_without_authorization(self):
        self.enable()
        record=self.save()['initial_position']
        restarted=ControlService(self.root)
        restarted.client_factory=lambda *_:self.fail('Restart opened hardware')
        state=restarted.status()
        self.assertEqual(state['initial_position'],record)
        self.assertFalse(state['manual_range']['enabled'])
        self.assertFalse(state['connected'])
        self.assertIsNone(restarted._simulation_origins)
        self.assertIsNone(restarted._client)
        self.assertEqual(state['continuous']['reason'],'idle')
        restarted.shutdown()

    def test_mode_records_are_separate_and_never_move_to_saved_values(self):
        simulated=self.save()['initial_position']
        self.hardware()
        self.assertIsNone(self.service.status()['initial_position'])
        hardware=self.save()['initial_position']
        self.service.command('end',dict(session_id=self.session))
        state=self.service.command('mode',dict(mode='simulation'))
        self.assertEqual(state['initial_position'],simulated)
        state=self.service.command('mode',dict(mode='hardware'))
        self.assertEqual(state['initial_position'],hardware)
        self.assertEqual(state['servo_feedback'],[])
        self.assertFalse(state['manual_range']['enabled'])

    def test_corrupt_or_incompatible_saved_records_are_ignored_with_message(self):
        record=self.save()['initial_position']
        path=self.root/'data/initial-position-simulation.json'
        variants=['not json']
        for field,value in [('schema',True),('angle_convention','old-raw'),('mode','hardware'),
                            ('device_profile','other-device'),('saved_at','yesterday'),('firmware','unknown'),
                            ('positions',{'11':2048}),('angles',{'base':0}),('target_matched',True),('session_id','must-not-load')]:
            changed=deepcopy(record)
            changed[field]=value
            variants.append(json.dumps(changed))
        for value in variants:
            path.write_text(value,encoding='utf-8')
            restarted=ControlService(self.root)
            self.assertIsNone(restarted.status()['initial_position'])
            self.assertIn('忽略',restarted.status()['initial_position_message'])
            restarted.shutdown()

    def test_orphan_board_grant_is_visible_but_not_adopted(self):
        self.hardware(orphan=True)
        state=self.service.status()
        self.assertTrue(state['manual_range']['firmware_enabled'])
        self.assertFalse(state['manual_range']['enabled'])
        self.assertFalse(state['motion_ready'])
        with self.assertRaises(ValueError):
            self.service.command('jog_start',dict(session_id=self.session,press_id='orphan-test',axis='base',direction=1,speed_deg_s=40*TICK_DEG))
        self.assertNotIn(530,[c['T'] for c in self.link.calls])
        self.assertTrue(self.enable()['manual_range']['enabled'])

    def test_cancellation_before_or_after_grant_never_adopts_it(self):
        self.hardware()
        for command in (520,540):
            def cancel(request,reply):
                if request['T']==command:self.service.command('stop',{})
            self.link.rewrite=cancel
            with self.assertRaises((ValueError,DeviceError)):self.enable()
            self.assertFalse(self.service.status()['manual_range']['enabled'])
        self.link.rewrite=None

    def test_pending_press_blocks_enable_disable_and_save(self):
        self.enable()
        pending=[]
        self.service._launch_continuous=lambda press:pending.append(press)
        self.service.command('jog_start',dict(session_id=self.session,press_id='pending-test',axis='base',direction=1,speed_deg_s=40*TICK_DEG))
        try:
            for action in ('manual_range_enable','manual_range_disable','initial_save'):
                with self.assertRaises(ValueError):
                    self.service.command(action,dict(session_id=self.session,confirm_range=True,confirm_save=True,accept_actual=True))
        finally:
            self.service.command('stop',{})
            self.service._run_continuous(pending.pop())

    def test_stale_queued_grant_and_save_cannot_follow_stop_or_new_press(self):
        epoch=self.service.capture_epoch()
        self.service.command('stop',{})
        for action in ('manual_range_enable','initial_save'):
            with self.assertRaisesRegex(ValueError,'cancelled'):
                self.service.command(action,dict(session_id=self.session,confirm_range=True,confirm_save=True,accept_actual=True),expected_epoch=epoch)
        self.assertFalse(self.service.status()['manual_range']['enabled'])

    def test_session_end_disables_board_grant_and_closes_even_if_ack_lost(self):
        self.hardware()
        self.enable()
        self.link.raise_on=541
        result=self.service.command('end',dict(session_id=self.session))
        self.assertFalse(result['end_verified'])
        self.assertTrue(self.link.closed)
        self.assertFalse(result['manual_range']['enabled'])
        self.assertEqual(sum(c['T']==541 for c in self.link.calls),1)

    def test_successful_end_disables_without_rehold_or_return(self):
        self.hardware()
        self.enable()
        before=[m['origin_ticks'] for m in self.link.value['servos']]
        result=self.service.command('end',dict(session_id=self.session))
        self.assertTrue(result['end_verified'])
        self.assertFalse(self.link.value['manual_range_enabled'])
        self.assertEqual(before,[m['origin_ticks'] for m in self.link.value['servos']])
        self.assertFalse(any(c['T'] in (521,522,529,530) for c in self.link.calls))

    def test_worker_reports_normal_boundary_when_heartbeat_arrives_after_stop(self):
        self.hardware()
        self.enable()
        pending=[]
        self.service._launch_continuous=lambda press:pending.append(press)
        clock=[10.0]
        self.service._clock=lambda:clock[0]
        self.service._wait_continuous=lambda press,duration:clock.__setitem__(0,clock[0]+.1)
        def boundary(request,reply):
            if request['T']==531:
                reply.update(ok=False,error='continuous_not_active',state='ready',paused=False,
                             continuous_active=False,continuous_axis=-1,continuous_direction=0,
                             continuous_reason='continuous_boundary')
                reply['servos'][0].update(position_ticks=0,goal_ticks=0)
                self.link.value.update(state='ready',paused=False,continuous_active=False,continuous_axis=-1,
                                       continuous_direction=0,continuous_reason='continuous_boundary')
                self.link.value['servos'][0].update(position_ticks=0,goal_ticks=0)
        self.link.rewrite=boundary
        self.service.command('jog_start',dict(session_id=self.session,press_id='boundary-worker',axis='base',direction=1,speed_deg_s=100*TICK_DEG))
        self.service._run_continuous(pending.pop())
        result=self.service.status()
        self.assertEqual(result['continuous']['reason'],'continuous_boundary')
        self.assertEqual(result['state'],'ready')
        self.assertFalse(result['busy'])
        self.assertNotIn(532,[c['T'] for c in self.link.calls])
        self.link.value.update(continuous_active=False,continuous_axis=-1,continuous_direction=0,state='ready')
        self.link.rewrite=None

    def test_out_of_range_readback_stays_visible_without_relabeling(self):
        self.hardware()
        self.link.value['servos'][-1].update(position_ticks=1707,goal_ticks=1707)
        result=self.service.command('refresh',dict(session_id=self.session))
        self.assertEqual(result['axes'][4]['ticks'],1707)
        self.assertEqual(result['axes'][4]['angle_deg'],round(from_ticks(4,1707),4))
        with self.assertRaises(DeviceError):self.enable()

    def run_simulated_hold(self,axis,direction=1,seconds=1.2):
        clock=[10.0]
        self.service._clock=lambda:clock[0]
        pending=[]
        self.service._launch_continuous=lambda press:pending.append(press)
        payload=dict(session_id=self.session,press_id='sim-'+axis+str(len(self.service._used_presses)),axis=axis,
                     direction=direction,speed_deg_s=100*TICK_DEG)
        def advance(press,duration):
            clock[0]+=.025
            self.service.command('jog_keepalive' if clock[0]<10+seconds else 'jog_stop',payload)
        self.service._wait_continuous=advance
        self.service.command('jog_start',payload)
        self.service._run_continuous(pending.pop())

    def test_simulation_all_five_axes_exceed_64_ticks_and_release_preserves_origin(self):
        self.enable()
        origins=self.service._simulation_origins
        for axis in AXES:
            index=AXES.index(axis)
            before=to_ticks(index,self.service._angles[index])
            self.run_simulated_hold(axis)
            self.assertGreater(abs(to_ticks(index,self.service._angles[index])-before),64)
            self.assertEqual(self.service.status()['continuous']['reason'],'released')
            self.assertEqual(self.service._simulation_origins,origins)
            self.assertTrue(self.service.status()['torque_enabled'])
        result=self.service.command('manual_range_disable',dict(session_id=self.session))
        self.assertFalse(result['motion_ready'])
        self.assertFalse(result['narrow_motion_available'])
        with self.assertRaisesRegex(ValueError,'Unknown control action'):
            self.service.command('jog',dict(session_id=self.session,axis='base',delta_deg=1))
        for action in ('plan','execute'):
            with self.assertRaisesRegex(ValueError,'原保持范围'):
                self.service.command(action,dict(session_id=self.session,axis='base',delta_deg=1))

    def test_saving_rejects_ready_snapshot_with_external_home_active(self):
        self.hardware()
        self.link.value['home_active']=True
        with self.assertRaisesRegex((ValueError,DeviceError),'idle'):self.save()

    def test_simulation_clips_shoulder_pair_and_gripper_at_factory_endpoints(self):
        self.service._simulation_pair_sum=4084
        angles=list(self.service._angles)
        angles[1]=from_ticks(1,3050)
        angles[4]=from_ticks(4,3140)
        self.service._angles=tuple(angles)
        self.enable()
        self.run_simulated_hold('shoulder')
        self.assertEqual(to_ticks(1,self.service._angles[1]),3061)
        self.assertEqual(self.service._simulation_snapshot()['servos'][2]['position_ticks'],1023)
        self.run_simulated_hold('gripper')
        self.assertEqual(to_ticks(4,self.service._angles[4]),3150)
        angles=list(self.service._angles)
        angles[4]=from_ticks(4,2050)
        self.service._angles=tuple(angles)
        self.run_simulated_hold('gripper',-1)
        self.assertEqual(to_ticks(4,self.service._angles[4]),2047)


if __name__ == '__main__':
    unittest.main()
