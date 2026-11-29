"""Production client/service -> actual C++ firmware -> dynamic register bus."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch
from native_link import Emulator
APP=Path('D:/arms/outputs/robot_control/Arm-Studio-1.0');sys.path.insert(0,str(APP))
from backend.transport import FirmwareClient,DeviceError
from backend.control import ControlService
TARGET=[2044,2009,2087,2080,2562,2522]

class NativeTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.board=Emulator();self.client=FirmwareClient(self.board.link());self.client.handshake()
    def tearDown(self):self.client.close();self.board.close();self.guard.stop()
    def advance(self,ms):self.board.advance_ms=ms;return self.client.refresh()
    def test_normal_power_up_then_reopen_begin_and_manual_grant_never_rehomes(self):
        self.assertEqual(self.advance(15000)['startup_home_phase'],'complete')
        self.client.close()
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);shutil.copytree(APP/'profiles',root/'profiles')
            service=ControlService(root);service.client_factory=lambda *_:FirmwareClient(self.board.link())
            try:
                service.command('mode',{'mode':'hardware'})
                for _ in range(3):
                    result=service.command('begin',dict(workspace_clear=True,stop_ready=True,confirm_range=True))
                    sid=result['session_id']
                    self.assertEqual(result['startup_home']['target_writes'],1)
                    self.assertEqual(result['startup_home']['request_id'],0)
                    service.command('manual_range_enable',dict(session_id=sid,confirm_range=True,workspace_clear=True,stop_ready=True))
                    service.command('manual_range_disable',dict(session_id=sid))
                    service.command('end',dict(session_id=sid))
                self.assertEqual(service._snapshot['bus_writes'],3)
                self.assertNotIn(546,self.board.commands)
            finally:service.shutdown()
    def test_group_thresholds_pinned_on_new_build_and_deployed_build_compatible(self):
        from importlib.util import module_from_spec,spec_from_file_location
        from backend import startup_home
        import native_link
        value=self.advance(15000)
        for key,expected in startup_home.GROUP_POLICY.items():
            self.assertEqual(value['startup_diagnostic'][key],expected)
        for key in startup_home.GROUP_POLICY:
            altered=dict(value,startup_diagnostic=dict(value['startup_diagnostic'],**{key:0}))
            with self.assertRaisesRegex(ValueError,'group progress thresholds'):
                startup_home.metadata(altered)
        prev=Path(native_link.__file__).resolve().parents[1]/'health-snapshot-1.0.12/native_link.py'
        spec=spec_from_file_location('deployed_native_link',prev);module=module_from_spec(spec);spec.loader.exec_module(module)
        board=module.Emulator();client=FirmwareClient(board.link())
        try:
            self.assertEqual(client.handshake()['build'],startup_home.SNAPSHOT_FIRMWARE)
            board.advance_ms=15000
            self.assertEqual(client.refresh()['state'],'ready')
        finally:client.close();board.close()

    def test_field_fault_and_fresh_recovery_preserve_first_diagnostic(self):
        self.board.fields['field_failure']=True
        fault=self.advance(500)
        diag=fault['startup_diagnostic']
        self.assertIn(diag['axis_id'],[11,12,13,14,15,1])
        self.assertEqual(diag['failure_phase'],'moving_to_saved_pose')
        self.assertEqual(len(diag['best_ticks']),6);self.assertEqual(len(diag['start_ticks']),6)
        self.assertEqual(fault['startup_home_phase'],'fault')
        self.assertTrue(fault['startup_recovery_available'])
        self.assertFalse(fault['hold_initialized'])
        recovered=self.client.recover_manual_hold()
        self.assertTrue(recovered['hold_initialized'])
        self.assertEqual(recovered['startup_diagnostic'],diag)
        self.assertTrue(all(m['origin_ticks']==m['goal_ticks'] for m in recovered['servos']))
        self.assertEqual(recovered['startup_target_writes'],1)
        self.assertEqual(recovered['bus_writes'],fault['bus_writes']+1)
        self.assertEqual(self.board.commands.count(542),1)

    def test_full_goal_autonomous_completion_and_persistent_profile(self):
        value=self.advance(15000)
        self.assertEqual(value['reason'],'startup_home_verified')
        self.assertEqual(value['startup_target_writes'],1);self.assertEqual(value['startup_stop_writes'],0)
        self.assertEqual(value['bus_writes'],3)
        self.assertTrue(all(abs(s['position_ticks']-p)<=4 for s,p in zip(value['servos'],TARGET)))
        replacement=FirmwareClient(self.board.link());replacement.handshake()
        self.assertEqual(replacement.startup_home_status['profile']['positions'],TARGET);replacement.close()
        self.assertEqual(self.advance(3000)['bus_writes'],3)
    def test_stop_waits_for_stillness_without_repeating_goal(self):
        self.assertTrue(self.advance(2200)['startup_home_active'])
        value=self.client.cancel_startup_home()
        self.assertTrue(value['startup_stop_verified']);self.assertFalse(value['startup_home_active'])
        self.assertEqual(value['startup_target_writes'],1);self.assertEqual(value['startup_stop_writes'],1)
        writes=value['bus_writes'];self.assertEqual(self.advance(4000)['bus_writes'],writes)
        self.assertEqual(self.board.commands.count(545),1)
        from backend import startup_home
        board = startup_home.metadata(value)
        shown = startup_home.display_status('hardware',board,None,True)
        self.assertNotIn('此次故障', shown['message'])
    def test_stop_with_moving_feedback_remains_unverified(self):
        self.advance(2200);self.board.fields['moving_override']=1
        with self.assertRaises(DeviceError):self.client.cancel_startup_home()
        self.assertEqual(self.board.commands.count(545),1)
        self.assertEqual(self.advance(2000)['startup_stop_writes'],1)
    def test_lost_stop_reply_does_not_reissue_stop(self):
        self.advance(2200);self.board.drop_command=545
        with self.assertRaises(DeviceError):self.client.cancel_startup_home()
        value=self.advance(1000);self.assertTrue(value['startup_stop_verified'])
        self.assertEqual(self.board.commands.count(545),1)
    def test_stall_does_not_claim_arrival_or_retry(self):
        self.board.fields['frozen']=True;value=self.advance(7000)
        self.assertEqual(value['startup_home_failure'],'startup_no_progress')
        self.assertEqual(value['startup_target_writes'],1);self.assertLessEqual(value['startup_stop_writes'],1)
        self.assertEqual(self.advance(4000)['bus_writes'],value['bus_writes'])
    def test_voltage_cycle_rearms_but_uart_outage_does_not(self):
        self.advance(15000);self.board.fields['missing']=11;self.board.advance_ms=3000
        with self.assertRaises(DeviceError):self.client.refresh()
        self.board.fields['missing']=-1;value=self.advance(3000)
        self.assertEqual(value['startup_home_attempts'],1)
        self.board.fields['power_mv']=0;self.board.advance_ms=1500
        with self.assertRaises(DeviceError):self.client.refresh()
        self.board.fields['power_mv']=12000;value=self.advance(4000)
        self.assertEqual(value['startup_home_attempts'],2);self.assertEqual(value['state'],'ready')
    def test_production_service_stop_without_ownership(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);shutil.copytree(APP/'profiles',root/'profiles')
            service=ControlService(root);service.client_factory=lambda *_:FirmwareClient(self.board.link())
            service.command('mode',{'mode':'hardware'});self.board.advance_ms=2200
            value=service.command('stop',{})
            self.assertFalse(value['connected']);self.assertEqual(value['startup_home']['phase'],'stopped')
            self.assertTrue(value['startup_home']['stop_verified'])
            try:
                self.assertEqual(value['state'],'ready')
                before=self.board.commands.count(545)
                begun=service.command('begin',dict(owner='manual',workspace_clear=True,stop_ready=True,confirm_range=True))
                granted=service.command('manual_range_enable',dict(session_id=begun['session_id'],
                    confirm_range=True,workspace_clear=True,stop_ready=True))
                self.assertTrue(granted['manual_range']['enabled'])
                self.assertEqual(granted['startup_home']['target_writes'],1)
                self.assertEqual(granted['startup_home']['stop_writes'],1)
                self.assertEqual(self.board.commands.count(545),before)
                self.assertNotIn(542,self.board.commands)
            finally:service.shutdown()
    def test_pending_power_stop_requires_no_servo_sample(self):
        self.board.fields['power_mv']=0;self.board.advance_ms=1500
        self.client.handshake();self.assertIsNone(self.client.cancel_startup_home())
        self.board.fields['power_mv']=12000
        self.assertEqual(self.advance(4000)['startup_target_writes'],0)
    def test_pre_torque_cancel_allows_only_explicit_hold_takeover(self):
        self.board.advance_ms=200
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);shutil.copytree(APP/'profiles',root/'profiles')
            service=ControlService(root);service.client_factory=lambda *_:FirmwareClient(self.board.link())
            service.command('mode',{'mode':'hardware'})
            try:
                value=service.command('stop',{})
                self.assertEqual(value['state'],'released');self.assertFalse(value['torque_enabled'])
                self.assertEqual(value['startup_home']['target_writes'],0)
                with self.assertRaises(DeviceError):
                    service.command('begin',dict(owner='manual',workspace_clear=True,stop_ready=True,confirm_range=True))
                begun=service.command('begin',dict(owner='manual',workspace_clear=True,stop_ready=True,confirm_range=True,allow_hold=True))
                self.assertTrue(begun['torque_enabled']);self.assertEqual(begun['startup_home']['target_writes'],0)
            finally:service.shutdown()
    def test_manual_press_sends_one_full_endpoint_and_heartbeats_only_renew(self):
        self.advance(15000);current=self.client.manual_range_enable()
        before=current['bus_writes'];positions={m['id']:m['position_ticks'] for m in current['servos']}
        current=self.client.continuous_start(1,1,20,positions[12])
        self.assertEqual(current['bus_writes'],before+1)
        goals={m['id']:m['goal_ticks'] for m in current['servos']}
        self.assertGreater(goals[12]-positions[12],100)
        self.assertEqual(goals[12]+goals[13],positions[12]+positions[13])
        for _ in range(32):
            self.board.advance_ms=200;current=self.client.continuous_keepalive()
            self.assertEqual(current['bus_writes'],before+1);self.assertTrue(current['continuous_active'])
        stopped=self.client.continuous_stop();self.assertEqual(stopped['bus_writes'],before+2)
        self.assertEqual(self.advance(1000)['bus_writes'],before+2)
        self.assertEqual(self.board.commands.count(530),1);self.assertEqual(self.board.commands.count(532),1)

if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(NativeTests)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    (Path(__file__).parent/'native-integration.json').write_text(json.dumps(dict(passed=result.wasSuccessful(),
        tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),hardware_access=False),indent=2),encoding='utf-8')
    sys.exit(0 if result.wasSuccessful() else 1)
