"""Autonomous board status and stop integration; physical serial forbidden."""
from copy import deepcopy
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch
from backend.control import ControlService
from backend.transport import FirmwareClient, DeviceError
from test_manual_recovery import RecoveryLink

APP=Path(__file__).resolve().parents[1]
PROFILE=dict(valid=True, storage='immutable_app_flash', ids=[11,12,13,14,15,1],
    positions=[2044,2009,2087,2080,2562,2522], speed_ticks_s=80, acceleration_raw=5, command_policy="single_full_target",
    record_sha256='40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f',
    device_profile='8f22315e12d0d0786c645f5725acc77e2c7cb52af734808afddc6694b586f126')
class StartupLink(RecoveryLink):
    def __init__(self):
        super().__init__()
        self.value.update(state='moving', paused=False, reason='startup_home_tracking',startup_home=True,
            startup_home_policy='voltage_cycle_full_target-v1', startup_home_active=True,
            startup_home_phase='moving_to_saved_pose', startup_home_failure='none',startup_home_attempts=1,
            startup_power_mv=12000,startup_home_profile=deepcopy(PROFILE))
    def exchange(self,request,timeout):
        if request['T']==545:
            self.value.update(state='fault', paused=True,reason='startup_home_stopped',startup_home_active=False,startup_home_phase='stopped',startup_stop_verified=True)
            for motor in self.value['servos']:motor['goal_ticks']=motor['position_ticks']
        result=super().exchange(request,timeout)
        if request['T']==510:result.update(build='roarm-servo-console-0.3.9',homing=True)
        return result

class StartupHomeTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        shutil.copytree(APP/'profiles',self.root/'profiles')
        self.service=ControlService(self.root);self.link=StartupLink()
        self.service.client_factory=lambda *_:FirmwareClient(self.link)
        self.service.command('mode',{'mode':'hardware'})
    def tearDown(self):self.service.shutdown();self.temp.cleanup();self.guard.stop()
    def test_profile_status_and_stop_without_manual_session(self):
        result=self.service.command('stop',{})
        self.assertEqual([r['T'] for r in self.link.calls],[510,545])
        self.assertFalse(result['connected']);self.assertTrue(self.link.closed)
        self.assertEqual(result['startup_home']['phase'],'stopped')
        self.assertEqual(result['startup_home']['profile']['positions'],PROFILE['positions'])
    def test_one_shot_diagnostic_does_not_start_or_cancel_home(self):
        self.service.command('diagnose',{})
        status=self.service.status()['startup_home']
        self.assertTrue(status['active']);self.assertTrue(status['supported'])
        self.assertEqual([r['T'] for r in self.link.calls],[510,520]);self.assertTrue(self.link.closed)
    def test_old_firmware_does_not_pretend_to_support_or_receive_new_stop(self):
        self.link=RecoveryLink();self.service.command('stop',{})
        self.assertEqual([r['T'] for r in self.link.calls],[510]);self.assertTrue(self.link.closed)
        self.assertFalse(self.service.status()['startup_home']['supported'])
    def test_lost_stop_response_is_not_retried_or_reported_verified(self):
        self.link.raise_on=545
        with self.assertRaises(DeviceError):self.service.command('stop',{})
        self.assertEqual(sum(r['T']==545 for r in self.link.calls),1);self.assertTrue(self.link.closed)
        self.assertFalse(self.service.status()['torque_verified'])
    def test_config_device_mismatch_is_rejected_before_stop(self):
        self.link.value['startup_home_profile']['device_profile']='0'*64
        with self.assertRaises(DeviceError):self.service.command('stop',{})
        self.assertNotIn(545,[r['T'] for r in self.link.calls]);self.assertTrue(self.link.closed)
    def test_saved_reference_mismatch_is_visible(self):
        self.service.command('diagnose',{})
        self.service._initial_position={'positions':dict(zip(map(str,PROFILE['ids']),PROFILE['positions']))}
        self.assertTrue(self.service.status()['startup_home']['matches_reference'])
        self.service._initial_position['positions']['1']+=1
        self.assertFalse(self.service.status()['startup_home']['matches_reference'])
    def test_simulation_never_opens_serial_for_stop(self):
        self.service.command('mode',{'mode':'simulation'})
        self.service.command('stop',{})
        self.assertEqual(self.link.calls,[]);self.assertTrue(self.service.status()['startup_home']['simulated'])
    def test_power_cycle_home_can_be_stopped_with_old_manual_session_present(self):
        self.service._client=FirmwareClient(self.link)
        self.service._handshake(self.service._client)
        self.service._session_id='old-manual-session'
        self.link.calls.clear()
        result=self.service.command('stop',{})
        self.assertEqual([r['T'] for r in self.link.calls],[510,545])
        self.assertFalse(result['connected']);self.assertTrue(self.link.closed)
    def test_stop_during_unpowered_wait_does_not_need_complete_feedback(self):
        self.link.value.update(state='waiting_power',feedback_valid=False,servos=[],startup_home_phase='waiting_power',startup_home_active=False)
        result=self.service.command('stop',{})
        self.assertFalse(result['startup_home']['active']);self.assertTrue(self.link.closed)

if __name__=='__main__':unittest.main()
