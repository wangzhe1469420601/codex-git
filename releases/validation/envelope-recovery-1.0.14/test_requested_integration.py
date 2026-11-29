"""Explicit saved-home service execution, stop and ambiguous acknowledgement."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from native_link import Emulator
APP=Path('D:/arms/outputs/robot_control/Arm-Studio-1.0');sys.path.insert(0,str(APP))
from backend.control import ControlService
from backend.transport import FirmwareClient,DeviceError

class RequestedTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.board=Emulator();self.board.fields['observed_start']=True
        client=FirmwareClient(self.board.link());client.handshake();self.board.advance_ms=1150;client.refresh();client.cancel_startup_home();client.close()
        self.temp=tempfile.TemporaryDirectory();root=Path(self.temp.name);shutil.copytree(APP/'profiles',root/'profiles')
        self.service=ControlService(root)
        self.service.client_factory=lambda *_:FirmwareClient(self.board.link())
        self.service.command('mode',dict(mode='hardware'))
        self.sid=self.service.command('begin',dict(workspace_clear=True,stop_ready=True,confirm_range=True,allow_hold=True))['session_id']
        self.payload=dict(session_id=self.sid,request_id=1,confirm_saved_home=True,workspace_clear=True,stop_ready=True)
    def tearDown(self):
        self.service.shutdown();self.board.close();self.guard.stop();self.temp.cleanup()
    def test_complete_and_duplicate_do_not_toggle_torque_or_repeat(self):
        before=self.service._client.refresh()['bus_writes']
        result=self.service.command('saved_home',self.payload)
        self.assertFalse(result['busy']);self.assertFalse(result['execution']['running'])
        self.assertEqual(result['startup_home']['phase'],'complete')
        self.assertEqual(result['startup_home']['trigger'],'requested')
        self.assertTrue(result['manual_range']['enabled'])
        self.assertEqual(result['startup_home']['target_writes'],1)
        self.assertEqual(self.service._snapshot['bus_writes'],before+1)
        self.assertEqual([m['goal_ticks'] for m in self.service._snapshot['servos']],[2044,2009,2087,2080,2562,2522])
        self.assertEqual(self.board.commands.count(546),1)
        with self.assertRaisesRegex(DeviceError,'already used'):
            self.service.command('saved_home',self.payload)
        self.assertEqual(self.board.commands.count(546),1)
        self.assertNotIn(529,self.board.commands)
    def test_global_stop_relinquishes_control_and_one_measured_hold(self):
        errors=[]
        def run():
            try:self.service.command('saved_home',self.payload)
            except Exception as exc:errors.append(str(exc))
        thread=threading.Thread(target=run);thread.start()
        deadline=time.monotonic()+4
        while time.monotonic()<deadline and self.service.status()['startup_home'].get('target_writes')!=1:time.sleep(.03)
        self.assertEqual(self.service.status()['startup_home']['target_writes'],1)
        self.service.command('stop',{})
        thread.join(4);self.assertFalse(thread.is_alive());self.assertFalse(errors)
        stopped=self.service.status()
        self.assertIsNone(stopped['session_id']);self.assertFalse(stopped['connected'])
        self.assertTrue(stopped['startup_home']['stop_verified'])
        self.assertEqual(stopped['startup_home']['stop_writes'],1)
        self.assertEqual(self.board.commands.count(546),1);self.assertEqual(self.board.commands.count(545),2)
    def test_ambiguous_acceptance_is_not_retried_and_stop_attempted_once(self):
        self.board.drop_command=546
        with self.assertRaisesRegex(DeviceError,'Injected lost native response'):
            self.service.command('saved_home',self.payload)
        self.assertEqual(self.board.commands.count(546),1)
        self.assertEqual(self.board.commands.count(545),2) # Includes setup's explicit cancellation.
        self.assertIsNone(self.service.status()['session_id'])
    def test_unconfirmed_request_and_old_capability_send_nothing(self):
        for field in ('confirm_saved_home','workspace_clear','stop_ready'):
            with self.assertRaises(ValueError):self.service.command('saved_home',dict(self.payload,**{field:False}))
        self.assertNotIn(546,self.board.commands)
        self.service._startup_home['request_supported']=False
        with self.assertRaises(ValueError):self.service.command('saved_home',self.payload)
        self.assertNotIn(546,self.board.commands)

if __name__=='__main__':
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(RequestedTests))
    Path(__file__).with_suffix('.json').write_text(json.dumps(dict(passed=result.wasSuccessful(),tests=result.testsRun,
        failures=len(result.failures),errors=len(result.errors),hardware_access=False),indent=2))
    sys.exit(0 if result.wasSuccessful() else 1)
