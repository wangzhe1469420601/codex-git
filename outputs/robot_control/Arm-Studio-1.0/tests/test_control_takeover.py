"""Regression coverage for delayed stop replies and returning failed ownership."""
from pathlib import Path
from copy import deepcopy
import shutil
import tempfile
import unittest
from unittest.mock import patch
from backend.control import ControlService, control_issue
from backend.transport import FirmwareClient, DeviceError
from test_initial_transport import WideLink

APP = Path(__file__).resolve().parents[1]

class StopLink(WideLink):
    def __init__(self, stop_delay=.36, lose_stop=False):
        super().__init__()
        self.stop_delay, self.lose_stop = stop_delay, lose_stop
        self.value.update(reason='current_position_hold_verified')
    def exchange(self, request, timeout):
        result = super().exchange(request, timeout)
        if request['T'] == 532:
            if self.lose_stop or timeout < self.stop_delay:
                raise DeviceError('Device response timed out; no retry, reset or torque release')
        return result

class TakeoverTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'))
        self.guard.start()
        self.temp=tempfile.TemporaryDirectory()
        self.root=Path(self.temp.name)
        shutil.copytree(APP/'profiles',self.root/'profiles')
        self.service=ControlService(self.root)
        self.link=StopLink()
        self.service.client_factory=lambda *_: FirmwareClient(self.link)
        self.service.command('mode',{'mode':'hardware'})
        self.sid=self.service.command('begin',{'owner':'manual','workspace_clear':True,'stop_ready':True})['session_id']
        self.service.command('manual_range_enable',{'session_id':self.sid,'confirm_range':True,'workspace_clear':True,'stop_ready':True})
        self.clock=10.
        self.service._clock=lambda:self.clock
        self.work=[]
        self.service._launch_continuous=lambda press:self.work.append(press)
    def tearDown(self):
        self.service.shutdown();self.temp.cleanup();self.guard.stop()
    def run_press(self):
        payload={'session_id':self.sid,'press_id':'offline-test-press','axis':'shoulder','direction':1,'speed_deg_s':7.03125}
        self.service.command('jog_start',payload)
        def release(press,seconds):
            self.clock+=.1
            self.service.command('jog_stop',payload)
        self.service._wait_continuous=release
        self.service._run_continuous(self.work.pop())
        return self.service.status()
    def test_stop_reply_after_300ms_keeps_healthy_manual_session(self):
        state=self.run_press()
        self.assertEqual(state['state'],'ready')
        self.assertTrue(state['connected'])
        self.assertTrue(state['manual_range']['enabled'])
        self.assertFalse(self.link.closed)
        self.assertEqual(sum(c['T']==532 for c in self.link.calls),1)
        self.assertEqual(sum(c['T']==530 for c in self.link.calls),1)
    def test_lost_stop_reply_releases_serial_and_local_permission(self):
        self.link.lose_stop=True
        state=self.run_press()
        self.assertFalse(state['connected'])
        self.assertTrue(self.link.closed)
        self.assertIsNone(self.service._client)
        self.assertFalse(state['manual_range']['enabled'])
        self.assertFalse(state['continuous']['active'])
        self.assertEqual(sum(c['T']==532 for c in self.link.calls),1)
        self.assertEqual(sum(c['T']==530 for c in self.link.calls),1)
        self.assertTrue(all(m['torque_enabled_raw']==1 for m in self.link.value['servos']))
        self.assertTrue(any('timed out' in e['message'] for e in state['events']))
    def test_normal_moving_snapshot_is_not_a_board_fault(self):
        moving=deepcopy(self.link.value)
        moving.update(state='moving',reason='continuous_running',paused=False,continuous_active=True,continuous_axis=1,continuous_direction=1)
        self.assertIsNone(control_issue(moving))

if __name__=='__main__':unittest.main()
