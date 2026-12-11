"""Full ControlService -> production client -> production C++ API, memory bus only."""
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
import unittest

import test_native_protocol as native
from test_native_protocol import APP
sys.path.insert(0,str(APP))
from backend.control import ControlService
from backend.transport import FirmwareClient


class NativeServiceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        native.NativeProtocolTests.setUpClass()
    @classmethod
    def tearDownClass(cls):
        native.NativeProtocolTests.tearDownClass()
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        root=Path(self.temp.name)
        shutil.copytree(APP/'profiles',root/'profiles')
        self.service=ControlService(root)
        self.link=native.NativeLink(native.NativeProtocolTests.executable)
        self.service.client_factory=lambda *_:FirmwareClient(self.link)
        self.service.command('mode',{'mode':'hardware'})
    def tearDown(self):
        self.service.shutdown()
        self.temp.cleanup()
    def begin(self):
        return self.service.command('begin',dict(owner='manual',workspace_clear=True,stop_ready=True,
            allow_hold=True,full_range_control=True,confirm_range=True))['session_id']
    def test_service_six_targets_reset_and_release(self):
        sid=self.begin()
        before=self.service.status()['angle_control']['servos']
        self.assertEqual([m['id'] for m in before],[11,12,13,14,15,1])
        saved=self.service.status()['angle_control']['safe_pose']['positions']
        actual={str(m['id']):m['actual_ticks'] for m in before}
        result=self.service.command('angle_move',dict(session_id=sid,unit='ticks',
            targets={'base':actual['11']+20,'shoulder':actual['12']-20,'elbow':actual['14']-30},speed_ticks_s=60,acceleration_raw=3))
        self.assertEqual(result['execution']['completed'],1)
        self.assertIsNone(result['angle_control']['fault'])
        self.assertEqual(sum(c['T']==550 for c in self.link.calls),1)
        result=self.service.command('safe_reset',dict(session_id=sid,confirm_reset=True,
            expected_positions=saved,workspace_clear=True,stop_ready=True,speed_ticks_s=40,acceleration_raw=3))
        self.assertEqual({str(m['id']):m['actual_ticks'] for m in result['angle_control']['servos']},saved)
        self.assertEqual(sum(c['T']==550 for c in self.link.calls),2)
        ended=self.service.command('end',{'session_id':sid})
        self.assertFalse(ended['connected'])
        self.assertTrue(ended['torque_verified'])
        self.assertTrue(ended['torque_enabled'])
        self.assertFalse(any(c['T']==0 for c in self.link.calls))
    def test_connect_needs_explicit_current_hold(self):
        with self.assertRaises(Exception):
            self.service.command('begin',dict(owner='manual',workspace_clear=True,stop_ready=True,
                full_range_control=True,confirm_range=True))
        self.assertFalse(any(c['T'] in (521,550,546) for c in self.link.calls))
    def test_service_stop_cancels_native_pose_once(self):
        self.link.close()
        self.link=native.NativeLink(native.NativeProtocolTests.executable,stall=True)
        sid=self.begin()
        actual=self.service.status()['angle_control']['axes'][2]['actual_ticks']
        errors=[]
        def move():
            try:
                self.service.command('angle_move',dict(session_id=sid,unit='ticks',targets={'elbow':actual-100},speed_ticks_s=40,acceleration_raw=3))
            except Exception as error:
                errors.append(error)
        worker=threading.Thread(target=move)
        worker.start()
        deadline=time.monotonic()+2
        while self.service.status()['state']!='moving' and time.monotonic()<deadline:
            time.sleep(.005)
        self.service.command('stop',{})
        worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(errors),1)
        state=self.service.status()
        self.assertIsNone(state['angle_control']['fault'])
        self.assertTrue(state['torque_verified'])
        self.assertTrue(state['torque_enabled'])
        self.assertEqual(sum(c['T']==552 for c in self.link.calls),1)


if __name__=='__main__':unittest.main(verbosity=2)
