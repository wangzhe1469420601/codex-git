"""Exact field fault through production service/client and native C++ API; no devices."""
import importlib.util
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
from native_link import Emulator
APP=Path('D:/arms/outputs/robot_control/Arm-Studio-1.0');sys.path.insert(0,str(APP))
from backend.control import ControlService
from backend.transport import FirmwareClient,DeviceError

class EnvelopeTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.board=Emulator();self.board.fields['envelope_failure']=True
        self.temp=tempfile.TemporaryDirectory();root=Path(self.temp.name);shutil.copytree(APP/'profiles',root/'profiles')
        self.service=ControlService(root);self.clients=[]
        def factory(*_):
            client=FirmwareClient(self.board.link());self.clients.append(client);return client
        self.service.client_factory=factory;self.service.command('mode',{'mode':'hardware'})
        self.payload=dict(workspace_clear=True,stop_ready=True,allow_hold=True,recover_manual_hold=True,
                          full_range_control=True,confirm_range=True)
    def tearDown(self):
        self.service.shutdown();self.board.close();self.temp.cleanup();self.guard.stop()
    def begin(self):return self.service.command('begin',self.payload)
    def test_exact_recovery_full_endpoint_and_end_begin_cycle(self):
        value=self.begin();self.assertTrue(value['manual_range']['enabled']);self.assertTrue(value['motion_ready'])
        self.assertEqual([c for c in self.board.commands if c in (542,540)],[542,540])
        self.assertEqual(value['manual_fault']['position_ticks'],[2050,2063,2028,2103,2568,2515])
        original=[m['origin_ticks'] for m in value['servo_feedback']];diagnostic=value['manual_fault']
        for direction in (1,-1):
            client=self.service._client;s=client.refresh();writes=s['bus_writes'];start=s['servos'][1]['position_ticks']
            s=client.continuous_start(1,direction,40,start)
            self.assertGreater(abs(s['servos'][1]['goal_ticks']-start),32)
            for _ in range(30):
                self.board.advance_ms=100;s=client.continuous_keepalive();self.assertEqual(s['bus_writes'],writes+1)
            self.assertGreater(abs(s['servos'][1]['position_ticks']-start),32)
            s=client.continuous_stop();self.assertEqual(s['bus_writes'],writes+2)
            self.assertEqual([m['origin_ticks'] for m in s['servos']],original)
            self.assertEqual(s['manual_fault'],diagnostic)
            self.board.advance_ms=200;client.refresh()
            self.service.command('end',dict(session_id=value['session_id']))
            value=self.service.command('begin',dict(self.payload,recover_manual_hold=False))
            self.assertTrue(value['motion_ready']);self.assertTrue(value['manual_range']['enabled'])
        self.assertEqual(self.board.commands.count(542),1);self.assertNotIn(546,self.board.commands)
    def test_confirmation_is_required_even_without_ui_flag(self):
        for field in ('confirm_range','workspace_clear','stop_ready','allow_hold'):
            with self.assertRaises((DeviceError,ValueError)):
                self.service.command('begin',dict(self.payload,**{field:False,'full_range_control':False}))
        self.assertNotIn(542,self.board.commands);self.assertNotIn(540,self.board.commands)
        self.assertIsNone(self.service.status()['session_id'])
    def test_manual_diagnostic_corruption_is_rejected(self):
        self.begin();client=self.service._client;value=client.refresh()
        for bad in ({},dict(value['manual_fault'],position_ticks=[1]),dict(value['manual_fault'],sample_ms=True)):
            with self.assertRaisesRegex(DeviceError,'original manual fault'):
                client._feedback(dict(value,manual_fault=bad))
        self.assertEqual(self.board.commands.count(542),1)
    def test_cancel_after_grant_revokes_without_repeating_hold(self):
        original=self.board.exchange
        def exchange(message,timeout):
            result=original(message,timeout)
            if message['T']==540:self.service._cancel.set()
            return result
        self.board.exchange=exchange
        with self.assertRaises(DeviceError):self.begin()
        self.assertIsNone(self.service.status()['session_id']);self.assertTrue(self.clients[-1].link.closed)
        self.assertEqual(self.board.commands.count(542),1);self.assertEqual(self.board.commands.count(540),1)
        self.assertEqual(self.board.commands.count(541),1)
        check=FirmwareClient(self.board.link());check.handshake();value=check.refresh();check.close()
        self.assertFalse(value['manual_range_enabled']);self.assertEqual(value['bus_writes'],3)
    def test_lost_grant_ack_revokes_and_does_not_repeat(self):
        self.board.drop_command=540
        with self.assertRaises(DeviceError):self.begin()
        self.assertIsNone(self.service.status()['session_id']);self.assertEqual(self.board.commands.count(540),1)
        self.assertEqual(self.board.commands.count(541),1);self.assertEqual(self.board.commands.count(542),1)
    def test_begin_competition_does_not_double_acquire(self):
        entered=threading.Event();release=threading.Event();original=self.board.exchange;errors=[]
        def exchange(message,timeout):
            if message['T']==542:entered.set();release.wait(2)
            return original(message,timeout)
        self.board.exchange=exchange
        def run():
            try:self.begin()
            except Exception as error:errors.append(error)
        worker=threading.Thread(target=run);worker.start();self.assertTrue(entered.wait(2))
        try:
            with self.assertRaisesRegex(ValueError,'另一项操作'):self.begin()
        finally:release.set();worker.join(3)
        self.assertFalse(worker.is_alive());self.assertEqual(errors,[]);self.assertEqual(self.board.commands.count(542),1)
    def test_link_loss_watchdog_holds_once_then_explicit_reentry(self):
        value=self.begin();client=self.service._client;current=client.refresh();start=current['servos'][1]['position_ticks']
        before=current['bus_writes'];client.continuous_start(1,1,40,start);client.close()
        self.board.advance_ms=800
        replacement=FirmwareClient(self.board.link());replacement.handshake();current=replacement.refresh()
        self.assertEqual(current['continuous_reason'],'continuous_watchdog');self.assertEqual(current['bus_writes'],before+2)
        self.board.advance_ms=1000;self.assertEqual(replacement.refresh()['bus_writes'],before+2)
        self.service._client=replacement
        self.service.command('end',dict(session_id=value['session_id']))
        self.assertTrue(self.service.command('begin',dict(self.payload,recover_manual_hold=False))['motion_ready'])
    def test_real_old_firmware_blocks_normal_entry_before_any_servo_write(self):
        previous=Path(__file__).parents[1]/'official-range-1.0.13/native_link.py'
        spec=importlib.util.spec_from_file_location('previous_link',previous);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        old=module.Emulator();old.fields['power_mv']=0
        self.service.client_factory=lambda *_:FirmwareClient(old.link())
        try:
            with self.assertRaisesRegex(DeviceError,'0.3.14'):self.begin()
            self.assertNotIn(542,old.commands);self.assertNotIn(540,old.commands)
            self.assertTrue(all((h['bus_writes'] or 0)==0 for h in old.history))
        finally:old.close()

if __name__=='__main__':unittest.main(verbosity=2)
