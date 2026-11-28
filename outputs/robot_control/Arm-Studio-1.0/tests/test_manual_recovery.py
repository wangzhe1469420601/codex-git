"""Explicit recovery after a manual-session positional fault; no physical devices."""
from pathlib import Path
from copy import deepcopy
import shutil
import tempfile
import unittest
from unittest.mock import patch
from backend.control import ControlService
from backend.transport import FirmwareClient, DeviceError
from test_initial_transport import WideLink
APP=Path(__file__).resolve().parents[1]

class RecoveryLink(WideLink):
    def __init__(self):
        super().__init__()
        self.value.update(state='fault',paused=True,reason='manual_session_end_position_deviation',
            manual_audit_policy='session_boundaries-v1',manual_hold_recovery_policy='preserve_origins-v1')
        self.value['servos'][0]['position_ticks']+=80
        self.value['servos'][0]['goal_ticks']+=86
    def exchange(self,request,timeout):
        if request['T']==542:
            self.value.update(state='ready',paused=False,reason='manual_hold_recovered')
            for m in self.value['servos']:m['goal_ticks']=m['position_ticks']
        result=super().exchange(request,timeout)
        if request['T']==510:
            result.update(build='roarm-servo-console-0.3.8',manual_hold_recovery=True)
        return result

class ManualRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        shutil.copytree(APP/'profiles',self.root/'profiles')
        self.service=ControlService(self.root);self.link=RecoveryLink()
        self.service.client_factory=lambda *_:FirmwareClient(self.link)
        self.service.command('mode',{'mode':'hardware'})
        self.request=dict(owner='manual',workspace_clear=True,stop_ready=True,allow_hold=True,recover_manual_hold=True)
    def tearDown(self):self.service.shutdown();self.temp.cleanup();self.guard.stop()
    def test_explicit_recovery_keeps_original_origins_after_wide_travel(self):
        origins=[m['origin_ticks'] for m in self.link.value['servos']]
        result=self.service.command('begin',self.request)
        self.assertTrue(result['connected']);self.assertEqual(result['state'],'ready')
        self.assertFalse(result['manual_range']['enabled'])
        self.assertEqual([m['origin_ticks'] for m in self.link.value['servos']],origins)
        commands=[r['T'] for r in self.link.calls]
        self.assertEqual(commands.count(542),1);self.assertNotIn(521,commands);self.assertNotIn(530,commands)
        self.assertGreaterEqual(commands.count(520),4)
    def test_fault_display_offers_explicit_recovery_without_opening_motion(self):
        self.service.command('diagnose',{})
        self.assertTrue(self.service.status()['control_issue']['can_recover_manual_hold'])
        self.assertTrue(self.link.closed)
        self.assertNotIn(542,[r['T'] for r in self.link.calls])
    def test_plain_begin_never_clears_fault(self):
        with self.assertRaises(DeviceError):self.service.command('begin',dict(self.request,recover_manual_hold=False))
        self.assertNotIn(542,[r['T'] for r in self.link.calls]);self.assertTrue(self.link.closed)
    def test_missing_confirmation_rejected_before_open(self):
        for field in ('workspace_clear','stop_ready','allow_hold'):
            with self.subTest(field=field),self.assertRaises(ValueError):self.service.command('begin',dict(self.request,**{field:False}))
        self.assertEqual(self.link.calls,[])
    def test_health_faults_and_moving_servos_block_recovery(self):
        for key,value in (('torque_enabled_raw',0),('moving_raw',1),('voltage_v',9),('status_error_bits',1)):
            self.link=RecoveryLink();self.link.value['servos'][0][key]=value
            with self.subTest(key=key),self.assertRaises(DeviceError):self.service.command('begin',self.request)
            self.assertNotIn(542,[r['T'] for r in self.link.calls]);self.assertTrue(self.link.closed)
    def test_other_fault_is_not_silently_cleared(self):
        self.link.value['reason']='continuous_wrong_direction'
        with self.assertRaises(DeviceError):self.service.command('begin',self.request)
        self.assertNotIn(542,[r['T'] for r in self.link.calls])
    def test_lost_recovery_reply_does_not_retry_or_acquire_control(self):
        self.link.raise_on=542
        with self.assertRaises(DeviceError):self.service.command('begin',self.request)
        self.assertEqual(sum(r['T']==542 for r in self.link.calls),1)
        self.assertFalse(self.service.status()['connected']);self.assertTrue(self.link.closed)
    def test_cancellation_during_precheck_sends_no_recovery(self):
        def cancel(request,reply):
            if sum(r['T']==520 for r in self.link.calls)==4:self.service.command('stop',{})
        self.link.rewrite=cancel
        with self.assertRaises(DeviceError):self.service.command('begin',self.request)
        self.assertNotIn(542,[r['T'] for r in self.link.calls]);self.assertTrue(self.link.closed)

if __name__=='__main__':unittest.main()
