"""Production service/client with native firmware; no device access."""
from copy import deepcopy
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch
from native_link import Emulator
APP=Path('D:/arms/outputs/robot_control/Arm-Studio-1.0');sys.path.insert(0,str(APP))
from backend.control import ControlService, control_issue
from backend.transport import FirmwareClient, DeviceError, assert_startup_hold_candidate

class SupplyTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.board=Emulator();self.board.fields['initial_supply_failure']=True
        self.temp=tempfile.TemporaryDirectory();root=Path(self.temp.name);shutil.copytree(APP/'profiles',root/'profiles')
        self.service=ControlService(root);self.clients=[]
        def factory(*_):
            client=FirmwareClient(self.board.link());self.clients.append(client);return client
        self.service.client_factory=factory;self.service.command('mode',{'mode':'hardware'})
        self.payload=dict(workspace_clear=True,stop_ready=True,allow_hold=True,recover_startup_hold=True,
                          full_range_control=True,confirm_range=True)
    def tearDown(self):
        self.service.shutdown();self.board.close();self.temp.cleanup();self.guard.stop()
    def snapshot(self):
        client=FirmwareClient(self.board.link());client.handshake();value=client.refresh();client.close();return value
    def test_native_recovery_preserves_first_voltage_and_allows_full_range(self):
        before=self.snapshot();self.assertTrue(control_issue(before)['can_recover_startup_hold'])
        self.assertEqual([m['position_ticks'] for m in before['servos']],[2052,2204,1875,2172,2520,2495])
        after=self.service.command('begin',self.payload)
        self.assertTrue(after['motion_ready']);self.assertTrue(after['manual_range']['enabled'])
        self.assertEqual(self.board.commands.count(521),1);self.assertEqual(self.board.commands.count(540),1)
        raw=self.service._client.refresh();self.assertEqual(raw['bus_writes'],2)
        self.assertEqual(raw['startup_diagnostic']['fault_power_mv'],14000)
        self.assertEqual(raw['startup_target_writes'],0);self.assertNotIn(546,self.board.commands)
        self.service.command('end',dict(session_id=after['session_id']))
        self.assertTrue(self.service.command('begin',dict(self.payload,recover_startup_hold=False))['motion_ready'])
        self.assertEqual(self.board.commands.count(521),1)
    def test_no_confirmation_sends_no_mutation(self):
        for field in ('workspace_clear','stop_ready','allow_hold','recover_startup_hold','confirm_range'):
            with self.assertRaises((DeviceError,ValueError)):
                self.service.command('begin',dict(self.payload,**{field:False}))
        self.assertNotIn(521,self.board.commands);self.assertNotIn(540,self.board.commands)
    def test_lost_hold_ack_does_not_retry(self):
        self.board.drop_command=521
        with self.assertRaises(DeviceError):self.service.command('begin',self.payload)
        self.assertEqual(self.board.commands.count(521),1);self.assertNotIn(540,self.board.commands)
        self.assertIsNone(self.service.status()['session_id']);self.assertTrue(self.clients[-1].link.closed)
        current=self.snapshot();self.assertEqual(current['bus_writes'],2);self.assertTrue(all(m['torque_enabled_raw']==1 for m in current['servos']))
    def test_old_field_snapshot_is_not_relabelled_as_recoverable(self):
        value=self.snapshot();value['firmware']='roarm-servo-console-0.3.14'
        with self.assertRaises(DeviceError):assert_startup_hold_candidate(value)
        issue=control_issue(value);self.assertFalse(issue['can_recover_startup_hold']);self.assertIn('0.3.15',issue['detail'])
    def test_supply_fault_contract_rejections(self):
        value=self.snapshot()
        changes=[{'bus_writes':1},{'startup_home_attempts':1},{'startup_target_writes':1},{'startup_stop_writes':1},
                 {'startup_power_qualified':False},{'startup_power_mv':9999},{'startup_power_mv':13001},
                 {'startup_stop_pending':True},{'hold_initialized':True},{'startup_home_active':True},
                 {'reason':'startup_power_sensor_unavailable'},
                 {'startup_diagnostic':dict(value['startup_diagnostic'],failure_phase='checking_pose')},
                 {'startup_diagnostic':dict(value['startup_diagnostic'],fault_power_mv=-1)}]
        for change in changes:
            with self.subTest(change=change),self.assertRaises(DeviceError):assert_startup_hold_candidate(dict(value,**change))
        for key,new in (('torque_enabled_raw',1),('goal_ticks',2048),('origin_ticks',2048),('position_ticks',0),('status_error_bits',1),('moving_raw',1)):
            bad=deepcopy(value);bad['servos'][1][key]=new
            with self.subTest(key=key),self.assertRaises(DeviceError):assert_startup_hold_candidate(bad)
    def test_firmware_denies_mixed_torque_before_writes(self):
        self.snapshot();self.board.fields.update(alter_id=11,alter_address=40,alter_value=1)
        with self.assertRaises(DeviceError):self.service.command('begin',self.payload)
        self.assertNotIn(521,self.board.commands)

if __name__=='__main__':unittest.main(verbosity=2)
