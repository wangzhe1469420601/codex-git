"""Observed range through real firmware, production service and versioned client."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from native_link import Emulator
APP=Path('D:/arms/outputs/robot_control/Arm-Studio-1.0')
sys.path.insert(0,str(APP))
from backend.control import ControlService
from backend.transport import FirmwareClient, DeviceError
from backend.kinematics import JOINT_LIMITS_PROFILE
from backend import startup_home

class RangeIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.board=Emulator();self.board.fields['observed_start']=True
        self.client=FirmwareClient(self.board.link())
    def tearDown(self):
        self.client.close();self.board.close();self.guard.stop()
    def test_exact_observed_start_and_transient_noise_reach_original_absolute_targets(self):
        self.board.fields['startup_noise']=True
        self.client.handshake();self.board.advance_ms=16000
        state=self.client.refresh()
        self.assertEqual(state['startup_home_phase'],'complete')
        self.assertEqual(state['startup_target_writes'],1)
        self.assertEqual(state['bus_writes'],3)
        self.assertEqual(state['startup_diagnostic']['bus_discarded_bytes'],700)
        self.assertLess(state['startup_diagnostic']['bus_settle_ms'],500)
        self.assertEqual([s['goal_ticks'] for s in state['servos']],[2044,2009,2087,2080,2562,2522])
        self.assertEqual(state['joint_limits_profile'],JOINT_LIMITS_PROFILE)
        self.assertEqual([(m['manual_min_ticks'],m['manual_max_ticks']) for m in state['servos'][1:4]],
                         [(949,3071),(1023,3151),(512,3097)])
        for key in ('joint_limits_profile',):
            bad=copy.deepcopy(state);bad[key]='unknown'
            with self.assertRaises(ValueError):startup_home.metadata(bad)

    def test_observed_start_cancel_then_explicit_hold_begin_save_and_full_endpoint(self):
        self.client.handshake()
        self.board.advance_ms=1150
        self.assertEqual(self.client.refresh()['startup_home_phase'],'checking_pose')
        self.client.cancel_startup_home()
        with tempfile.TemporaryDirectory() as folder:
            import shutil
            root=Path(folder);shutil.copytree(APP/'profiles',root/'profiles')
            service=ControlService(root)
            service.client_factory=lambda *_:FirmwareClient(self.board.link())
            try:
                service.command('mode',{'mode':'hardware'})
                state=service.command('begin',dict(workspace_clear=True,stop_ready=True,confirm_range=True,allow_hold=True))
                sid=state['session_id'];self.assertTrue(sid)
                state=service.command('manual_range_enable',dict(session_id=sid,confirm_range=True,workspace_clear=True,stop_ready=True))
                self.assertTrue(state['manual_range']['enabled'])
                self.assertEqual(state['manual_range']['shoulder_pair_endpoints'],[[949,3151],[3071,1029]])
                self.assertTrue(state['manual_range']['observed_limits'])
                service.command('initial_save',dict(session_id=sid,confirm_save=True,accept_actual=True))
                record=json.loads((root/'data/initial-position-hardware.json').read_text())
                self.assertEqual(list(record['positions'].values()),[2055,949,3151,3097,2531,2494])
                self.assertEqual(record['firmware'],'roarm-servo-console-0.3.14')
                # Use the service's production client so the grant/session is identical.
                client=service._client;before=client.refresh()['bus_writes']
                current=client.continuous_start(1,1,100,949)
                self.assertEqual([s['goal_ticks'] for s in current['servos'][1:3]],[3071,1029])
                for _ in range(4):
                    self.board.advance_ms=100;current=client.continuous_keepalive()
                    self.assertEqual(current['bus_writes'],before+1)
                current=client.continuous_stop()
                self.assertEqual(current['bus_writes'],before+2)
                self.assertEqual(current['startup_target_writes'],0)
                self.assertEqual(current['startup_home_profile']['positions'],[2044,2009,2087,2080,2562,2522])
            finally:service.shutdown()

if __name__=='__main__':
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(RangeIntegrationTests))
    Path(__file__).with_suffix('.json').write_text(json.dumps(dict(passed=result.wasSuccessful(),tests=result.testsRun,
        failures=len(result.failures),errors=len(result.errors),hardware_access=False),indent=2))
    sys.exit(0 if result.wasSuccessful() else 1)
