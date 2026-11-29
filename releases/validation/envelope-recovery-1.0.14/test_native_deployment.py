"""Actual C++ USB boot states through production deployment validation."""
import importlib.util
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from native_link import Emulator

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('startup_deploy',ROOT.parents[2]/'outputs/firmware/servo-console-0.3.14/host/deploy_manual_range.py')
deploy=importlib.util.module_from_spec(spec);spec.loader.exec_module(deploy)

class DisplayLink:
    # The native protocol fixture has no OLED driver. Inject only that independent
    # peripheral's already tested status; all controller fields stay native.
    def __init__(self,board,changes=None):self.board=board;self.changes=changes or {}
    def exchange(self,message,timeout):
        reply=self.board.exchange(message,timeout)
        reply['oled']=dict(status='ready',error='none',frames=1)
        reply.update(self.changes)
        return reply

class NativeDeploymentTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden'));self.guard.start()
        self.board=Emulator();self.board.fields['power_mv']=0;self.board.advance_ms=1500
    def tearDown(self):self.board.close();self.guard.stop()
    def test_deployed_firmware_power_cycle_preserves_historical_write_count(self):
        prior_path=ROOT.parent/'official-range-1.0.13/native_link.py'
        prior_spec=importlib.util.spec_from_file_location('installed_native_link',prior_path)
        module=importlib.util.module_from_spec(prior_spec);prior_spec.loader.exec_module(module)
        prior=module.Emulator()
        try:
            prior.fields['frozen']=True;prior.advance_ms=7000
            fault=prior.exchange({'T':510,'req':1},3)
            self.assertEqual((fault['build'],fault['bus_writes']),(deploy.previous.BUILD,4))
            prior.fields['power_mv']=0;prior.advance_ms=1600
            result=deploy.preflight_usb(DisplayLink(prior))
            self.assertTrue(result['startup_power_off_verified'])
            self.assertEqual(result['bus_writes'],4)
            self.assertEqual(prior.commands,[510,510,520])
        finally:prior.close()

    def test_real_low_power_state_is_accepted(self):
        reply=deploy.verify_usb_boot(DisplayLink(self.board))
        self.assertEqual(reply['continuous_reason'],'power_off')
        self.assertTrue(reply['startup_power_off_verified']);self.assertEqual(reply['bus_writes'],0)
        self.assertEqual(self.board.commands,[510])
    def test_real_transition_from_unqualified_low_is_accepted(self):
        self.board.advance_ms=100
        reply=deploy.verify_usb_boot(DisplayLink(self.board))
        self.assertTrue(reply['startup_power_off_verified'])
        self.assertTrue(all(t==510 for t in self.board.commands))
    def test_native_state_guard_rejects_corruption(self):
        bad=[{'manual_entry_policy':'legacy'},{'manual_fault':{}},{'startup_diagnostic':{'hold_tolerance_ticks':8}},{'continuous_reason':'inactive'}, {'bus_writes':1}, {'startup_power_mv':-1},
             {'startup_power_mv':12000}, {'startup_home_phase':'complete'},
             {'startup_home_profile':dict(valid=True,record_sha256='0'*64)}]
        for changes in bad:
            with self.subTest(changes=changes),patch.object(deploy.time,'sleep'),self.assertRaises(RuntimeError):
                deploy.verify_usb_boot(DisplayLink(self.board,changes))

if __name__=='__main__':
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(NativeDeploymentTests))
    (ROOT/'native-deployment.json').write_text(json.dumps(dict(passed=result.wasSuccessful(),tests=result.testsRun,
        failures=len(result.failures),errors=len(result.errors),hardware_access=False,oled_only_stubbed=True),indent=2),encoding='utf-8')
    sys.exit(0 if result.wasSuccessful() else 1)
