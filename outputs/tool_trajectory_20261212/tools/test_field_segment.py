import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import unittest

PATH = Path(__file__).with_name('run_field_segment.py')
spec = importlib.util.spec_from_file_location('field_segment_test_module', PATH)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class FieldSegmentTests(unittest.TestCase):
    def test_default_plan_has_no_device_and_finite_bounds(self):
        result = subprocess.run([sys.executable,str(PATH),'--axis','X','--direction','1'],
                                capture_output=True,text=True,check=True,timeout=10)
        plan = json.loads(result.stdout)
        self.assertFalse(plan['device_access'])
        self.assertEqual(plan['max_joint_displacement_ticks'],22)
        self.assertEqual(plan['tool_distance_mm'],2)
        self.assertFalse(plan['automatic_recovery'])

    def test_asymmetric_start_cannot_exceed_follower_envelope(self):
        start = [2138,2059,2029,2195,2663,2510]
        self.assertEqual(module.bounded_joint_target('shoulder',1,start),('shoulder',2081))
        with self.assertRaisesRegex(ValueError,'envelope'):
            module.bounded_joint_target('shoulder',-1,start)

    def test_t_positive_decreases_tick(self):
        start = [2048]*5+[2514]
        self.assertEqual(module.bounded_joint_target('T',1,start),('gripper',2503))

    def test_execute_without_site_flag_never_constructs_driver(self):
        original = sys.argv
        sys.argv = [str(PATH),'--axis','X','--direction','1','--execute']
        old = module.HardwareDriver
        module.HardwareDriver = lambda *_: self.fail('Driver must not be constructed')
        try:
            with self.assertRaises(SystemExit):
                module.main()
        finally:
            sys.argv = original
            module.HardwareDriver = old


if __name__ == '__main__':
    unittest.main()
