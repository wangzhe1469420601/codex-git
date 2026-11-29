"""The real release can be planned and rejected without opening any device."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import upgrade
from device import load_bundle


class CliTests(unittest.TestCase):
    def setUp(self):
        self.output=io.StringIO()
        self.guard=patch('serial.Serial',side_effect=AssertionError('Hardware access forbidden'))
        self.guard.start();self.addCleanup(self.guard.stop)
        self.ports=patch('serial.tools.list_ports.comports',side_effect=AssertionError('Port enumeration forbidden'))
        self.ports.start();self.addCleanup(self.ports.stop)

    def invoke(self,args):
        with contextlib.redirect_stdout(self.output),contextlib.redirect_stderr(self.output):
            result=upgrade.main(args)
        return result,json.loads(self.output.getvalue())

    def test_no_arguments_is_real_offline_plan(self):
        code,report=self.invoke([])
        self.assertEqual(code,0)
        self.assertFalse(report['hardware_accessed'])
        self.assertTrue(report['already_installed'])
        self.assertFalse(report['run_allowed_by_release'])
        self.assertEqual(report['app_readback_bytes'],360448)

    def test_missing_current_preparation_flags_refused(self):
        code,report=self.invoke(['run'])
        self.assertEqual(code,1)
        self.assertIn('preparation',report['error'])

    def test_installed_current_release_cannot_be_reflashed(self):
        code,report=self.invoke(['run','--prepared-usb-only','--acknowledge-power-return-motion'])
        self.assertEqual(code,1)
        self.assertIn('already recorded',report['error'])

    def test_resume_requires_run_directory(self):
        code,report=self.invoke(['verify','--prepared-usb-only','--acknowledge-power-return-motion'])
        self.assertEqual(code,1)
        self.assertIn('--run-dir',report['error'])

    def test_outside_run_directory_rejected(self):
        code,report=self.invoke(['status','--run-dir',str(upgrade.ROOT)])
        self.assertEqual(code,1)
        self.assertIn('outside',report['error'])

    def test_actual_release_pins_all_host_dependencies_and_tool_files(self):
        bundle,module,release=load_bundle(upgrade.ROOT,upgrade.DEFAULT_RELEASE)
        paths=bundle.bindings['dependencies']
        self.assertIn('outputs/firmware/servo-console-0.3.15/host/deploy_manual_range.py',paths)
        self.assertIn('outputs/firmware/servo-console-0.3.14/host/deploy_manual_range.py',paths)
        self.assertGreaterEqual(len(paths),13)
        self.assertEqual(set(bundle.bindings['tool_hashes']),{'pipeline.py','device.py','upgrade.py'})


if __name__=='__main__':unittest.main(verbosity=2)
