"""The source launcher must not silently run an obsolete packaged controller."""
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]


class LauncherTests(unittest.TestCase):
    def test_existing_exe_does_not_replace_current_source(self):
        with patch('subprocess.Popen') as start, patch('subprocess.run') as probe, \
                patch('urllib.request.urlopen',side_effect=OSError), \
                patch('pathlib.Path.is_file',return_value=True):
            probe.return_value.returncode=0
            with self.assertRaises(SystemExit) as done:
                runpy.run_path(str(ROOT/'launch.py'),run_name='__main__')
            self.assertEqual(done.exception.code,0)
            args=start.call_args.args[0]
            self.assertIn(str(ROOT/'app.py'),args)
            self.assertFalse(any(str(arg).endswith('ArmStudio.exe') for arg in args))


if __name__=='__main__':
    unittest.main()
