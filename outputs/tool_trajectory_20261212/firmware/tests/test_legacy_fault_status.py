"""Native actual-controller regression for old immutable fault + new feedback mode."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
SOURCE=Path('D:/arms/outputs/home_compensation_20261210_dev9')


class LegacyFaultStatusTests(unittest.TestCase):
    results=[]

    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory(prefix='legacy-fault-native-',dir=ROOT)
        cls.binary=Path(cls.temp.name)/'legacy-fault-tests.exe'
        command=[shutil.which('g++') or 'g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic','-O2',
                 '-I'+str(ROOT/'firmware/include'),
                 '-I'+str(SOURCE/'firmware/.pio/libdeps/roarm_original/ArduinoJson/src'),
                 str(ROOT/'firmware/tests/test_legacy_fault_status.cpp'),'-o',str(cls.binary)]
        result=subprocess.run(command,capture_output=True,text=True,timeout=90)
        if result.returncode:raise RuntimeError(result.stdout+result.stderr)

    @classmethod
    def tearDownClass(cls):
        print('LEGACY_FAULT_NATIVE_RESULTS '+json.dumps(cls.results))
        cls.temp.cleanup()

    def case(self,name):
        result=subprocess.run([str(self.binary),name],capture_output=True,text=True,timeout=15)
        print(result.stdout+result.stderr,end='')
        match=re.search(r'BYTES_INCLUDING_NEWLINE (\d+)',result.stdout)
        self.results.append(dict(case=name,exit_code=result.returncode,bytes=int(match.group(1)) if match else None))
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)

    def test_legacy_history_new_feedback_ack_is_bounded(self):self.case('legacy_then_feedback')
    def test_legacy_history_scalars_raw_identity_and_time_are_immutable(self):self.case('immutable_evidence')
    def test_fault_event_stays_full_after_current_feedback_selection(self):self.case('fault_event_full')
    def test_legacy_history_uses_compact_status_under_new_startup(self):self.case('legacy_mode_full')
    def test_new_mode_captured_fault_continues_compact(self):self.case('new_fault_compact')


if __name__=='__main__':unittest.main(verbosity=2)
