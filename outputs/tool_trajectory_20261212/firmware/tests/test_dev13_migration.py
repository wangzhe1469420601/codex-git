"""Actual-controller migration and frozen Python wire-contract regressions."""
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
import sys

ROOT=Path(__file__).resolve().parents[2]
DEV9=Path('D:/arms/outputs/home_compensation_20261210_dev9')
sys.path.insert(0,str(ROOT/'client'))
from arm_absolute_client.protocol import decode_reply


class Dev13MigrationTests(unittest.TestCase):
    results=[]
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory(prefix='dev13-migration-',dir=ROOT/'firmware/tests')
        cls.binary=Path(cls.temp.name)/'migration.exe'
        command=['g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic','-O2',
                 '-I'+str(ROOT/'firmware/include'),'-I'+str(DEV9/'firmware/.pio/libdeps/roarm_original/ArduinoJson/src'),
                 str(ROOT/'firmware/tests/test_dev13_migration.cpp'),'-o',str(cls.binary)]
        result=subprocess.run(command,capture_output=True,text=True,timeout=90)
        if result.returncode:raise RuntimeError(result.stdout+result.stderr)
    @classmethod
    def tearDownClass(cls):
        (ROOT/'firmware/tests/dev13-migration-results.json').write_text(json.dumps(cls.results,indent=2)+'\n',encoding='utf-8')
        cls.temp.cleanup()
    def case(self,name):
        result=subprocess.run([str(self.binary),name],capture_output=True,text=True,timeout=15)
        record=dict(case=name,exit_code=result.returncode,stdout=result.stdout,stderr=result.stderr)
        for line in result.stdout.splitlines():
            if line.startswith('{'):
                packet=json.loads(line)['packet']
                try:decode_reply((json.dumps(packet,separators=(',',':'))+'\n').encode(),packet['seq']);record['python_decode']='passed'
                except Exception as error:record.update(python_decode='failed',python_error=str(error))
        self.results.append(record)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        if name=='recover':self.assertEqual(record.get('python_decode'),'passed',record)
    def test_old_protocol_home_is_rejected_without_writes(self):self.case('old_home_rejected')
    def test_old_controller_home_method_is_absent(self):self.case('old_controller_home_removed')
    def test_default_startup_uses_new_algorithm_once(self):self.case('startup_new_once')
    def test_recover_ack_is_self_consistent_after_nonzero_hold_drift(self):self.case('recover')
    def test_observe_refreshes_residual_and_revokes_old_verified_flag(self):self.case('observe')


if __name__=='__main__':unittest.main(verbosity=2)
