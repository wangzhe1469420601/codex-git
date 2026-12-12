"""Compile the production stop dispatcher with the actual controller and protocol."""
from pathlib import Path
import json
import shutil
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
ARDUINO=Path('D:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src')


class NormalHoldDispatchTest(unittest.TestCase):
    def test_production_dispatch_stop_priority_and_authorization(self):
        with tempfile.TemporaryDirectory(prefix='normal-hold-native-',dir=ROOT) as directory:
            binary=Path(directory)/'dispatch.exe'
            command=[shutil.which('g++') or 'g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic','-O2',
                     '-I'+str(ROOT/'firmware/include'),'-I'+str(ARDUINO),
                     str(ROOT/'firmware/tests/test_normal_hold_dispatch.cpp'),'-o',str(binary)]
            result=subprocess.run(command,capture_output=True,text=True,timeout=90)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            result=subprocess.run([str(binary)],capture_output=True,text=True,timeout=15)
            report=dict(command=command,exit_code=result.returncode,stdout=result.stdout,
                        stderr=result.stderr,device_access=False)
            (ROOT/'firmware/native-build').mkdir(parents=True,exist_ok=True)
            (ROOT/'firmware/native-build/dispatch-green.json').write_text(
                json.dumps(report,indent=2)+'\n',encoding='utf-8')
            print(result.stdout,end='')
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)


if __name__=='__main__':unittest.main(verbosity=2)
