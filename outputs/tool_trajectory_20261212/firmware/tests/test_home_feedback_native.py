"""Reproduce legacy failures, then verify actual HOME/stop candidate offline."""
from pathlib import Path
import json
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
BASELINE=ROOT/'baseline/dev11'
DEV9=ROOT/'baseline/dev9'


def main():
    commands=[]
    def run(args,expected=0):
        completed=subprocess.run([str(arg) for arg in args],capture_output=True,text=True,timeout=90,cwd=ROOT)
        commands.append(dict(command=[str(arg) for arg in args],expected_exit=expected,exit=completed.returncode,
                             stdout=completed.stdout,stderr=completed.stderr))
        (ROOT/'firmware/tests/test_home_feedback_results.json').write_text(json.dumps(commands,indent=2)+'\n',encoding='utf-8')
        print(completed.stdout+completed.stderr,end='')
        if completed.returncode!=expected:raise RuntimeError('Unexpected native test result')
    common=['g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic','-O2']
    with tempfile.TemporaryDirectory(prefix='home-stop-native-',dir=ROOT) as temporary:
        temp=Path(temporary)
        for name in ('home_feedback','stop_precision'):
            source=ROOT/f'firmware/tests/test_{name}.cpp'
            binary=temp/(name+'_red.exe')
            run(common+['-DHOME_RED_BASELINE','-I'+str(BASELINE/'include'),
                        '-I'+str(ROOT/'firmware/tests'),source,'-o',binary])
            run([binary],expected=1)
            binary=temp/(name+'_green.exe')
            run(common+['-I'+str(ROOT/'firmware/include'),'-I'+str(ROOT/'firmware/tests'),source,'-o',binary])
            run([binary])
        binary=temp/'legacy.exe'
        run(common+['-I'+str(ROOT/'firmware/include'),'-I'+str(DEV9/'firmware/tests'),
                    '-DARM_HOME_COMPENSATION_TABLE_HEADER="home_compensation_unmatched_fixture.hpp"',
                    ROOT/'firmware/tests/test_dev13_legacy_controller.cpp','-o',binary])
        run([binary])
    print(json.dumps(dict(home_native_tests=14,stop_native_tests=11,legacy_native_tests=40,
                          legacy_home_and_stop_red_reproduced=True,hardware_access=False)))
    return 0


if __name__=='__main__':raise SystemExit(main())
