"""Compile and execute pose tests against memory registers, never serial."""
from pathlib import Path
import subprocess
import sys
import tempfile

HERE=Path(__file__).resolve().parent
FIRMWARE=HERE.parent/'firmware'


def main():
    with tempfile.TemporaryDirectory() as work:
        executable=Path(work)/'pose-tests.exe'
        subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-I',str(FIRMWARE/'include'),
            '-I',str(FIRMWARE/'lib/ArduinoJson/src'),'-I',str(HERE),str(HERE/'test_pose_control.cpp'),
            '-o',str(executable)],check=True)
        subprocess.run([str(executable)],check=True)
    subprocess.run([sys.executable,str(HERE/'test_native_protocol.py')],check=True)
    subprocess.run([sys.executable,str(HERE/'test_native_service.py')],check=True)


if __name__=='__main__':main()
