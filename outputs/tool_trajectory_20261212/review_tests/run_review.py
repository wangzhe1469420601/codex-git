"""Build and run the independent offline review tests without persistent binaries."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
ARDUINO = Path('D:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src')


def main():
    with tempfile.TemporaryDirectory(prefix='review-build-', dir=ROOT/'review_tests') as temporary:
        executable = Path(temporary)/'review.exe'
        subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-pedantic', '-O2',
                        '-I'+str(ROOT/'firmware/include'), '-I'+str(ARDUINO),
                        str(ROOT/'review_tests/test_review_controller.cpp'), '-o', str(executable)],
                       check=True, timeout=90)
        diagnostic = '--same-ms-diagnostic' in sys.argv
        result = subprocess.run([str(executable)]+(['--same-ms-diagnostic'] if diagnostic else []), timeout=30)
        if diagnostic:
            return result.returncode
        native_exit = result.returncode
    result = subprocess.run([sys.executable, '-B', str(ROOT/'review_tests/test_review_transport.py')], timeout=90)
    return native_exit or result.returncode


if __name__ == '__main__':
    raise SystemExit(main())
