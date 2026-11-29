"""Build the real firmware API against an in-memory bus; never opens devices."""
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
FW = Path(r"D:\arms\outputs\firmware\servo-console-0.3.14")
COMPILER = Path(r"C:\Users\admin\Documents\x86_64-8.1.0-release-posix-sjlj-rt_v6-rev0\mingw64\bin\g++.exe")
previous='--previous' in sys.argv
if previous:FW=FW.parent/'servo-console-0.3.13'
env = dict(os.environ)
env["PATH"] = str(COMPILER.parent) + os.pathsep + env.get("PATH", "")
args = [str(COMPILER), "-std=c++17", "-Wall", "-Wextra", "-Werror"]
args += ["-I" + str(FW / path) for path in ("tests", "tests/stubs", "firmware/include", "firmware/lib/ArduinoJson/src")]
args += [str(ROOT / "native_protocol_fixture.cpp"), "-o", str(ROOT / ('native_protocol_previous.exe' if previous else 'native_protocol_fixture.exe'))]
result = subprocess.run(args, capture_output=True, text=True, env=env)
(ROOT / "native-fixture-build.log").write_text(result.stdout + result.stderr, encoding="utf-8")
print("Native protocol fixture build:", result.returncode)
if result.returncode:
    print(result.stderr)
sys.exit(result.returncode)
