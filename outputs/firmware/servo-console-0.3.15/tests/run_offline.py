"""Compile and run deterministic C++ firmware tests without device access."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
COMPILER = Path(r"C:\Users\admin\Documents\x86_64-8.1.0-release-posix-sjlj-rt_v6-rev0\mingw64\bin\g++.exe")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", action="append")
    parser.add_argument("--label", default="offline-validation")
    args = parser.parse_args()
    output = ROOT / "evidence" / args.label
    output.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["PATH"] = str(COMPILER.parent) + os.pathsep + env.get("PATH", "")
    names = args.test or ["test_supply_ramp", "test_supply_recovery", "test_envelope_recovery","test_field_once_home","test_requested_home","test_observed_range","test_startup_quiet","test_health_predicates","test_health_snapshot","test_absolute_saved_targets","test_group_limits","test_sync_reference","test_group_progress","test_real_feedback", "test_continuous_full_target", "test_startup_power", "test_startup_requirement", "test_startup_home", "test_startup_api", "test_manual_recovery", "test_motion_priority", "test_manual_range", "test_continuous", "test_manual_step", "test_home_policy", "test_home_controller", "test_tuning_api", "test_oled_boot"]
    results = []
    for name in names:
        binary = output / (name + ".exe")
        command = [str(COMPILER), "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I" + str(ROOT / "tests/stubs"), "-I" + str(ROOT / "firmware/include"), "-I" + str(ROOT / "firmware/lib/ArduinoJson/src"), str(ROOT / "tests" / (name + ".cpp")), "-o", str(binary)]
        if name in ("test_sync_reference","test_field_once_home"):
            sdk=ROOT.parents[2]/"references/calibration_project/outputs/servo-readonly-0.1.0/reference/SCServo"
            command.extend(["-DARDUINO=100","-DHardwareSerial=FakeSerial","-I"+str(sdk)])
            command.extend(str(sdk/source) for source in ("SMS_STS.cpp","SCSerial.cpp","SCS.cpp"))
        compiled = subprocess.run(command, capture_output=True, text=True, env=env)
        (output / (name + "-compile.log")).write_text(compiled.stdout + compiled.stderr, encoding="utf-8")
        results.append({"test": name, "stage": "compile", "returncode": compiled.returncode})
        print(f"{name} compile: {compiled.returncode}")
        if compiled.returncode:
            print(compiled.stderr)
            continue
        for mode in (["boot", "missing", "timeout"] if name == "test_oled_boot" else [""]):
            run = subprocess.run([str(binary)] + ([mode] if mode else []), capture_output=True, text=True, env=env)
            (output / (name + ("-" + mode if mode else "") + ".log")).write_text(run.stdout + run.stderr, encoding="utf-8")
            results.append({"test": name, "stage": "run", "mode": mode, "returncode": run.returncode})
            print(f"{name} {mode}: {run.returncode}")
            print(run.stdout + run.stderr, end="")
    report = {"hardware_access": False, "results": results, "passed": all(r["returncode"] == 0 for r in results)}
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return 0 if report["passed"] else 1

if __name__ == "__main__":
    sys.exit(main())
