"""Compile production firmware headers and regressions without devices or downloads."""
from pathlib import Path
import json
import subprocess

FW = Path(__file__).resolve().parents[1]
ROOT = FW.parent
BUILD = FW / "native-build"
ARDUINO = Path("D:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src")


def main():
    BUILD.mkdir(exist_ok=True)
    results = []

    def run(command, expected=0):
        command = [str(value) for value in command]
        result = subprocess.run(command, cwd=FW, capture_output=True, text=True, timeout=120)
        results.append(dict(command=command, exit_code=result.returncode, expected_exit=expected,
                            stdout=result.stdout, stderr=result.stderr))
        (BUILD / "trajectory-native-results.json").write_text(
            json.dumps(results, indent=2) + "\n", encoding="utf-8")
        print(result.stdout + result.stderr, end="")
        if result.returncode != expected:
            raise RuntimeError("Unexpected native result: " + " ".join(command))

    common = ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2",
              "-I" + str(FW / "include"), "-I" + str(ARDUINO),
              "-I" + str(ROOT / "baseline/dev9/firmware/tests")]
    for name in ("timed_trajectory", "home_feedback", "stop_precision", "terminal_feedback",
                 "normal_hold_dispatch", "dev13_legacy_controller"):
        binary = BUILD / (name + "_tests.exe")
        flags = ['-DARM_HOME_COMPENSATION_TABLE_HEADER="home_compensation_unmatched_fixture.hpp"'] if name == "dev13_legacy_controller" else []
        run(common + flags + [FW / f"tests/test_{name}.cpp", "-o", binary])
        run([binary])
    migration = BUILD / "dev13_migration.exe"
    run(common + [FW / "tests/test_dev13_migration.cpp", "-o", migration])
    for case in ("old_home_rejected", "old_controller_home_removed", "startup_new_once", "recover", "observe"):
        run([migration, case])
    legacy_fault = BUILD / "legacy_fault_status.exe"
    run(common + [FW / "tests/test_legacy_fault_status.cpp", "-o", legacy_fault])
    for case in ("legacy_mode_full", "legacy_then_feedback", "fault_event_full"):
        run([legacy_fault, case])
    review_source = ROOT / "review_tests/test_review_controller.cpp"
    if review_source.exists():
        review_binary = BUILD / "review_controller.exe"
        run(common + [review_source, "-o", review_binary])
        run([review_binary])
        run([review_binary, "same-millisecond"])
    run(common + [FW / "native/protocol_cli.cpp", "-o", BUILD / "protocol_cli.exe"])
    print("Native production trajectory and dev13 regressions passed; hardware_access=false")


if __name__ == "__main__":
    main()
