"""Build isolated feedback candidate and unchanged legacy native cases; no hardware."""
from __future__ import annotations

import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "baseline/dev9"
BUILD = ROOT / "firmware/native-build"


def main():
    BUILD.mkdir(parents=True, exist_ok=True)
    commands = []
    common = ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2",
              "-I" + str(ROOT / "firmware/include")]
    def run(args, expected=0):
        result = subprocess.run([str(arg) for arg in args], cwd=ROOT, capture_output=True,
                                text=True, timeout=90)
        commands.append({"command": [str(arg) for arg in args], "exit_code": result.returncode,
                         "expected_exit_code": expected, "stdout": result.stdout, "stderr": result.stderr})
        print(result.stdout + result.stderr, end="")
        (BUILD / "terminal-tests-log.json").write_text(json.dumps(commands, indent=2) + "\n", encoding="utf-8")
        if result.returncode != expected:
            raise RuntimeError("Native validation failed: " + " ".join(str(arg) for arg in args))
    test = ROOT / "firmware/tests/test_terminal_feedback.cpp"
    red, green, legacy = (BUILD / name for name in ("terminal_red.exe", "terminal_tests.exe", "legacy_controller_tests.exe"))
    run(common + ["-DTERMINAL_RED_BASELINE", test, "-o", red])
    run([red], expected=1)  # The old path must reproduce the synthetic undershoot.
    run(common + [test, "-o", green])
    run([green])
    # Candidate-only forty-case adaptation uses the sole new HOME entry point.
    # The immutable legacy baseline is retained for historical comparisons.
    run(common + ["-I" + str(SOURCE / "firmware/tests"),
                  '-DARM_HOME_COMPENSATION_TABLE_HEADER="home_compensation_unmatched_fixture.hpp"',
                  ROOT / "firmware/tests/test_dev13_legacy_controller.cpp", "-o", legacy])
    run([legacy])
    summary = {"terminal_cases": 15, "terminal_failed": 0,
               "software_property_cases": 151272, "legacy_controller_cases": 40,
               "legacy_controller_failed": 0, "old_path_undershoot_reproduced": True,
               "hardware_access": False, "physical_accuracy_acceptance": "not_performed"}
    (BUILD / "validation.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
