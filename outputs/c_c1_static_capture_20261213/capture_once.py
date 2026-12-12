"""Supervise exactly one existing camera CLI process; no robot imports."""
from datetime import datetime, timezone, timedelta
import json
from pathlib import Path
import subprocess

PYTHON = "D:/orbbec-gemini2/.venv/Scripts/python.exe"
PROJECT = "D:/codex/机械臂/eye_to_hand_20261211"
PARENT = Path("D:/arms/outputs/c_c1_static_capture_20261213")
OUTPUT = PARENT / "capture-827-01"


def supervise(command, cwd, stdout, stderr, timeout=60):
    started = datetime.now(timezone(timedelta(hours=8))).isoformat()
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    process = subprocess.Popen(command, cwd=cwd, stdout=stdout, stderr=stderr, creationflags=flags)
    timed_out = False
    try:
        code = process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        timed_out = True
        process.kill()
        code = process.wait(timeout=5)
    return dict(pid=process.pid, exit_code=code, timed_out=timed_out,
                started_at=started, ended_at=datetime.now(timezone(timedelta(hours=8))).isoformat(),
                process_exited=process.poll() is not None)


def capture_once():
    if OUTPUT.exists():
        raise FileExistsError(OUTPUT)
    record = PARENT / "capture-827-01.process.json"
    command = [PYTHON, "-B", "-X", "utf8", "-m", "handeye", "camera", str(OUTPUT),
               "--frames", "30", "--serial", "AY6M86300C8"]
    # Exclusive record creation consumes this attempt even if launch fails.
    with record.open("x", encoding="utf8", newline="\n") as meta:
        result = dict(authorization_message=840, board_present=False, robot_io=False,
                      attempt_count=1, camera_output=str(OUTPUT), command=command)
        try:
            with (PARENT / "capture-827-01.stdout.log").open("xb") as out:
                with (PARENT / "capture-827-01.stderr.log").open("xb") as err:
                    result.update(supervise(command, PROJECT, out, err))
        except Exception as exc:
            result["error"] = str(exc)
            raise
        finally:
            json.dump(result, meta, indent=2, allow_nan=False)
    return result


if __name__ == "__main__":
    print(json.dumps(capture_once(), ensure_ascii=False))
