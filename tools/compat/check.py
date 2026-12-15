"""Apply the opt-in codec patch only to a temporary copy and decode native replies."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import runpy
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
codec = Path("outputs/continuous_home_1213/runtime/client/arm_absolute_client/protocol.py")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("checkout", type=Path)
    parser.add_argument("dev53_snapshot", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=root / "firmware") as temporary:
        path = Path(temporary) / codec
        path.parent.mkdir(parents=True)
        path.write_text((args.checkout / codec).read_text(encoding="utf-8"), encoding="utf-8", newline="\n")
        patch = Path(__file__).with_name("dev53-client.patch")
        subprocess.run(["git", "apply", "--verbose", "-"], cwd=temporary,
                       input=patch.read_text(encoding="utf-8").encode(), check=True)
        api = runpy.run_path(str(path))
        assert "L0_REQUIRED" in api
        expected = api["experiment_home_identity"]()
        def parse(data, seq):
            return api["decode_reply"](data, seq, expected_home_identity=expected)
        snapshots = json.loads(args.dev53_snapshot.read_text(encoding="utf-8-sig"))
        assert snapshots
        for status in snapshots:
            assert status["firmware"] == api["EXPERIMENT_FIRMWARE"]
            api["validate_status"](status, expected_home_identity=expected)
        wire = b'{"seq":1,"op":"hello"}\n{"seq":2,"op":"status"}\n'
        replies = subprocess.check_output([root / "firmware/unified.exe"], input=wire).splitlines()
        assert len(replies) == 2
        for seq, data in enumerate(replies, 1):
            assert parse(data, seq)["firmware"] == api["UNIFIED_FIRMWARE"]
        reply = json.loads(replies[0])
        for edit in ("unknown", "missing", "extra", "old", "home"):
            item = deepcopy(reply)
            s = item["status"]
            if edit == "unknown":
                s["firmware"] += "-unknown"
            elif edit == "missing":
                s["capabilities"].remove("jog")
            elif edit == "extra":
                s["capabilities"].append("unlisted")
            elif edit == "old":
                s["firmware"] = api["EXPERIMENT_FIRMWARE"]
            else:
                s["home"][0] += 1
            try:
                parse(json.dumps(item).encode(), 1)
            except api["ProtocolError"]:
                continue
            raise AssertionError(edit)
        print("Verified dev53 snapshot, unified hello/status, and five negative controls.")


if __name__ == "__main__":
    main()
