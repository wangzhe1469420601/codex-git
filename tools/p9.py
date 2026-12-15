"""Pinned dev53 to unified application-only deployment and status-only capture."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import time

from arm2.serial_backend import DEV53, UNIFIED, SerialLink, inspect_status

ROOT = Path(__file__).resolve().parents[1]
BASE = Path("D:/arms/work/dev53-from52-1215")
RUN = ROOT / "local" / "p9-dev54"
IMAGE = "29f691c84ec80818a36237f98c41d0bfae90ec9f94ed4baae331a46ab173a917"


def verify(path, expected):
    data = path.read_bytes()
    if sha256(data).hexdigest() != expected:
        raise ValueError("hash mismatch: "+path.name)
    return data


def plan():
    source = BASE / "upgrade-release.json"
    release = json.loads(verify(source,"aad8be859d3946520c38b3feaff1c86c322c08125f70bddef8a1e3a851145a43"))
    for name, digest in release["host_sources"].items():
        verify(BASE/name,digest)
    sys.path.insert(0,str(BASE/"tools"))
    import rebuild_upgrade_adapter as adapter
    old = adapter.load_release(source)
    build = ROOT/"firmware/.pio/build/roarm_l0"
    image = verify(build/"firmware.bin", IMAGE)
    if (old.version != DEV53 or UNIFIED.encode() not in image or image[0]!=233
            or len(image)!=390432 or old.partitions!=(build/"partitions.bin").read_bytes()):
        raise ValueError("image binding")
    previous = dict(version=DEV53,image_bytes=len(old.image),image_sha256=adapter.digest(old.image),
                    home_identity=release["previous"]["home_identity"])
    target = dict(version=UNIFIED,previous=previous,port="COM3",image_sha256=IMAGE,
                  partitions=release["partitions"],schema=release["schema"])
    binding = json.dumps(target,sort_keys=True).encode()
    return adapter,adapter.Plan(Path(__file__),BASE,target,image,old.partitions,adapter.digest(binding))


def usb(s, version):
    inspect_status(s)
    if (s["firmware"]!=version or s["powered"] or not 0<=s["supply_mv"]<1000
            or s["lease"] or s["state"]!="waiting_power" or s["fault_active"]):
        raise ValueError("unexpected power or board state")
    if version==UNIFIED and any(s[k] for k in ("target_writes","hold_writes","startup_attempts","fault_event_id")):
        raise ValueError("unexpected startup activity")


def deploy(adapter, target):
    class Device(adapter.RebuildDevice):
        def verify_boot(self):
            self.close()
            time.sleep(2)
            return probe(UNIFIED)

        def preflight(self):
            from serial.tools.list_ports import comports
            ports = [(p.vid,p.pid) for p in comports() if p.device=="COM3"]
            if ports != [(0x10c4,0xea60)]:
                raise ValueError("unexpected adapter")
            return probe(DEV53)

    def probe(version):
        link = SerialLink("COM3",version)
        try:
            for _ in range(3):
                status = link.wire.status()["status"]
                usb(status,version)
            return adapter.redact(status)
        finally:
            link.close()

    state = adapter.execute(target,RUN,Device(target),prepared=True,acknowledged=True)
    print({k:state.get(k) for k in ("phase","passed","completed_blocks","readback_verified",
          "outside_app_unchanged","usb_boot_verified","error")})
    if not state["passed"]:
        raise SystemExit(1)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=["plan","deploy-usb-only"])
    args=parser.parse_args()
    adapter,target=plan()
    print(target.summary())
    if args.action=="deploy-usb-only":
        deploy(adapter,target)
