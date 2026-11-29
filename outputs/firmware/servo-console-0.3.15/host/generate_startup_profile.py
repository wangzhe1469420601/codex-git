"""Generate an immutable, reviewed six-servo profile; never accesses devices."""
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT.parents[2] / 'outputs/robot_control/Arm-Studio-1.0'
sys.path.insert(0, str(APP))
from backend.initial_position import device_identity, validate_record

def generate():
    source = APP/'data/initial-position-hardware.json'
    raw = source.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != '40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f':
        raise ValueError('Reviewed initial record changed; review a new configuration explicitly')
    identity = device_identity(json.loads((APP/'profiles/robot.json').read_text(encoding='utf-8')))
    record = validate_record(json.loads(raw), 'hardware', identity)
    ids = [11,12,13,14,15,1]
    positions = [record['positions'][str(i)] for i in ids]
    payload = bytes(v for i,p in zip(ids,positions) for v in (i,p&255,p>>8))+(digest+identity).encode('ascii')
    checksum = 2166136261
    for value in payload:
        checksum = ((checksum ^ value)*16777619)&0xffffffff
    header = ('// Generated from the reviewed PC record; immutable app-flash configuration.\n'
              '#pragma once\n#include "startup_types.h"\nnamespace roarm_control {\n'
              'inline const StartupProfile SAVED_STARTUP_PROFILE = {{'+','.join(map(str,positions))+'},\n'
              '  "'+digest+'",\n  "'+identity+'", '+str(checksum)+'U};\n}\n')
    (ROOT/'firmware/include/startup_profile.h').write_text(header,encoding='utf-8',newline='\n')
    print(json.dumps(dict(record_sha256=digest, device_profile=identity, positions=positions, checksum=checksum,
                         storage='immutable_app_flash', hardware_access=False)))

if __name__=='__main__':
    generate()
