"""Strict reference-only pose records; this module has no device operations."""
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile

from .kinematics import ANGLE_CONVENTION, AXES, IDS, LEADERS, bounds_for_firmware, from_ticks


def device_identity(profile):
    identity = {key: profile[key] for key in ('adapter_vid','adapter_pid','adapter_serial','servo_ids')}
    return hashlib.sha256(json.dumps(identity,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def validate_record(record, mode, identity):
    fields = {'schema','angle_convention','mode','saved_at','firmware','device_profile',
              'positions','angles','requested_angles','target_matched'}
    if (not isinstance(record,dict) or set(record) != fields or type(record['schema']) is not int
            or record['schema'] != 1 or record['angle_convention'] != ANGLE_CONVENTION
            or record['mode'] != mode or record['device_profile'] != identity):
        raise ValueError('Initial position schema, mode, convention or device identity mismatch')
    if not isinstance(record['saved_at'],str) or datetime.fromisoformat(record['saved_at']).tzinfo is None:
        raise ValueError('Initial position timestamp is invalid')
    allowed = {'simulation'} if mode == 'simulation' else {
        'roarm-servo-console-0.3.'+str(i) for i in range(2,17)}
    if record['firmware'] not in allowed:
        raise ValueError('Initial position firmware is invalid')
    positions, angles = record['positions'], record['angles']
    if not isinstance(positions,dict) or set(positions) != {str(i) for i in IDS}:
        raise ValueError('Initial position needs all six encoder values')
    for key, value in positions.items():
        low,high = bounds_for_firmware(record['firmware'])[int(key)]
        if type(value) is not int or not low <= value <= high:
            raise ValueError('Initial position encoder value exceeds joint limits')
    if abs(positions['12']+positions['13']-4096) > 24:
        raise ValueError('Initial position shoulder pair is invalid')
    if not isinstance(angles,dict) or set(angles) != set(AXES):
        raise ValueError('Initial position needs all five display angles')
    for index,axis in enumerate(AXES):
        value = angles[axis]
        if (type(value) not in (float,int) or not math.isfinite(value)
                or abs(value-from_ticks(index,positions[str(LEADERS[index])])) > 1e-8):
            raise ValueError('Initial position angle does not match raw encoder value')
    matched = abs(positions['12']-3072) <= 4 and abs(positions['14']-2048) <= 4
    if (record['requested_angles'] != {'shoulder':90,'elbow':90}
            or type(record['target_matched']) is not bool or record['target_matched'] != matched):
        raise ValueError('Initial position target metadata is invalid')
    return record


def record_path(root,mode):
    if mode not in ('hardware','simulation'):
        raise ValueError('Invalid initial position mode')
    return Path(root)/'data'/('initial-position-'+mode+'.json')


def load_record(root,mode,identity):
    path = record_path(root,mode)
    if not path.exists():
        return None, ''
    try:
        if path.stat().st_size > 16384:
            raise ValueError('Initial position record too large')
        return validate_record(json.loads(path.read_text(encoding='utf-8')),mode,identity), ''
    except (OSError,ValueError,KeyError,TypeError,OverflowError):
        return None, '已忽略无效或不匹配的初始位置记录；请在当前模式重新保存'


def prepare_record(root,record):
    """Flush a same-directory temporary file; caller commits under its epoch lock."""
    path = record_path(root,record['mode'])
    path.parent.mkdir(parents=True,exist_ok=True)
    descriptor,name = tempfile.mkstemp(prefix=path.name+'.',suffix='.tmp',dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(descriptor,'w',encoding='utf-8',newline='\n') as handle:
            json.dump(record,handle,ensure_ascii=False,indent=2,allow_nan=False)
            handle.write('\n')
            handle.flush()
            os.fsync(handle.fileno())
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise
    return temporary,path


def commit_record(temporary,path):
    os.replace(temporary,path)
