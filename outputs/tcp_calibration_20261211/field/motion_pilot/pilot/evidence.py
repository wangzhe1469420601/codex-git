"""Read human/observer evidence; never manufactures readiness confirmations."""
from pathlib import Path
import time

from .planning import file_hash, read_json

CHECKS = ('workspace_clear', 'physical_stop_ready', 'rigid_mount', 'cable_clearance',
          'camera_base_fixed', 'single_executor', 'no_upgrade', 'path_clear')


def evidence_record(path, plan, *, now_ns=None, real=True):
    path = Path(path).resolve()
    record = read_json(path)
    now = time.time_ns() if now_ns is None else now_ns
    if (record.get('batch_id') != plan['batch_id'] or record.get('plan_sha256') != plan['plan_sha256']
            or not record.get('observer')):
        raise ValueError('Readiness does not identify this batch/observer')
    if real and record.get('synthetic') is not False:
        raise ValueError('Real readiness provenance required')
    stamp = record.get('observed_at_unix_ns')
    valid_until = record.get('valid_until_unix_ns')
    if (type(stamp) is not int or type(valid_until) is not int
            or not stamp <= now <= valid_until):
        raise ValueError('Batch readiness outside its recorded validity')
    for name in CHECKS:
        item = record.get('checks', {}).get(name, {})
        if item.get('confirmed') is not True or not item.get('detail'):
            raise ValueError('Missing explicit readiness: ' + name)
        source = Path(item.get('source_file', ''))
        if not source.is_absolute() or not source.is_file() or file_hash(source) != item.get('source_sha256'):
            raise ValueError('Readiness source missing/changed: ' + name)
        if not item.get('source_locator'):
            raise ValueError('Readiness source locator required: ' + name)
    return record


class FileSupervisor:
    """Always check operator stop; strictly check vision only when supplied."""
    def __init__(self, path, stop_file, plan):
        self.path = Path(path) if path is not None else None
        self.stop_file = Path(stop_file)
        self.plan = plan

    def __call__(self):
        if self.stop_file.exists():
            raise ValueError('Operator stop requested')
        if self.path is None:
            return None
        value = read_json(self.path)
        stamp = value.get('observed_at_unix_ns')
        if (value.get('plan_sha256') != self.plan['plan_sha256']
                or not value.get('source')
                or value.get('synthetic') is not False or type(stamp) is not int
                or not 0 <= time.time_ns()-stamp <= 250_000_000):
            raise ValueError('Live supervision absent/stale/wrong action')
        if (value.get('board_visible') is not True or value.get('path_clear') is not True
                or value.get('stop_requested') is not False):
            raise ValueError('Board lost, path blocked, or stop requested')
        return value
