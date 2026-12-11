"""Adapted acquisition wrapper; native camera SDK remains in the existing child."""
import json
from pathlib import Path
import time

from .planning import check_envelope, healthy, read_json, source_module, verify_sources
from .reused import stable_feedback


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')


def sampling_timing(rows):
    """Measured host timing, separate from each board snapshot's feedback age."""
    return dict(
        max_request_latency_ns=max((r['request_end_ns']-r['request_start_ns'] for r in rows), default=0),
        max_feedback_completion_gap_ns=max((b['request_end_ns']-a['request_end_ns']
                                           for a, b in zip(rows, rows[1:])), default=0),
        max_between_requests_gap_ns=max((b['request_start_ns']-a['request_end_ns']
                                        for a, b in zip(rows, rows[1:])), default=0),
        request_latency_limit_ns=2_000_000_000)


def verify_window(rows, camera, scope, *, host_clock_id):
    ticks = stable_feedback(rows, scope)
    if camera.get('host_clock_id') != host_clock_id or not camera.get('capture_id'):
        raise ValueError('Camera host/boot/capture identity mismatch')
    if camera.get('status') != 'stream_verified' or not camera.get('frames'):
        raise ValueError('Camera stream evidence missing')
    first, last = rows[0]['request_end_ns'], rows[-1]['request_start_ns']
    stream = camera['stream_started_monotonic_ns']
    flush = camera['buffer_flush_completed_monotonic_ns']
    before = [row for row in rows if row['request_end_ns'] <= stream]
    if len(before) < 4 or before[-1]['request_end_ns']-first < 500_000_000:
        raise ValueError('Need 0.5 seconds of fresh stationary feedback before camera startup')
    for left, right in zip(rows, rows[1:]):
        if not left['request_end_ns'] <= right['request_start_ns']:
            raise ValueError('Robot observation timestamps overlap/reverse')
        for a, b in zip(left['state']['samples'], right['state']['samples']):
            if not 0 < (b['at_ms']-a['at_ms']) % 2**32 < 2**31:
                raise ValueError('Servo sample time is not forward')
    if any(not 0 <= row['request_end_ns']-row['request_start_ns'] <= 2_000_000_000 for row in rows):
        raise ValueError('Robot request duration outside 0..2 seconds')
    if not first <= stream <= flush <= last:
        raise ValueError('Camera startup/flush outside stationary window')
    previous = camera['discarded_camera_timestamps_us']
    received_previous = flush
    if camera['frame_count'] != len(camera['frames']):
        raise ValueError('Camera frame count mismatch')
    for frame in camera['frames']:
        received = frame['host_received_monotonic_ns']
        if not received_previous <= received <= last:
            raise ValueError('Frame receipt outside stationary window')
        stamps = frame['camera_timestamps_us']
        if len(stamps) != 2 or any(now <= old for now, old in zip(stamps, previous)):
            raise ValueError('Frame predates discarded/previous RGBD frame')
        previous, received_previous = stamps, received
    return ticks, [first, last]


class StationarySession:
    """Borrow one open serial owner; close releases this view, not the real port."""
    def __init__(self, service, plan, cancelled):
        self.service, self.plan, self.cancelled = service, plan, cancelled
        self._opened = False
        self.pre_rows = []
        self.last_times = None

    @property
    def events(self):
        return self.service.events

    def status(self):
        if self.cancelled.is_set():
            raise ValueError('Capture cancelled')
        start = time.monotonic_ns()
        value = self.service.status()
        end = time.monotonic_ns()
        healthy(value, no_lease=True, expected=self.plan['identity'])
        check_envelope(value['positions'], self.plan['origin_ticks'], self.plan['identity']['limits'])
        times = [s['at_ms'] for s in value['samples']]
        if self.last_times is not None and any(not 0 < (new-old) % 2**32 < 2**31 for new, old in zip(times, self.last_times)):
            raise ValueError('Stationary feedback did not advance')
        if not 0 <= end-start <= 2_000_000_000:
            raise ValueError('Robot request duration outside 0..2 seconds')
        self.last_times = times
        return value

    def open(self):
        self._opened = True
        deadline = time.monotonic()+8.5  # Four requests at the inherited 2 s limit, plus poll waits.
        while len(self.pre_rows) < 4 or self.pre_rows[-1]['request_end_ns']-self.pre_rows[0]['request_end_ns'] < 500_000_000:
            start = time.monotonic_ns()
            state = self.status()
            self.pre_rows.append(dict(request_start_ns=start, request_end_ns=time.monotonic_ns(), state=state))
            if time.monotonic() > deadline:
                raise ValueError('Stationary pre-window timeout')
            time.sleep(.05)
        stable_feedback(self.pre_rows, self.plan['scope'])
        return state

    def close(self):
        self._opened = False


def capture_stationary(service, plan, output, cancelled, *, count=3):
    """Reuse eb3fb2a capture unmodified; add only a borrowed serial view and checks."""
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    manifest = verify_sources()
    acquisition = source_module('handeye.acquisition', manifest['handeye_root'])
    camera_module = source_module('handeye.camera', manifest['handeye_root'])
    scope = {**plan['scope'], 'camera_serial': 'AY6M86300C8',
             'board_config': str(Path(manifest['handeye_root'])/'config/board.json')}
    # Original child uses `-m handeye`; device CLI sets this once before workers start.
    if Path.cwd().resolve() != Path(manifest['handeye_root']).resolve():
        raise ValueError('Device executor cwd must be the reviewed handeye root')
    clock_id = camera_module.host_clock_identity()
    view = StationarySession(service, plan, cancelled)
    report = acquisition.capture_stationary(view, scope, output, count=count)
    report['borrowed_session_closed'] = not view._opened
    report['port_closed'] = not service._opened
    report['pre_settle_rows'] = view.pre_rows
    report['sampling_timing'] = sampling_timing(view.pre_rows+report['robot_rows'])
    if report['ok']:
        try:
            ticks, window = verify_window(view.pre_rows+report['robot_rows'], report['camera'], scope, host_clock_id=clock_id)
            if report['camera'].get('serial') != scope['camera_serial']:
                raise ValueError('Camera serial mismatch')
            report.update(positions_ticks=ticks, stationary_interval_host_monotonic_ns=window,
                          exposure_clock_mapping_verified=False)
        except BaseException as exc:
            report.update(ok=False, error=dict(type=type(exc).__name__, message=str(exc)))
    report = acquisition.redact(report)
    write_json(output/'stationary-sample.json', report)
    return report
