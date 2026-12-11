"""Bounded composition around the reviewed transport, no recovery/retry paths."""
import copy
import json
import threading
import time

from .planning import bounded_target, check_envelope, client_modules, healthy
from .reused import transient_begin_reply


class BoundedTransport:
    def __init__(self, inner, plan, action, cancelled, *, supervisor, clock=time.monotonic):
        self.inner, self.plan, self.action = inner, copy.deepcopy(plan), copy.deepcopy(action)
        self.cancelled, self.supervisor, self.clock = cancelled, supervisor, clock
        self.latest = None
        self.begin_count = self.target_count = self.end_count = 0
        self.sent_at = None
        self.motion_start = self.expected = self.affected = None
        self.protocol_observations = []
        self.lock = threading.RLock()
        self.stopping = False

    def open(self):
        self.inner.open()

    def close(self):
        self.inner.close()

    def check_active(self):
        if self.cancelled.is_set():
            raise ValueError('Cancelled; motion permanently inhibited')
        if self.sent_at is not None and not self.stopping and self.clock()-self.sent_at >= 8.5:
            raise ValueError('Stop initiation deadline; reserve I/O time inside 10 seconds')
        self.supervisor()

    def _raw_request(self, op, fields):
        protocol, service = client_modules()
        device = getattr(self.inner, '_serial', None)
        if device is not None and hasattr(device, 'received'):
            device.received.clear()
        try:
            return self.inner.request(op, **fields)
        except protocol.ProtocolError as exc:
            try:
                raw = json.loads(bytes(device.received).strip().split(b'\n')[-1])
            except (AttributeError, ValueError, IndexError):
                raw = {}
            self.protocol_observations.append(dict(op=op, error=str(exc), raw_reply=service.redact(raw)))
            if not transient_begin_reply(op, exc, raw):
                raise
            # Exact acquisition.py semantics: a single normal strict status parse.
            # The malformed ACK is never returned, and begin is never retransmitted.
            return self.inner.request('status')

    def request(self, op, **fields):
        with self.lock:
            if op not in {'hello', 'status', 'begin', 'heartbeat', 'move_axis', 'release', 'end'}:
                raise ValueError('Operation outside motion-pilot scope')
            cleanup = op in {'release', 'end'}
            if cleanup:
                self.stopping = True
                if op == 'end':
                    if self.end_count:
                        raise ValueError('End already attempted')
                    self.end_count += 1
            elif op in {'begin', 'move_axis'}:
                self.check_active()
                if self.stopping:
                    raise ValueError('Target cannot follow stop')
                healthy(self.latest, no_lease=(op == 'begin'), expected=self.plan['identity'])
                check_envelope(self.latest['positions'], self.plan['origin_ticks'], self.plan['identity']['limits'])
                if op == 'begin':
                    if self.begin_count:
                        raise ValueError('Begin already attempted')
                    self.begin_count += 1
                else:
                    exact = dict(axis=self.action['axis'], target=self.action['target_ticks'], speed=12, acceleration=1)
                    if fields != exact or self.target_count or self.begin_count != 1 or not self.latest['lease']:
                        raise ValueError('Only one planned ordinary 12/1 target is allowed')
                    self.expected, self.affected = bounded_target(self.latest, self.plan['scope'], fields['axis'], fields['target'])
                    self.motion_start = list(self.latest['positions'])
                    self.target_count += 1  # Consume before I/O, including timeout.
                    self.sent_at = self.clock()
            elif self.sent_at is not None and not self.stopping:
                self.check_active()
            value = self._raw_request(op, fields)
            self.latest = copy.deepcopy(value)
            # Cleanup must still reach the board when fault/envelope/gates fail.
            if not cleanup and not self.stopping:
                healthy(value, quiet=False, expected=self.plan['identity'])
                check_envelope(value['positions'], self.plan['origin_ticks'], self.plan['identity']['limits'])
                if self.sent_at is not None:
                    for i in self.affected:
                        if abs(value['positions'][i]-self.motion_start[i]) > 22:
                            raise ValueError('Observed single-segment displacement exceeds 22 ticks')
                        sign = (self.expected[i] > self.motion_start[i])-(self.expected[i] < self.motion_start[i])
                        if sign*(value['positions'][i]-self.motion_start[i]) < -2:
                            raise ValueError('Motion direction differs from planned direction')
                    if any(abs(value['positions'][i]-self.motion_start[i]) > 2 for i in range(6) if i not in self.affected):
                        raise ValueError('Inactive axis drift')
                    board = value['board_compensation']
                    if (board['requested_mask'] != sum(1 << i for i in self.affected)
                            or any(board['applied_offsets'])
                            or any(board['requested_targets'][i] != self.expected[i]
                                   or board['command_targets'][i] != self.expected[i] for i in self.affected)
                            or board['source_mode'] not in {'none', 'board_auto', 'multi_axis_exempt'}):
                        raise ValueError('Unexpected compensation or drive targets')
            return value
