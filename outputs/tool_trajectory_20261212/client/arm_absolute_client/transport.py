"""One owner, bounded transactions, and no motion command retries."""

from __future__ import annotations

import time
from typing import Callable

from .protocol import ProtocolError, SESSION_OPERATIONS, decode_fault_event, decode_visual_reply, decode_trajectory_reply, decode_reply, decode_safety, encode_command, validate_home_identity


class SerialTransport:
    def __init__(self, port: str, timeout: float = 0.75, serial_factory: Callable | None = None, *, read_only_home_identity=None):
        self.port = port
        self.timeout = timeout
        self._serial_factory = serial_factory
        self._serial = None
        self._seq = 0
        self._session_id = None
        self._status_baseline = None
        import copy
        self._read_only_home=copy.deepcopy(validate_home_identity(read_only_home_identity)) if read_only_home_identity is not None else None

    def open(self):
        if self._serial is not None:
            return
        if self._serial_factory is None:
            import serial
            factory = serial.Serial
        else:
            factory = self._serial_factory
        device = factory(port=None, baudrate=115200, timeout=0.025, write_timeout=self.timeout)
        try:
            device.dtr = False
            device.rts = False
            device.port = self.port
            device.open()
            self._serial = device
        except BaseException:
            device.close()
            raise

    def request(self, op: str, **fields):
        if self._read_only_home is not None and op not in {'hello','status'}:
            raise ProtocolError('Upgrade transport is read-only; control commands are forbidden')
        if self._serial is None:
            raise ConnectionError("Serial port is closed")
        if op in SESSION_OPERATIONS:
            if not isinstance(self._session_id, str) or not self._session_id:
                raise ProtocolError("Control requires a fresh hello session identity")
            fields = {**fields, "session_id": self._session_id}
        self._seq += 1
        data = encode_command(self._seq, op, fields)
        started = time.monotonic()
        written = self._serial.write(data)
        if written != len(data):
            raise ConnectionError("Incomplete serial write; command will not be retried")
        line = bytearray()
        while time.monotonic() - started < self.timeout:
            chunk = self._serial.read(1)
            if not chunk:
                continue
            line.extend(chunk)
            if len(line) > 32768:
                raise ProtocolError("Reply exceeds 32768 bytes")
            if chunk == b"\n":
                if not line.strip():
                    line.clear()
                    continue
                if op == "fault_event":
                    return decode_fault_event(bytes(line), self._seq, fields["event_id"])
                if op == "safety":
                    return decode_safety(bytes(line), self._seq)
                if self._read_only_home is not None:
                    status=decode_reply(bytes(line),self._seq,expected_home_identity=self._read_only_home)
                elif fields.get("compact_trajectory") is True:
                    status = decode_trajectory_reply(bytes(line), self._seq, self._status_baseline,
                                                     compact_requested=True)
                else:
                    status = decode_visual_reply(bytes(line), self._seq, self._status_baseline,
                                                 compact_requested=fields.get('compact_visual') is True)
                import copy
                self._status_baseline = copy.deepcopy(status)
                if op == "hello":
                    self._session_id = status.get("session_id")
                return status
        raise TimeoutError(f"Board response timeout during {op}; command not retried")

    def close(self):
        device, self._serial = self._serial, None
        self._session_id = None
        self._status_baseline = None
        if device is not None:
            device.close()


def enumerate_ports() -> list[tuple[str, str]]:
    """Enumerate OS metadata only: never opens any serial port."""
    from serial.tools import list_ports
    return [(item.device, item.description) for item in list_ports.comports()]
