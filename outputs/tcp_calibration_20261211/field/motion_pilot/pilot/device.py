"""Real-device construction is reachable only from the explicit execute command."""
import json
import urllib.request

from .planning import client_modules, source_module, verify_sources
from .transport import BoundedTransport


def build_device_service(plan, action, cancelled, supervisor):
    manifest = verify_sources()
    _, module = client_modules()
    transport_module = source_module('arm_absolute_client.transport', manifest['client_root'])
    import serial
    from serial.tools import list_ports
    with urllib.request.urlopen('http://127.0.0.1:8766/api/status', timeout=5) as response:
        control = json.load(response)['result']['control']
    if control.get('connected') is not False or control.get('busy') is not False:
        raise ValueError('Existing application connected or busy')
    devices = [p for p in list_ports.comports() if p.device == 'COM3' and
               (p.vid, p.pid, p.serial_number) == (0x10C4, 0xEA60, '28304EDC926CEF11B738A3ADC169B110')]
    if len(devices) != 1:
        raise ValueError('Robot USB identity mismatch')
    class RecordedSerial(serial.Serial):
        def read(self, size=1):
            data = super().read(size)
            self.received.extend(data)
            return data
    def factory(**kwargs):
        value = RecordedSerial(**kwargs)
        value.received = bytearray()
        return value
    inner = transport_module.SerialTransport('COM3', timeout=1.2, serial_factory=factory)
    bounded = BoundedTransport(inner, plan, action, cancelled, supervisor=supervisor)
    return module.UnifiedControlService(bounded, motion_timeout_s=8.5,
                                       expected_home_table_id=plan['identity']['tables']['home_table_id'],
                                       expected_home_table_hash=plan['identity']['tables']['home_table_hash'])
