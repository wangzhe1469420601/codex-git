"""Offline application driver -> production service -> C++ protocol integration.

The metrology fixture and servo plant are synthetic. No device is enumerated.
"""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT.parent/'angle_control_20261211'
for folder in (APP, APP/'tests', ROOT/'client', ROOT/'client/tests'):
    sys.path.insert(0, str(folder))
from app.drivers import HardwareDriver
from app.measured_tool import load_measured_tool_model
from test_measured_tool_integration import measured_fixture, candidate
from test_trajectory_native import NativeSerial, Clock
from arm_absolute_client.transport import SerialTransport
from control.service import UnifiedControlService


def run(delta, cancel=False):
    start = [2048]*5+[2514]
    config = candidate(measured_fixture())
    model = load_measured_tool_model(config)
    plan = model.plan(start, delta)
    clock = Clock()
    serial = NativeSerial(ROOT/'firmware/native-build/protocol_cli.exe', clock, initial=start)
    service = UnifiedControlService(SerialTransport('OFFLINE',serial_factory=lambda **_:serial),
        clock=clock,sleeper=clock.sleep,start_heartbeat=False,motion_timeout_s=25)
    driver = HardwareDriver(config,service_factory=lambda *a,**k:service,
        port_provider=lambda:[SimpleNamespace(device='OFFLINE',vid=0x10C4,pid=0xEA60)])
    try:
        driver.connect('OFFLINE',workspace_clear=True,physical_stop_ready=True)
        result = driver.follow_tool_plan(plan,speed_ticks_s=12,acceleration_raw=1,
            cancelled=lambda:cancel and any(c['op']=='trajectory_append' for c in serial.commands))
        expected = 'interrupted' if cancel else 'completed'
        if result['status'] != expected:
            raise AssertionError(result['status'])
        if any(c['op'] in ('move_pose','home','home_feedback','recover') for c in serial.commands):
            raise AssertionError('Unexpected motion route')
        if not cancel and service.snapshot()['positions'] != plan['targets_ticks']:
            raise AssertionError('Native endpoint differs from CAD plan')
        return dict(delta_mm=delta,cancel=cancel,status=result['status'],
                    commanded_endpoint=plan['targets_ticks'],observed_endpoint=service.snapshot()['positions'],
                    board=service.snapshot()['firmware'],torque_on=service.snapshot()['torque_on'],
                    command_operations=[c['op'] for c in serial.commands],
                    max_command_bytes=max(m['command_bytes'] for m in serial.metrics))
    finally:
        driver.disconnect()


def main():
    cases = [run([2,0,0]),run([0,2,0]),run([0,0,2]),run([2,0,0],cancel=True)]
    report = dict(passed=True,cases=cases,device_access=False,
                  synthetic_metrology=True,ideal_servo_plant=True,physical_acceptance=False)
    (ROOT/'reports/app-native-validation.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps(dict(passed=True,cases=len(cases),device_access=False)))


if __name__ == '__main__':
    main()
