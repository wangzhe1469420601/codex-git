"""One-shot tuning read. Only T510/T511 exist here; always close the link."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import secrets
import sys

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[2]
APP = WORKSPACE / 'outputs/robot_control/Arm-Studio-1.0'
BUILD = 'roarm-servo-console-0.3.4'
IDS = (11, 12, 13, 14, 15, 1)


def integer(value, low, high):
    return type(value) is int and low <= value <= high


def collect(link):
    sequence = secrets.randbelow(1_000_000_000)
    session = None
    counts = {}

    def query(command, **fields):
        nonlocal sequence, session
        if command not in (510, 511) or set(fields) != (set() if command == 510 else {'id'}):
            raise RuntimeError('Read-only command allowlist violation')
        sequence += 1
        request = dict(T=command, req=sequence, **fields)
        counts[str(command)] = counts.get(str(command), 0) + 1
        reply = link.exchange(request, 5)
        if (not isinstance(reply, dict) or not integer(reply.get('req'), sequence, sequence)
                or not integer(reply.get('T'), command*10+1, command*10+1)
                or not integer(reply.get('session'), 0, 4294967295)
                or session is not None and reply['session'] != session):
            raise RuntimeError('Reply identity changed; no retry')
        session = reply['session']
        if reply.get('ok') is not True:
            raise RuntimeError('Read-only query rejected; no retry')
        return reply

    def capabilities(reply):
        if (reply.get('build') != BUILD or reply.get('protocol') != 2
                or reply.get('readonly_servo_tuning') is not True
                or reply.get('max_step_ticks') != 10 or reply.get('max_from_start_ticks') != 32
                or reply.get('startup_hold') is not True or reply.get('homing') is not False
                or reply.get('home_active') is not False
                or reply.get('state') not in {'ready', 'fault', 'released'}
                or not integer(reply.get('bus_writes'), 0, 4294967295)):
            raise RuntimeError('Idle diagnostic firmware with original motion limits required')

    try:
        initial = query(510)
        capabilities(initial)
        writes = initial['bus_writes']
        result = dict(created_utc=datetime.now(timezone.utc).isoformat(), build=BUILD,
                      initial_state=initial['state'], initial_reason=initial.get('reason'),
                      bus_writes_before=writes, servos=[], command_counts=counts,
                      host_servo_write_commands=0, transport_closed=False)
        fields = {'p_raw': (0, 255), 'd_raw': (0, 255), 'i_raw': (0, 255),
                  'deadband_cw_ticks': (0, 255), 'deadband_ccw_ticks': (0, 255),
                  'acceleration_raw': (0, 255), 'goal_speed_ticks_s': (0, 65535),
                  'position_ticks': (0, 4095), 'goal_ticks': (0, 4095),
                  'torque_enabled_raw': (0, 1), 'torque_limit_raw': (0, 1000),
                  'load_raw_signed': (-1023, 1023), 'current_raw_signed': (-32767, 32767),
                  'status_error_bits': (0, 0), 'temperature_c': (0, 255),
                  'mode_raw': (0, 255), 'speed_steps_s': (-32767, 32767), 'moving_raw': (0, 1)}
        for servo_id in IDS:
            reply = query(511, id=servo_id)
            if (not integer(reply.get('id'), servo_id, servo_id)
                    or not integer(reply.get('model_raw'), 777, 777)
                    or reply.get('readonly') is not True
                    or not integer(reply.get('bus_writes'), writes, writes)):
                raise RuntimeError('Servo identity or read-only write-count verification failed')
            for key, (low, high) in fields.items():
                if not integer(reply.get(key), low, high):
                    raise RuntimeError('Invalid tuning register field: ' + key)
            raw = reply.get('registers_21_30')
            if (not isinstance(raw, list) or len(raw) != 10
                    or not all(integer(value, 0, 255) for value in raw)
                    or any(reply[key] != raw[index] for key, index in
                           [('p_raw', 0), ('d_raw', 1), ('i_raw', 2),
                            ('deadband_cw_ticks', 5), ('deadband_ccw_ticks', 6)])):
                raise RuntimeError('Raw and decoded tuning registers disagree')
            voltage = reply.get('voltage_v')
            if type(voltage) not in (int, float) or not math.isfinite(voltage) or not 0 <= voltage <= 25.5:
                raise RuntimeError('Invalid voltage feedback')
            # An explicit field list prevents control tokens/sessions leaking into reports.
            public = {key: reply[key] for key in fields}
            public.update(id=servo_id, model_raw=777, voltage_v=voltage, registers_21_30=raw)
            result['servos'].append(public)
        final = query(510)
        capabilities(final)
        if final['bus_writes'] != writes:
            raise RuntimeError('Servo writes changed during read-only diagnostics')
        result.update(final_state=final['state'], final_reason=final.get('reason'),
                      bus_writes_after=final['bus_writes'])
    finally:
        link.close()
    result['transport_closed'] = True
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--port', default='COM3')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; use a new evidence file')
    from deploy_diagnostics import workbench_idle
    workbench_idle()
    sys.path.insert(0, str(APP))
    from backend.transport import SerialLink
    profile = json.loads((APP/'profiles/robot.json').read_text(encoding='utf-8'))
    result = collect(SerialLink(args.port, profile))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
