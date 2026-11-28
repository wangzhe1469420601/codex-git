"""A browser-test server with fake servos. It cannot open serial hardware."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import json
import tempfile
from http.server import ThreadingHTTPServer
from app import Application, handler_for
from backend.transport import FirmwareClient
from test_startup_recovery import StartupLink

ROOT = Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory(prefix='arm-studio-browser-test-') as temporary:
    application = Application(Path(temporary), ROOT)
    arrival = '--arrival-fault' in sys.argv
    if arrival:
        from test_arrival_probe import ArrivalLink
        board = ArrivalLink()
        board.value.update(state='ready', reason='', paused=False)
        for motor in board.value['servos']:
            motor['goal_ticks'] = motor['position_ticks']
    else:
        board = StartupLink()
    def factory(port, profile):
        board.closed = False
        return FirmwareClient(board)
    application.control.client_factory = factory
    application.control.command('mode', {'mode': 'hardware'})
    if arrival:
        active = application.control.command('begin', {'owner': 'manual', 'workspace_clear': True, 'stop_ready': True})
        board.value.update(state='fault', reason='arrival_timeout_no_retry', paused=True)
        board.value['servos'][0]['goal_ticks'] -= 10
        application.control.command('refresh', {'session_id': active['session_id']})
    else:
        application.control.command('diagnose', {})
    server = ThreadingHTTPServer(('127.0.0.1', 8771), handler_for(application))
    print('Fake-hardware browser fixture: http://127.0.0.1:8771/', flush=True)
    try:
        server.serve_forever()
    finally:
        application.close()
        server.server_close()
        report = {'fake_hardware': True, 'commands': [item['T'] for item in board.calls],
                  'closed': board.closed, 'torque_enabled': all(m['torque_enabled_raw'] == 1 for m in board.value['servos'])}
        evidence = 'arrival-fault-fix' if arrival else 'manual-control-fix'
        (ROOT/'evidence'/evidence/'browser-fixture.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
