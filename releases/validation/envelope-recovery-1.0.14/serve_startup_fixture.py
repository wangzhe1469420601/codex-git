"""Production page/HTTP/service with actual native firmware and a dynamic fake bus."""
import json
from pathlib import Path
import sys
import tempfile
from http.server import ThreadingHTTPServer
from unittest.mock import patch
from native_link import Emulator
APP=Path('D:/arms/outputs/robot_control/Arm-Studio-1.0');sys.path.insert(0,str(APP))
from app import Application,handler_for
from backend.transport import FirmwareClient

with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as temp:
    with patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden')):
        board=Emulator(Path(__file__).parent/'native_protocol_previous.exe' if '--old-board' in sys.argv else None);board.fields['rate']=10;board.advance_ms=2200
        if '--envelope-failure' in sys.argv:board.fields.update(envelope_failure=True,rate=100)
        if '--observed-start' in sys.argv:board.fields['observed_start']=True
        if '--health-pulse' in sys.argv:board.fields.update(health_pulse=True,rate=100)
        if '--field-failure' in sys.argv:board.fields.update(field_failure=True,rate=100)
        if '--arrival-residual' in sys.argv:board.fields['arrival_residual']=True
        if '--waiting-power' in sys.argv:board.fields['power_mv']=0
        application=Application(Path(temp),APP)
        reference=json.loads((APP/'data/initial-position-hardware.json').read_text(encoding='utf-8'))
        reference['positions']['1']+=1;reference['angles']['gripper']+=360/4096
        (Path(temp)/'data/initial-position-hardware.json').write_text(json.dumps(reference),encoding='utf-8')
        application.control.client_factory=lambda *_:FirmwareClient(board.link())
        application.control.command('mode',{'mode':'hardware'})
        server=ThreadingHTTPServer(('127.0.0.1',0),handler_for(application))
        print(json.dumps(dict(port=server.server_address[1],hardware_access=False)),flush=True)
        try:server.serve_forever(poll_interval=.1)
        finally:
            application.close();server.server_close();board.close()
            (Path(__file__).parent/'startup-product-commands.json').write_text(json.dumps(dict(commands=board.commands,history=board.history,hardware_access=False),indent=2),encoding='utf-8')
