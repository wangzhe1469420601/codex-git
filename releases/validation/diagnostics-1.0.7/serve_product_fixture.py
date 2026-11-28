"""Production HTTP app with a temporary simulation root and device guards."""
import json
from pathlib import Path
import sys
import tempfile
from http.server import ThreadingHTTPServer
from unittest.mock import patch

APP = Path(r"D:\arms\outputs\robot_control\Arm-Studio-1.0")
sys.path.insert(0, str(APP))
from app import Application, handler_for


def blocked(*args, **kwargs):
    raise RuntimeError("Physical devices are disabled in product integration tests")


with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as temp:
    with patch("serial.Serial", side_effect=blocked):
        application = Application(Path(temp), APP)
        application.control.client_factory = blocked
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler_for(application))
        print(json.dumps({"port": server.server_address[1], "hardware_access": False}), flush=True)
        try:
            server.serve_forever(poll_interval=.1)
        finally:
            application.close()
            server.server_close()
