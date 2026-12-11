"""Disposable browser fixture; serial and live-camera access are forbidden."""
from http.server import ThreadingHTTPServer
from pathlib import Path
import shutil
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from app import Application, handler_for


def forbidden(*args,**kwargs):
    raise RuntimeError('Hardware access is disabled in this offline fixture')


if __name__=='__main__':
    with tempfile.TemporaryDirectory(prefix='arm-angle-offline-') as directory:
        root=Path(directory)
        shutil.copytree(ROOT/'profiles',root/'profiles')
        application=Application(root,ROOT)
        application.control.client_factory=forbidden
        original_camera=application.camera.command
        def camera_command(action,payload):
            if action=='start' and payload.get('mode')=='live':
                forbidden()
            return original_camera(action,payload)
        application.camera.command=camera_command
        server=ThreadingHTTPServer(('127.0.0.1',8878),handler_for(application))
        print('Offline browser fixture: http://127.0.0.1:8878',flush=True)
        try:
            server.serve_forever(poll_interval=.1)
        finally:
            application.close()
            server.server_close()
