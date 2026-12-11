"""Select a known installed runtime; do not install or change system settings."""
from pathlib import Path
import json
import os
import subprocess
import sys
import urllib.request
import webbrowser
ROOT=Path(__file__).resolve().parent
from studio_version import VERSION
for runtime in (ROOT/'data/runtime.json',):
    try:
        state=json.loads(runtime.read_text(encoding='utf-8'))
        if state.get('running'):
            with urllib.request.urlopen(state['url']+'/api/status',timeout=2) as response:
                reply=json.load(response)
                if reply.get('ok') and reply.get('result',{}).get('version')==VERSION:
                    webbrowser.open(state['url']);raise SystemExit(0)
    except (OSError,ValueError,KeyError):
        pass
candidates=[ROOT/'.venv/Scripts/python.exe',Path(r'D:\arm-rebuild-20261129\.venv\Scripts\python.exe'),Path(r'D:\orbbec-gemini2\.venv\Scripts\python.exe'),Path(sys.executable)]
for candidate in candidates:
    if candidate.is_file():
        check=subprocess.run([str(candidate),'-c','import numpy,cv2,serial'],capture_output=True,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        if check.returncode==0:
            subprocess.Popen([str(candidate),str(ROOT/'app.py'),'--open'],cwd=ROOT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0));raise SystemExit(0)
raise SystemExit('No compatible Python runtime. Install requirements.txt into this program .venv.')
