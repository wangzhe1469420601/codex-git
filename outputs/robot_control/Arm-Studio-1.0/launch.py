"""Select a known installed runtime; do not install or change system settings."""
from pathlib import Path
import json
import os
import subprocess
import sys
import urllib.request
import webbrowser
ROOT=Path(__file__).resolve().parent
for runtime in (ROOT/'data/runtime.json', ROOT/'dist/ArmStudio/data/runtime.json'):
    try:
        state=json.loads(runtime.read_text(encoding='utf-8'))
        if state.get('running'):
            with urllib.request.urlopen(state['url']+'/api/status',timeout=2) as response:
                if json.load(response).get('ok'):
                    webbrowser.open(state['url']);raise SystemExit(0)
    except (OSError,ValueError,KeyError):
        pass
exe=ROOT/'dist/ArmStudio/ArmStudio.exe'
if exe.is_file():
    subprocess.Popen([str(exe),'--open'],cwd=ROOT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0));raise SystemExit(0)
candidates=[ROOT/'.venv/Scripts/python.exe',Path(r'D:\orbbec-gemini2\.venv\Scripts\python.exe'),Path(sys.executable)]
for candidate in candidates:
    if candidate.is_file():
        check=subprocess.run([str(candidate),'-c','import numpy,cv2,serial'],capture_output=True,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        if check.returncode==0:
            subprocess.Popen([str(candidate),str(ROOT/'app.py'),'--open'],cwd=ROOT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0));raise SystemExit(0)
raise SystemExit('No compatible Python runtime. Install requirements.txt into this program .venv.')
