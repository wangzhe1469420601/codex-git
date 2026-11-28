"""Standalone bounded diagnostics: open once, query once, close in finally."""
import argparse
import json
from pathlib import Path
import sys
from backend.control import ControlService

def main():
    parser=argparse.ArgumentParser(description="One-shot servo connectivity check; no motion or torque writes")
    parser.add_argument('--mode',choices=['simulation','hardware'],default='simulation')
    parser.add_argument('--port',default='COM3')
    args=parser.parse_args()
    service=ControlService(Path(__file__).resolve().parent)
    try:
        service.command('mode',{'mode':args.mode,'port':args.port})
        print(json.dumps(service.command('diagnose',{}),ensure_ascii=False,indent=2))
    finally:
        service.shutdown()
if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    try:main()
    except Exception as exc:
        print(json.dumps({'ok':False,'error':str(exc)},ensure_ascii=False),file=sys.stderr)
        raise SystemExit(1)
