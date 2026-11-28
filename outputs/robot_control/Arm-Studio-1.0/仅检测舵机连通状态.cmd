@echo off
cd /d "%~dp0"
"D:\orbbec-gemini2\.venv\Scripts\python.exe" diagnose_servos.py --mode hardware --port COM3
pause
