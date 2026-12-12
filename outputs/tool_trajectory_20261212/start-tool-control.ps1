$ErrorActionPreference = 'Stop'
$toolPython = 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe'
$toolApp = Join-Path (Split-Path $PSScriptRoot -Parent) 'angle_control_20261211'
& $toolPython (Join-Path $toolApp 'main.py') --config (Join-Path $toolApp 'config/tool-trajectory.json') gui
exit $LASTEXITCODE
