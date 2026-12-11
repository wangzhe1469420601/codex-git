[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$anglePython = 'D:\arm-rebuild-20261129\.venv\Scripts\pythonw.exe'
if (-not (Test-Path -LiteralPath $anglePython -PathType Leaf)) { throw 'Existing D-drive Python interpreter is missing.' }
$angleScript = Join-Path $PSScriptRoot 'main.py'
Start-Process -FilePath $anglePython -ArgumentList @('"' + $angleScript + '"', 'gui') -WorkingDirectory $PSScriptRoot
