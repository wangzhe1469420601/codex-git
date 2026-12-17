param(
    [string]$SerialPort = "COM3",
    [int]$ServicePort = 8765,
    [switch]$Standby,
    [string]$VenvPath = "D:\arm-rebuild-20261129\.venv"
)

$ErrorActionPreference = "Stop"
$project = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$config = Join-Path $VenvPath "pyvenv.cfg"
if (-not (Test-Path -LiteralPath $config)) {
    throw "venv_not_found: $VenvPath"
}
$homeLine = Get-Content -LiteralPath $config | Where-Object { $_ -match '^home\s*=' } | Select-Object -First 1
if (-not $homeLine) {
    throw "venv_home_not_found: $config"
}
$pythonHome = ($homeLine -replace '^home\s*=\s*', '').Trim()
$python = Join-Path $pythonHome "python.exe"
$sitePackages = Join-Path $VenvPath "Lib\site-packages"
if (-not (Test-Path -LiteralPath $python) -or -not (Test-Path -LiteralPath $sitePackages)) {
    throw "python_runtime_not_found: $python"
}

# Windows venv python.exe is a redirector that leaves a second Python process
# with the same command line. Use the base interpreter with the venv packages
# on PYTHONPATH so one manual backend owns the serial chain.
$env:PYTHONPATH = "$sitePackages;$project"
$options = @()
if ($Standby) { $options += "--standby" }
& $python -m arm2.cli serve `
    --backend manual `
    --manual $SerialPort `
    --port $ServicePort `
    --confirm `
    --workspace-clear `
    --physical-stop-ready `
    --full-range @options
exit $LASTEXITCODE
