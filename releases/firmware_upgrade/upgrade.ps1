[CmdletBinding()]
param(
    [ValidateSet('Plan', 'Run', 'Verify', 'Status')]
    [string]$Action = 'Plan',
    [string]$Release,
    [string]$RunDir,
    [switch]$PreparedUsbOnly,
    [switch]$AcknowledgePowerReturnMotion,
    [switch]$FullBackupRead
)

$ErrorActionPreference = 'Stop'
$upgradePython = 'D:/orbbec-gemini2/.venv/Scripts/python.exe'
if (-not (Test-Path -LiteralPath $upgradePython -PathType Leaf)) {
    throw 'Project Python interpreter was not found.'
}
$upgradeArgs = @('-X', 'utf8', '-B', (Join-Path $PSScriptRoot 'upgrade.py'), $Action.ToLowerInvariant())
if ($Release) { $upgradeArgs += @('--release', $Release) }
if ($RunDir) { $upgradeArgs += @('--run-dir', $RunDir) }
if ($PreparedUsbOnly) { $upgradeArgs += '--prepared-usb-only' }
if ($AcknowledgePowerReturnMotion) { $upgradeArgs += '--acknowledge-power-return-motion' }
if ($FullBackupRead) { $upgradeArgs += '--full-backup-read' }
& $upgradePython @upgradeArgs
exit $LASTEXITCODE
