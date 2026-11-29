$ErrorActionPreference = 'Stop'
$packageRoot = 'D:\arms\work\robot_control\official-range-1.0.13'
$release = Join-Path $packageRoot 'release\ArmStudio'
$current = 'D:\arms\outputs\robot_control\Arm-Studio-1.0\dist\ArmStudio'
$staging = 'D:\arms\outputs\robot_control\Arm-Studio-1.0\dist\ArmStudio-stage-1.0.13'
$backup = Join-Path $packageRoot 'installed-before-1.0.13'
foreach ($target in @($release, $current, $staging, $backup)) {
    if (-not [IO.Path]::GetFullPath($target).StartsWith('D:\arms\', [StringComparison]::OrdinalIgnoreCase)) {
        throw 'Deployment path is outside the intended workspace'
    }
}
if ((Test-Path -LiteralPath $staging) -or (Test-Path -LiteralPath $backup)) {
    throw 'Staging or backup already exists; inspect before continuing'
}
if (-not (Test-Path -LiteralPath "$release\ArmStudio.exe")) { throw 'Release executable missing' }
$evidence = Get-Content -LiteralPath 'D:\arms\releases\validation\official-range-1.0.13\release-acceptance.json' -Raw | ConvertFrom-Json
if ($evidence.version -ne '1.0.13' -or $evidence.passed -ne $true -or
    $evidence.executable_sha256 -ne (Get-FileHash -LiteralPath "$release\ArmStudio.exe").Hash.ToLowerInvariant()) {
    throw 'Release acceptance or executable hash is invalid'
}
$knownProcesses = @(Get-CimInstance Win32_Process | Where-Object { $_.ExecutablePath -eq "$current\ArmStudio.exe" })
if ($knownProcesses.Count -gt 1) { throw 'Multiple installed processes; no process was stopped' }
$initialRecord = Join-Path $current 'data\initial-position-hardware.json'
$initialHash = (Get-FileHash -LiteralPath $initialRecord).Hash
$bootstrap = $null
if ($knownProcesses.Count -eq 1) {
    $bootstrap = (Invoke-RestMethod 'http://127.0.0.1:8766/api/bootstrap').result
    $state = $bootstrap.status
    if ($state.version -ne '1.0.12' -or $state.control.connected -or $state.control.session_id -or
        $state.control.mode -ne 'simulation' -or $state.control.continuous.active -or $state.control.continuous.stopping -or $state.control.execution.running -or $state.control.busy -or $state.camera.running -or @($state.jobs).Count -gt 0) {
        throw 'Expected idle 1.0.12 without devices or control jobs'
    }
} else {
    $listeners = @(Get-NetTCPConnection -LocalPort 8766 -State Listen -ErrorAction SilentlyContinue)
    if ($listeners.Count) { throw 'Control port has an unknown owner; no process was stopped' }
}
New-Item -ItemType Directory -Path $staging | Out-Null
Get-ChildItem -LiteralPath $release -Force | Where-Object Name -ne 'data' |
    ForEach-Object { Copy-Item -LiteralPath $_.FullName -Destination $staging -Recurse }
Get-ChildItem -LiteralPath $release -File -Recurse | Where-Object { -not $_.FullName.StartsWith("$release\data\") } |
    ForEach-Object {
        $relative = $_.FullName.Substring($release.Length + 1)
        if ((Get-FileHash -LiteralPath $_.FullName).Hash -ne (Get-FileHash -LiteralPath (Join-Path $staging $relative)).Hash) {
            throw 'Staged package content hash mismatch'
        }
    }
if ($bootstrap) {
    $state=(Invoke-RestMethod 'http://127.0.0.1:8766/api/status').result
    if ($state.version -ne '1.0.12' -or $state.control.mode -ne 'simulation' -or $state.control.connected -or
        $state.control.session_id -or $state.control.busy -or $state.control.execution.running -or $state.control.continuous.active -or
        $state.control.continuous.stopping -or $state.camera.running -or @($state.jobs).Count -gt 0) {throw 'Workbench became active'}
    $reply = Invoke-RestMethod 'http://127.0.0.1:8766/api/shutdown' -Method Post -ContentType 'application/json' -Headers @{'X-Arm-Token'=$bootstrap.token} -Body '{}'
    if ($reply.ok -ne $true) { throw 'Workbench refused normal shutdown' }
    $oldProcess = Get-Process -Id $knownProcesses[0].ProcessId -ErrorAction SilentlyContinue
    if ($oldProcess -and -not $oldProcess.WaitForExit(10000)) {
        throw 'Old process did not exit; installation stopped before moving files'
    }
}
$preserved = @{}
foreach ($folder in @('data', 'profiles')) {
    Get-ChildItem -LiteralPath (Join-Path $current $folder) -File -Recurse |
        Where-Object Name -ne 'runtime.json' | ForEach-Object {
            $relative = $_.FullName.Substring($current.Length + 1)
            $preserved[$relative] = (Get-FileHash -LiteralPath $_.FullName).Hash
        }
}
foreach ($folder in @('data', 'profiles')) {
    if (Test-Path -LiteralPath "$current\$folder") {
        New-Item -ItemType Directory -Path "$staging\$folder" -Force | Out-Null
        Get-ChildItem -LiteralPath "$current\$folder" -Force | Where-Object Name -ne 'runtime.json' |
            ForEach-Object { Copy-Item -LiteralPath $_.FullName -Destination "$staging\$folder" -Recurse -Force }
    }
}
# Absolute targets above were checked inside D:\arms. Preserve the old install.
Move-Item -LiteralPath $current -Destination $backup
Move-Item -LiteralPath $staging -Destination $current
Start-Process -FilePath "$current\ArmStudio.exe" -ArgumentList '--no-browser' -WorkingDirectory $current -WindowStyle Hidden
$verified = $false
for ($attempt = 0; $attempt -lt 30; $attempt++) {
    Start-Sleep -Milliseconds 300
    try {
        $newState = (Invoke-RestMethod 'http://127.0.0.1:8766/api/status' -TimeoutSec 2).result
        if ($newState.version -eq '1.0.13' -and -not $newState.control.connected -and
            $newState.control.mode -eq 'simulation' -and -not $newState.camera.running) {
            $verified = $true
            break
        }
    } catch { }
}
if (-not $verified) { throw 'Installed executable did not confirm idle simulation version 1.0.13' }
$actual = @(Get-CimInstance Win32_Process | Where-Object { $_.ExecutablePath -eq "$current\ArmStudio.exe" })
if ($actual.Count -ne 1) { throw 'Running executable path is not unique' }
if ((Get-FileHash -LiteralPath $initialRecord).Hash -ne $initialHash) { throw 'Saved initial pose changed during installation' }
$report = [pscustomobject]@{
    initial_pose_preserved=$true
    initial_pose_sha256=$initialHash.ToLowerInvariant()
    version=$newState.version
    process_id=$actual[0].ProcessId
    path=$actual[0].ExecutablePath
    backup=$backup
    mode=$newState.control.mode
    connected=$newState.control.connected
    camera_running=$newState.camera.running
    executable_sha256=(Get-FileHash -LiteralPath "$current\ArmStudio.exe").Hash.ToLowerInvariant()
    hardware_accessed=$false
}
$preservedReport = @()
foreach ($relative in $preserved.Keys) {
    $afterHash = (Get-FileHash -LiteralPath (Join-Path $current $relative)).Hash
    if ($afterHash -ne $preserved[$relative]) { throw ('Preserved data mismatch: ' + $relative) }
    $preservedReport += [pscustomobject]@{file=$relative;sha256=$afterHash.ToLowerInvariant();preserved=$true}
}
$preservedReport | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $packageRoot 'data-preservation.json') -Encoding UTF8
$report | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $packageRoot 'installed.json') -Encoding UTF8
$report | ConvertTo-Json
