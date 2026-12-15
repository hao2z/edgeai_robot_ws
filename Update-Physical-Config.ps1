# Push changed rescue/dispatch/search settings into the running physical session
# and optionally continue a stage. Robots, hardware, localization, the map and
# found targets are kept; nothing is redeployed or restarted except, when
# needed, the R1 mission coordinator itself (operator mode, from its checkpoint).
#
#   .\Update-Physical-Config.ps1                    # upload changed settings only
#   .\Update-Physical-Config.ps1 -Stage rescue      # ... then rerun rescue
#   .\Update-Physical-Config.ps1 -Stage rescue -Restart   # force a coordinator restart first
#
# Hot-updatable: rescue-config.yaml, cooperative-rescue-config.yaml,
# target-search-config.yaml, R1's nav2-runtime.yaml (rescue footprint/goal
# tolerance), and dispatch/timeout keys of mission-runtime.json (these restart
# the coordinator). Robot Nav2 parameters apply only in the next session.
# Code changes still need deployment (fast sync when only Python/configs changed).
param(
    [string]$Scene = (Join-Path $PSScriptRoot 'config/arenas/real_test.yaml'),
    [string]$SessionDirectory,
    [ValidateSet('none','target_search','rescue','task2b')][string]$Stage = 'none',
    [switch]$Restart,
    [string]$Distro = 'Ubuntu-24.04'
)
$ErrorActionPreference = 'Stop'
if (-not $SessionDirectory) {
    $SessionDirectory = (Get-Content (Join-Path $PSScriptRoot 'runtime/latest-session.txt') -Raw).Trim()
}
$sessionPath = (Resolve-Path -LiteralPath $SessionDirectory).Path
$session = Split-Path $sessionPath -Leaf
$sceneLinux = (& wsl -d $Distro --exec wslpath -a -u (Resolve-Path -LiteralPath $Scene).Path).Trim()
$sessionLinux = (& wsl -d $Distro --exec wslpath -a -u $sessionPath).Trim()
$payload = Join-Path $PSScriptRoot "runtime/config-update-$session.json"
$payloadLinux = (& wsl -d $Distro --exec wslpath -a -u (Join-Path $PSScriptRoot 'runtime')).Trim() + "/config-update-$session.json"
Write-Output "Session: $session"
$text = & wsl -d $Distro --cd $PSScriptRoot --exec bash scripts/ros/ros-command.sh python3 scripts/deployment/session_update_payload.py `
    --scene $sceneLinux --session-dir $sessionLinux --output $payloadLinux
if ($LASTEXITCODE -ne 0) { throw 'Could not regenerate session resources; nothing was uploaded.' }
$summary = ($text | Select-Object -Last 1) | ConvertFrom-Json
$changed = @($summary.files) + @($summary.runtime_keys | ForEach-Object { "mission-runtime.json:$_" })
if ($changed.Count -eq 0) {
    Write-Output 'No hot-updatable setting changed.'
} else {
    Write-Output ("Changed: " + ($changed -join ', '))
    $result = & "$PSScriptRoot/R1-Coordinator.ps1" UpdateResources -Session $session -PayloadFile $payload
    Write-Output "R1: $result"
    & wsl -d $Distro --cd $PSScriptRoot --exec bash scripts/ros/ros-command.sh python3 scripts/deployment/session_update_payload.py `
        --session-dir $sessionLinux --commit $payloadLinux | Out-Null
    if ($LASTEXITCODE -ne 0) { Write-Warning 'R1 updated, but the local session copy was not refreshed.' }
    if ($summary.robot_navigation_changed) {
        Write-Output 'Note: robot Nav2 parameters changed; robots apply them in the next session (R1 rescue scheduling uses them now).'
    }
}
function Get-StageStatus {
    try { return (& "$PSScriptRoot/R1-Coordinator.ps1" Stage -Session $session -Stage status) | ConvertFrom-Json }
    catch { return [pscustomobject]@{ error = "$_" } }
}
$status = Get-StageStatus
$ended = "$($status.error)" -match 'Mission has ended'
if ($Restart -or $summary.restart_required -or ($ended -and $Stage -ne 'none')) {
    $why = if ($Restart) { 'requested' } elseif ($summary.restart_required) { 'dispatch/timeout settings changed' } else { 'mission had ended' }
    Write-Output "Restarting the R1 mission coordinator in operator mode ($why)..."
    & "$PSScriptRoot/R1-Coordinator.ps1" Stage -Session $session -Stage restart | Out-Null
    $deadline = (Get-Date).AddSeconds(90)
    do {
        Start-Sleep -Milliseconds 1000
        $status = Get-StageStatus
        if ((Get-Date) -gt $deadline) { throw "Coordinator did not reach operator mode: $($status | ConvertTo-Json -Compress)" }
    } while ($status.phase -ne 'WAITING_FOR_OPERATOR_STAGE')
    Write-Output 'Coordinator restarted; checkpointed localization, targets and rescue results kept.'
} elseif ($ended) {
    Write-Output 'Mission has ended; pass -Stage to restart the coordinator and continue.'
}
if ($Stage -ne 'none') {
    $started = & "$PSScriptRoot/R1-Coordinator.ps1" Stage -Session $session -Stage $Stage
    Write-Output "Stage ${Stage}: $started"
}
