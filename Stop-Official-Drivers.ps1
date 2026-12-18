# Stop organizer-started hardware stacks (robot_start.sh not launched by us) over SSH.
# SIGTERM to the launcher only; its own trap stops all module groups. Never SIGKILL.
#   .\Stop-Official-Drivers.ps1 -Robots robot4            # stop on happy
#   .\Stop-Official-Drivers.ps1 -DryRun                   # show what would be stopped on all four
#   .\Stop-Official-Drivers.ps1 -Robots robot4 -Orphans   # also TERM modules left without a launcher
# Afterwards: .\Start-Robots.ps1 -Robots <robot>
param(
    [string[]]$Robots = @('robot1', 'robot2', 'robot3', 'robot4'),
    [switch]$DryRun,
    [switch]$Orphans
)
$ErrorActionPreference = 'Stop'
$hosts = Get-Content -Raw (Join-Path $PSScriptRoot 'config/robot_hosts.json') | ConvertFrom-Json
$payload = Get-Content -Raw (Join-Path $PSScriptRoot 'scripts/deployment/stop_foreign_stack.py')
$failed = @()
foreach ($robot in $Robots) {
    $hostInfo = $hosts.$robot
    if (-not $hostInfo) { Write-Host "[$robot] unknown robot" -ForegroundColor Red; $failed += $robot; continue }
    $remote = "python3 - $($hostInfo.username)"
    if ($DryRun) { $remote += ' --dry-run' }
    if ($Orphans) { $remote += ' --orphans' }
    # ~/.ssh/config alias robotN carries key and current IP.
    $output = $payload | ssh -o BatchMode=yes -o ConnectTimeout=8 $robot $remote
    $code = $LASTEXITCODE
    try { $result = ($output | Out-String) | ConvertFrom-Json } catch { $result = $null }
    if (-not $result) {
        Write-Host "[$robot/$($hostInfo.name)] FAIL ssh exit $code" -ForegroundColor Red
        if ($output) { Write-Host ($output | Out-String) }
        $failed += $robot; continue
    }
    $left = @($result.after) | Where-Object { $_ } | ForEach-Object { "$($_.kind):$($_.pid)" }
    $before = @($result.before) | Where-Object { $_ } | ForEach-Object { "$($_.kind):$($_.pid)" }
    $line = "[$robot/$($hostInfo.name)] $($result.operation)"
    switch ($result.operation) {
        'dry_run' {
            Write-Host "$line running=[$($before -join ' ')] would_signal_launchers=[$($result.would_signal.launchers -join ' ')] orphan_pgids=[$($result.would_signal.orphan_pgids -join ' ')]" -ForegroundColor Cyan
        }
        'stopped' { Write-Host "$line launchers=[$($result.signalled.launchers -join ' ')] orphan_pgids=[$($result.signalled.orphan_pgids -join ' ')]" -ForegroundColor Green }
        'already_stopped' { Write-Host "$line" -ForegroundColor Green }
        'owned_running' {
            Write-Host "$line launcher $($result.owned_launcher) is ours; use .\Start-Robots.ps1 -Action Stop -Robots $robot" -ForegroundColor Yellow
        }
        'orphans_left' {
            Write-Host "$line no launcher, modules left=[$($left -join ' ')]; inspect, then rerun with -Orphans" -ForegroundColor Yellow
            $failed += $robot
        }
        default {
            Write-Host "$line left=[$($left -join ' ')]; inspect before restarting, do not SIGKILL motors blindly" -ForegroundColor Red
            $failed += $robot
        }
    }
}
if ($failed) { Write-Host "Incomplete: $($failed -join ', ')" -ForegroundColor Red; exit 1 }
Write-Host 'Done. Confirm wheels are stopped, then .\Start-Robots.ps1 -Robots <robot>' -ForegroundColor Green
