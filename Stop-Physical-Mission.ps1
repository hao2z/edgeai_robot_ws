# Stop task ownership before robot processes; retain logs and the R1 router.
param(
    [string]$Session = '',
    [string[]]$Robots = @('all'),
    [string]$Distro = 'Ubuntu-24.04',
    [switch]$KeepHardware = $true
)
$ErrorActionPreference = 'Stop'
if (-not $Session) {
    $latest = Join-Path $PSScriptRoot 'runtime/latest-physical-session.json'
    if (-not (Test-Path -LiteralPath $latest)) { throw 'Specify -Session; no physical session record exists.' }
    $record = Get-Content -LiteralPath $latest -Raw | ConvertFrom-Json
    $Session = $record.session
    if (-not $PSBoundParameters.ContainsKey('Robots')) { $Robots = @($record.robots) }
}
$failures = @()
# Continue local shutdown even if the R1 administration channel is unavailable.
try { & "$PSScriptRoot/R1-Coordinator.ps1" Stop -Session $Session } catch { $failures += "R1 task: $_" }
try { & "$PSScriptRoot/Start-Robot-Services.ps1" -Action Stop -Robots $Robots } catch { $failures += "Robot services: $_" }
if (-not $KeepHardware) {
    try { & "$PSScriptRoot/Start-Robots.ps1" -Action Stop -Robots $Robots } catch { $failures += "Hardware: $_" }
}
try { & "$PSScriptRoot/Start-Physical-Monitor.ps1" -Stop -Distro $Distro } catch { $failures += "Monitor: $_" }
if ($failures.Count) { throw ($failures -join "`n") }
Write-Output "Physical mission stopped: $Session. Logs retained; R1 bridge and inference remain independent."
