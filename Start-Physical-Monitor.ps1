# Physical-session shortcut to the same monitor used by local and remote simulation.
param(
    [string]$SessionDirectory = '',
    [string]$Distro = 'Ubuntu-24.04',
    [string]$R1Address = '',
    [switch]$OpenTask2B = $true,
    [switch]$Stop
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/deployment/r1-settings.ps1')  # R1 address/ports from config/deployment.yaml
if (-not $R1Address) { $R1Address = $R1Settings.host }
if (-not $Stop -and -not $SessionDirectory) {
    $latest = Join-Path $PSScriptRoot 'runtime/latest-physical-session.json'
    if (-not (Test-Path -LiteralPath $latest)) { throw 'Specify -SessionDirectory; no physical session record exists.' }
    $SessionDirectory = (Get-Content -LiteralPath $latest -Raw | ConvertFrom-Json).directory
}
& "$PSScriptRoot/Start-Mission-Monitor.ps1" -SessionDirectory $SessionDirectory -Distro $Distro `
    -R1Address $R1Address -Physical -OpenTask2B:$OpenTask2B -Stop:$Stop
