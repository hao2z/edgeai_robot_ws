param(
    [string]$Distro = 'Ubuntu-24.04',
    [switch]$FetchResults
)
$ErrorActionPreference = 'Stop'
# Detach local monitors, stop remote workers/container, retain remote results.
# Full download is optional because large recordings can take much longer than stopping.
# Preserves source, build cache, credentials, the live coordinator and inference.
& "$PSScriptRoot/R1-Simulation.ps1" Stop -Distro $Distro -FetchResults:$FetchResults
