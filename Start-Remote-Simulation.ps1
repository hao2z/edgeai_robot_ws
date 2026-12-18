param(
    [ValidateSet('simple', 'midterm', 'competition', 'rooms', 'obstacle_rooms')][string]$Arena = 'competition',
    [ValidateSet('performance','debug')][string]$Profile = 'performance',
    [ValidateRange(30,3600)][int]$Duration = 3600,
    [string]$Distro = 'Ubuntu-24.04',
    [string]$R1Address = '',
    [switch]$Gui = $true,
    [switch]$Rviz = $true,
    [switch]$ActivityMonitor = $true,
    [switch]$Task2BInteractive = $true,
    [switch]$Images,
    [switch]$Costmaps,
    [switch]$NoDeploy,
    [switch]$Wait
)
# These defaults are the quick-edit remote experiment entry. Inference is separate.
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/deployment/r1-settings.ps1')  # R1 address/ports from config/deployment.yaml
if (-not $R1Address) { $R1Address = $R1Settings.host }
& "$PSScriptRoot/R1-Simulation.ps1" Start -Arena $Arena -Profile $Profile -Duration $Duration `
    -Distro $Distro -R1Address $R1Address -Gui:$Gui -Monitor:$Rviz -ActivityMonitor:$ActivityMonitor `
    -Images:$Images -Costmaps:$Costmaps -NoDeploy:$NoDeploy -Task2BInteractive:$Task2BInteractive -Wait:$Wait
