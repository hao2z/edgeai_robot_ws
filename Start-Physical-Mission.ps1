# Physical integrated mission; uses the same prepared task trees and R1 coordinator as simulation.
param(
    [string]$Scene = (Join-Path $PSScriptRoot 'config/arenas/real_test.yaml'),
    [string]$Distro = 'Ubuntu-24.04',
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$Session,
    [switch]$NoDeploy,
    [switch]$StartHardware = $true,
    [switch]$OpenTask2B = $true
)
$ErrorActionPreference = 'Stop'
$sceneConfig = (Resolve-Path -LiteralPath $Scene).Path
# Prepare only: no Gazebo, simulated sensors, simulated odometry or /clock.
$rootLinux = (& wsl -d $Distro --exec wslpath -a -u $PSScriptRoot).Trim()
if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve repository path in WSL.' }
$sceneLinux = (& wsl -d $Distro --exec wslpath -a -u $sceneConfig).Trim()
if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve scene path in WSL.' }
$env:EDGEAI_WSL_DISTRO = $Distro
# Services prepare the same session and transfer its resources to the session owner.
# Read the scene name and fleet without starting any runtime nodes.
$metadata = & wsl -d $Distro --cd $PSScriptRoot --exec bash scripts/ros/ros-command.sh python3 scripts/deployment/physical_config.py $sceneLinux
if ($LASTEXITCODE -ne 0) { throw 'Cannot read physical scene.' }
$sceneInfo = $metadata | ConvertFrom-Json
$robots = @($sceneInfo.robots)
if (-not $Session) { $Session = 'physical-'+(Get-Date -Format 'yyyyMMdd-HHmmss-fff') }
$session = $Session
if ($session -notmatch '^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$') { throw 'Invalid physical session name.' }
$sshOptions = @('-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10')
$domainText = $sceneInfo.domain
if ($LASTEXITCODE -ne 0) { throw 'Cannot read coordinator domain.' }
$domain = [int]$domainText
if (-not $NoDeploy) { & "$PSScriptRoot/Deploy-Physical-Mission.ps1" -Robots $robots -Distro $Distro }
& ssh @sshOptions r1 "python3 ~/edgeai-coordinator/scripts/bridge_service.py start --bridge-only --domain $domain --host 0.0.0.0"
if ($LASTEXITCODE -ne 0) { throw 'R1 bridge startup failed; robot services have not been started.' }
if ($StartHardware) { & "$PSScriptRoot/Start-Robots.ps1" -Robots $robots }
& "$PSScriptRoot/Start-Robot-Services.ps1" -Robots $robots -MissionConfig $sceneConfig -Session $session
$directory = Join-Path $PSScriptRoot "runtime/sessions/physical/$session"
[IO.File]::WriteAllText((Join-Path $PSScriptRoot 'runtime/latest-physical-session.json'),
    (@{session=$session; robots=$robots; directory=$directory} | ConvertTo-Json))
& "$PSScriptRoot/R1-Coordinator.ps1" Start -Session $session -Domain $domain
if ($LASTEXITCODE -ne 0) { throw 'R1 mission startup failed; robot services remain available for diagnosis.' }
[IO.File]::WriteAllText((Join-Path $PSScriptRoot 'runtime/latest-session.txt'), $directory)
& "$PSScriptRoot/Start-Physical-Monitor.ps1" -SessionDirectory $directory -Distro $Distro -OpenTask2B:$OpenTask2B
Write-Output "Physical mission requested: $session; robots: $($robots -join ', ')."
Write-Output 'R1 executes mapping, map snapshot/localization, target search and rescue using the shared mission tree. Inference is started separately.'
Write-Output "Status: .\R1-Coordinator.ps1 Stage -Session $session -Stage status"
