# Physical integrated mission; uses the same prepared task trees and R1 coordinator as simulation.
param(
    [string]$Scene = (Join-Path $PSScriptRoot 'config/arenas/real_test.yaml'),
    [string]$Distro = 'Ubuntu-24.04',
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$Session,
    [switch]$NoDeploy,
    [switch]$SkipPreflight,
    [switch]$StartHardware = $true,
    [switch]$OpenTask2B = $true,
    # Skip mapping and target search: reuse the map, localization graph, handover
    # prior and targets of an earlier R1 session ('last' = the previous physical
    # session) and start at rescue. Requires that the robot hardware (odometry)
    # kept running since that session and that no robot was carried by hand;
    # robots may have driven. Robot positions are odom-composed from its handover.
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$ResumeFrom,
    # With -ResumeFrom: stage to start at (task2b skips 2A rescue).
    [ValidateSet('rescue','task2b')][string]$ResumeStage = 'rescue',
    # With -ResumeFrom: ignore the earlier handover pose; R1 matches each robot's scan
    # against the saved map (prior-free global localization), so robots may be anywhere.
    [switch]$FreshLocalization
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
$sshOptions = @('-n','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10',
                '-o','ServerAliveInterval=15','-o','ServerAliveCountMax=4')
$domainText = $sceneInfo.domain
if ($LASTEXITCODE -ne 0) { throw 'Cannot read coordinator domain.' }
$domain = [int]$domainText
$directory = Join-Path $PSScriptRoot "runtime/sessions/physical/$session"
# Written before the first remote step, so Stop-Physical-Mission can clean up
# after a partial start; also records which step failed and why.
$record = [ordered]@{session=$session; robots=$robots; directory=$directory; started=(Get-Date).ToString('o');
                     step='starting'; status='running'; completed=@(); durations_s=[ordered]@{}; error=$null}
$recordPath = Join-Path $PSScriptRoot 'runtime/latest-physical-session.json'
if ($ResumeFrom -eq 'last') {
    if (-not (Test-Path -LiteralPath $recordPath)) { throw 'No previous physical session to resume.' }
    $ResumeFrom = (Get-Content -LiteralPath $recordPath -Raw | ConvertFrom-Json).session
}
if ($ResumeFrom) {
    if ($ResumeFrom -eq $session) { throw 'ResumeFrom must name an earlier session.' }
    $record.resumed_from = $ResumeFrom
    $localizationMode = if ($FreshLocalization) { 'prior-free global localization' } else { 'odometry-composed prior' }
    Write-Output "Resuming from R1 session $ResumeFrom (map/targets reused; starts at $ResumeStage; $localizationMode)."
}
function Save-Record { [IO.File]::WriteAllText($recordPath, ($record | ConvertTo-Json)) }
function Invoke-Step([string]$Name, [scriptblock]$Body) {
    $record.step = $Name
    Save-Record
    $started = Get-Date
    Write-Output "==> [$Name] started"
    try { & $Body } catch {
        $record.status = 'failed'
        $record.error = "$_"
        Save-Record
        Write-Output "==> [$Name] FAILED after $([int]((Get-Date) - $started).TotalSeconds) s: $_"
        Write-Output "    Robots: $($robots -join ', '). Clean up with .\Stop-Physical-Mission.ps1 (hardware is kept)."
        throw
    }
    $elapsed = [math]::Round(((Get-Date) - $started).TotalSeconds, 1)
    $record.completed += $Name
    $record.durations_s[$Name] = $elapsed
    Save-Record
    Write-Output "==> [$Name] done in $elapsed s"
}
Save-Record
# Local checks (~20 s) before anything changes on R1 or the robots: syntax and
# undefined names, CRLF shell scripts, YAML, the scene's generated mission
# resources, and quick hardware/deployment unit tests. Skipped (~5 s) when the
# sources, configs, tests and scene are identical to the last passing run.
if (-not $SkipPreflight) {
    Invoke-Step 'preflight' {
        & wsl -d $Distro --cd $PSScriptRoot --exec bash scripts/ros/ros-command.sh python3 scripts/deployment/preflight.py --scene $sceneLinux
        if ($LASTEXITCODE -ne 0) { throw 'Preflight failed; nothing was deployed or started. Fix the listed problems or use -SkipPreflight.' }
    }
}
# A new mission replaces whatever task R1 is still running. The local record
# already names the new session, so Stop-Physical-Mission without -Session
# could no longer reach the old one; ask R1 which session is active instead.
Invoke-Step 'stop-previous' {
    $statusLine = @(& "$PSScriptRoot/R1-Coordinator.ps1" Status | Where-Object { "$_".TrimStart().StartsWith('{') })[-1]
    if (-not $statusLine) { throw 'Cannot read R1 coordinator status.' }
    $active = "$statusLine" | ConvertFrom-Json
    if ($active.running -and $active.session -and $active.session -ne $session) {
        Write-Output "    Stopping active R1 session $($active.session) (hardware is kept)."
        & "$PSScriptRoot/Stop-Physical-Mission.ps1" -Session $active.session -Robots $robots -Distro $Distro
    }
}
if (-not $NoDeploy) {
    Invoke-Step 'deploy' { & "$PSScriptRoot/Deploy-Physical-Mission.ps1" -Robots $robots -Distro $Distro }
}
Invoke-Step 'r1-bridge' {
    & ssh @sshOptions r1 "python3 ~/edgeai-coordinator/scripts/bridge_service.py start --domain $domain --host 0.0.0.0"
    if ($LASTEXITCODE -ne 0) { throw 'R1 bridge startup failed; robot services have not been started.' }
}
if ($StartHardware) { Invoke-Step 'hardware' { & "$PSScriptRoot/Start-Robots.ps1" -Robots $robots } }
# Replace only this team's services left by an earlier session; includes the
# application-domain readiness check (sensor topics and complete TF tree).
Invoke-Step 'robot-services' {
    & "$PSScriptRoot/Start-Robot-Services.ps1" -Robots $robots -MissionConfig $sceneConfig -Session $session -Replace
}
if ($ResumeFrom) {
    Invoke-Step 'resume' {
        $directoryLinux = (& wsl -d $Distro --exec wslpath -a -u $directory).Trim()
        & wsl -d $Distro --cd $PSScriptRoot --exec bash scripts/ros/ros-command.sh python3 scripts/deployment/resume_session.py --directory $directoryLinux --resume-from $ResumeFrom --stage $ResumeStage @(if ($FreshLocalization) { '--fresh-localization' })
        if ($LASTEXITCODE -ne 0) { throw 'Cannot mark the prepared session as resumed.' }
    }
}
Invoke-Step 'r1-coordinator' {
    $resume = @{}
    if ($ResumeFrom) { $resume.ResumeFrom = $ResumeFrom }
    & "$PSScriptRoot/R1-Coordinator.ps1" Start -Session $session -Domain $domain -SessionDirectory $directory @resume
    if ($LASTEXITCODE -ne 0) { throw 'R1 mission startup failed; robot services remain available for diagnosis.' }
}
[IO.File]::WriteAllText((Join-Path $PSScriptRoot 'runtime/latest-session.txt'), $directory)
Invoke-Step 'monitor' {
    & "$PSScriptRoot/Start-Physical-Monitor.ps1" -SessionDirectory $directory -Distro $Distro -OpenTask2B:$OpenTask2B
}
$record.step = 'running'
$record.status = 'running'
Save-Record
Write-Output "Physical mission requested: $session; robots: $($robots -join ', ')."
Write-Output 'R1 executes mapping, map snapshot/localization, target search and rescue using the shared mission tree. Inference is started separately.'
Write-Output "Status: .\R1-Coordinator.ps1 Stage -Session $session -Stage status"
