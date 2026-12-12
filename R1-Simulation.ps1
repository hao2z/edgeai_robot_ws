param(
    [Parameter(Position=0)][ValidateSet('Deploy','Sync','SyncPrompt','Build','InstallMonitor','Start','Stop','Status','Monitor','Probe','Logs','Fetch','Gui')][string]$Action = 'Status',
    [ValidateSet('simple','competition','midterm','rooms','obstacle_rooms')][string]$Arena = 'obstacle_rooms',
    [ValidateSet('performance','debug')][string]$Profile = 'performance',
    [ValidateRange(30,3600)][int]$Duration = 3600,
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$Session = '',
    [string]$Distro = 'Ubuntu-24.04',
    [string]$R1Address = '130.237.11.123',
    [switch]$Images,
    [switch]$Costmaps,
    [switch]$NoDeploy,
    [switch]$FetchResults,
    [switch]$Gui,
    [switch]$Monitor,
    [switch]$ActivityMonitor = $true,
    [switch]$Task2BInteractive = $true,
    [switch]$Wait
)
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/scripts/remote/r1-credential.ps1"
$options = @('-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10')
if ($Action -eq 'SyncPrompt') {
    . "$PSScriptRoot/scripts/remote/sync-prompt.ps1"
    Sync-R1Prompt -SshOptions $options
    return
}
$remote = '/home/ypfree/edgeai-simulation-benchmark'
$local = Join-Path $PSScriptRoot 'runtime/remote-simulation'
[void](New-Item -ItemType Directory -Force $local)
function Check([string]$What) { if ($LASTEXITCODE -ne 0) { throw "$What failed (exit $LASTEXITCODE)." } }
function Remote([string]$Command) { & ssh @options r1 $Command; Check 'R1 SSH' }
function Control([string]$Operation, [string]$Extra = '') {
    $timer = [Diagnostics.Stopwatch]::StartNew()
    Write-Output "Remote simulation: $Operation..."
    Invoke-R1Sudo -SshOptions $options -Command "python3 $remote/simulation_ctl.py $Operation $Extra"
    Write-Output ("Remote {0} completed in {1:N1}s" -f $Operation,$timer.Elapsed.TotalSeconds)
}
function Upload([string]$File, [string]$Destination) { & scp @options $File "r1:$Destination"; Check 'Upload' }
function WslPath([string]$Path) {
    $value = & wsl -d $Distro -- wslpath -a -u ($Path -replace '\\','/')
    Check 'WSL path conversion'; return ($value | Select-Object -Last 1).Trim()
}
$rootWsl = WslPath $PSScriptRoot
if ($Action -in @('Deploy','Sync','Build','InstallMonitor','Start')) {
    Remote "mkdir -p $remote"
    Upload (Join-Path $PSScriptRoot 'scripts/remote/simulation_ctl.py') "$remote/simulation_ctl.py"
}
if ($Action -in @('Deploy','Sync') -or ($Action -eq 'Start' -and -not $NoDeploy)) {
    $archive = Join-Path $local 'source.tar.gz'
    & wsl -d $Distro -- python3 "$rootWsl/scripts/remote/simulation_archive.py" (WslPath $archive)
    Check 'Source archive'
    Upload $archive "$remote/source.tar.gz"
    if ($Action -eq 'Sync') { Control 'sync' "--archive $remote/source.tar.gz" }
}
if ($Action -eq 'Deploy' -or ($Action -eq 'Start' -and -not $NoDeploy)) {
    # Dedicated monitor credential; never reuse the live coordinator credential.
    $key = Join-Path $local 'monitor.key'
    if (-not (Test-Path -LiteralPath $key)) {
        $bytes = New-Object byte[] 32
        $rng = [Security.Cryptography.RandomNumberGenerator]::Create()
        try { $rng.GetBytes($bytes) } finally { $rng.Dispose() }
        [IO.File]::WriteAllText($key, [Convert]::ToBase64String($bytes))
    }
    Upload $key "$remote/monitor.key"
    Remote "chmod 600 $remote/monitor.key"
    if ($Action -eq 'Deploy') { Control 'deploy' "--archive $remote/source.tar.gz" }
}
if ($Action -eq 'Build') { Control 'build' }
if ($Action -eq 'InstallMonitor') { Control 'install-monitor' }
if ($Action -eq 'Status') { Control 'status' }
if ($Action -eq 'Stop') {
    & wsl -d $Distro -- python3 "$rootWsl/scripts/remote/simulation_monitor.py" --stop
    Check 'Local remote monitor cleanup'
    Control 'stop'
}
if ($Action -eq 'Stop' -and -not $FetchResults) {
    Write-Output 'Remote results retained on R1. Download separately with .\R1-Simulation.ps1 Fetch, or stop with -FetchResults.'
}
if ($Action -eq 'Fetch' -or ($Action -eq 'Stop' -and $FetchResults)) {
    if (-not $Session) {
        $metadata = Join-Path $local 'monitor-address.json'
        & scp @options "r1:$remote/results/monitor-address.json" $metadata; Check 'Last remote session'
        $Session = (Get-Content $metadata -Raw | ConvertFrom-Json).session.session
    }
    $destination = Join-Path $local "$Session/logs"
    [void](New-Item -ItemType Directory -Force $destination)
    Remote "python3 $remote/simulation_ctl.py export --session $Session"
    $archive = Join-Path $local "results-$Session.tar.gz"
    & scp @options "r1:$remote/results-$Session.tar.gz" $archive; Check 'Final remote results'
    & tar -xzf $archive -C $destination; Check 'Unpack remote results'
    Write-Output "Remote results saved: $destination"
}
if ($Action -eq 'Start') {
    if (-not $Session) { $Session = 'remote-'+(Get-Date -Format 'yyyyMMdd-HHmmss') }
    $task2b = ([bool]$Task2BInteractive).ToString().ToLowerInvariant()
    $extra = "--session $Session --arena $Arena --duration $Duration --profile $Profile --task2b-interactive $task2b"
    if ($Images) { $extra += ' --images' }
    if ($Costmaps) { $extra += ' --costmaps' }
    if (-not $NoDeploy) { $extra += " --archive $remote/source.tar.gz" }
    if ($Gui) { $extra += ' --desktop' }
    Control 'launch' $extra
    Write-Output "Remote simulation started: $Session. Stop with .\R1-Simulation.ps1 Stop"
}
if ($Action -in @('Monitor','Probe','Logs','Gui') -or ($Action -eq 'Start' -and ($Monitor -or $Gui -or $ActivityMonitor))) {
    & scp @options "r1:$remote/results/remote-session.json" $local
    Check 'Active remote session'
    $active = Get-Content (Join-Path $local 'remote-session.json') -Raw | ConvertFrom-Json
    $Session = $active.session
    $destination = Join-Path $local $Session
    [void](New-Item -ItemType Directory -Force $destination)
    foreach ($file in @('monitor-address.json')) {
        & scp @options "r1:$remote/results/$file" $destination; Check 'Monitor metadata'
    }
    Copy-Item -LiteralPath (Join-Path $local 'monitor.key') -Destination $destination -Force
    if ($Action -eq 'Gui' -or ($Action -eq 'Start' -and $Gui)) {
        if ($Action -eq 'Gui') { Control 'gui' }
        & wsl -d $Distro -- python3 "$rootWsl/scripts/remote/simulation_monitor.py" --gui --directory (WslPath $destination) --host $R1Address
        Check 'Remote browser desktop'
        if ($Action -eq 'Gui' -or (-not $Monitor -and -not $ActivityMonitor)) { return }
    }
    if ($Action -notin @('Gui','Logs') -and ($Action -ne 'Start' -or $Monitor)) {
        $ready = $false
        for ($i=0; $i -lt 60; $i++) {
            & scp @options "r1:$remote/results/$Session/remote-monitor.rviz" $destination 2>$null
            if ($LASTEXITCODE -eq 0) { $ready=$true; break }
            Start-Sleep -Seconds 2
        }
        if (-not $ready) { throw 'Remote RViz configuration not ready; inspect results/session-worker.log.' }
        & scp @options "r1:$remote/results/$Session/monitor-routes.json" $destination; Check 'Monitor routes'
    }
    $arguments = @('--directory', (WslPath $destination), '--host', $R1Address)
    if ($Action -eq 'Gui') { $arguments += '--gui' }
    if ($Action -eq 'Logs' -or ($Action -eq 'Start' -and -not $Monitor)) { $arguments += '--logs-only' }
    if ($Action -eq 'Probe') { $arguments += '--probe' }
    if (-not $ActivityMonitor) { $arguments += '--no-activity-window' }
    if ($Action -eq 'Start' -and -not $Wait) {
        $readyFile = Join-Path $destination 'monitor-startup.json'
        if (Test-Path -LiteralPath $readyFile) { Remove-Item -LiteralPath $readyFile }
        $arguments += @('--ready-file',(WslPath $readyFile))
        $workerArgs = @('-d',$Distro,'--','python3',"$rootWsl/scripts/remote/simulation_monitor.py") + $arguments
        $quoted = $workerArgs | ForEach-Object {
            if ($_ -match '\s|"') { '"'+($_ -replace '"','\"')+'"' } else { $_ }
        }
        $worker = Start-Process -FilePath (Get-Command wsl.exe).Source -WindowStyle Hidden -PassThru `
            -WorkingDirectory $PSScriptRoot -ArgumentList $quoted `
            -RedirectStandardOutput (Join-Path $destination 'monitor-worker.log') `
            -RedirectStandardError (Join-Path $destination 'monitor-worker-error.log')
        $deadline = (Get-Date).AddSeconds(60)
        while (-not (Test-Path -LiteralPath $readyFile)) {
            if ($worker.HasExited -or (Get-Date) -ge $deadline) {
                throw "Remote simulation is running, but local monitor startup was not confirmed. Inspect $destination/monitor-worker-error.log."
            }
            Start-Sleep -Milliseconds 200
        }
        $ready = Get-Content -LiteralPath $readyFile -Raw | ConvertFrom-Json
        if ($ready.status -ne 'ready') { throw "Local monitor startup failed: $($ready.error)" }
        Write-Output "Monitoring started independently. This terminal is free; stop with .\Stop-Remote-Simulation.ps1"
    } else {
        & wsl -d $Distro -- python3 "$rootWsl/scripts/remote/simulation_monitor.py" @arguments
        Check 'Local remote monitor'
    }
}
