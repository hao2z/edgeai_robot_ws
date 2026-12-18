# Shared detachable RViz, task log and instruction windows for every mission type.
param(
    [string]$SessionDirectory,
    [string]$Distro = 'Ubuntu-24.04',
    [string]$R1Address = '',
    [switch]$Prepared,
    [switch]$Physical,
    [switch]$OpenTask2B = $true,
    [switch]$LogsOnly,
    [switch]$NoActivityWindow,
    [switch]$Stop
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/deployment/r1-settings.ps1')  # R1 address/ports from config/deployment.yaml
if (-not $R1Address) { $R1Address = $R1Settings.host }
function LinuxPath([string]$Path) {
    $result = & wsl -d $Distro --exec wslpath -a -u $Path
    if ($LASTEXITCODE -ne 0) { throw "Cannot convert path: $Path" }
    return ($result | Out-String).Trim()
}
$root = LinuxPath $PSScriptRoot
if ($Stop) {
    $arguments = @('--stop')
    if ($Physical) { $arguments += '--physical' }
    & wsl -d $Distro --exec python3 "$root/scripts/remote/fleet_monitor.py" @arguments
    if ($LASTEXITCODE -ne 0) { throw 'Mission monitor shutdown not confirmed.' }
    return
}
if (-not $SessionDirectory) { throw 'Specify -SessionDirectory.' }
$SessionDirectory = (Resolve-Path -LiteralPath $SessionDirectory).Path
$directory = LinuxPath $SessionDirectory
if (-not $Prepared) {
    $arguments = @('--directory',$directory)
    if ($Physical) { $arguments += '--physical' }
    if (-not $OpenTask2B) { $arguments += '--no-task2b' }
    & wsl -d $Distro --exec bash "$root/scripts/ros/ros-command.sh" python3 "$root/scripts/deployment/prepare_monitor.py" @arguments
    if ($LASTEXITCODE -ne 0) { throw 'Mission monitor preparation failed.' }
}
$ready = Join-Path $SessionDirectory 'monitor-ready.json'
Remove-Item -LiteralPath $ready -ErrorAction SilentlyContinue
$workerArguments = @('-d',$Distro,'--exec','python3',"$root/scripts/remote/fleet_monitor.py",
    '--directory',$directory,'--host',$R1Address,'--ready-file',(LinuxPath $ready))
if ($Physical) { $workerArguments += '--physical' }
if ($LogsOnly) { $workerArguments += '--logs-only' }
if ($NoActivityWindow) { $workerArguments += '--no-activity-window' }
$quoted = $workerArguments | ForEach-Object {
    if ($_ -match '\s|"') { '"'+($_ -replace '"','\"')+'"' } else { $_ }
}
$worker = Start-Process wsl.exe -ArgumentList $quoted -WindowStyle Hidden -PassThru `
    -RedirectStandardOutput (Join-Path $SessionDirectory 'monitor-worker.log') `
    -RedirectStandardError (Join-Path $SessionDirectory 'monitor-worker-error.log')
$deadline = (Get-Date).AddSeconds(60)
while (-not (Test-Path -LiteralPath $ready)) {
    if ($worker.HasExited -or (Get-Date) -gt $deadline) {
        throw 'Monitor startup not confirmed; inspect monitor-worker-error.log. Mission was not stopped.'
    }
    Start-Sleep -Milliseconds 200
}
$state = Get-Content -LiteralPath $ready -Raw | ConvertFrom-Json
if ($state.status -ne 'ready') { throw "Mission monitor failed: $($state.error)" }
Write-Output "Mission monitor ready: $SessionDirectory. Close its windows to detach."
