# Detachable monitor: closing it leaves physical tasks and drivers running.
param(
    [string]$SessionDirectory = (Join-Path $PSScriptRoot 'runtime/sessions/physical/physical-fleet'),
    [string]$Distro = 'Ubuntu-24.04',
    [string]$R1Address = '130.237.11.123',
    [switch]$OpenTask2B = $true,
    [switch]$Stop
)
$ErrorActionPreference = 'Stop'
function LinuxPath([string]$Path) {
    $result = & wsl -d $Distro --exec wslpath -a -u $Path
    if ($LASTEXITCODE -ne 0) { throw "Cannot convert path: $Path" }
    return ($result | Out-String).Trim()
}
$root = LinuxPath $PSScriptRoot
if ($Stop) {
    & wsl -d $Distro --exec python3 "$root/scripts/remote/simulation_monitor.py" --physical --stop
    if ($LASTEXITCODE -ne 0) { throw 'Physical monitor shutdown not confirmed.' }
    return
}
if (-not $PSBoundParameters.ContainsKey('SessionDirectory')) {
    $latest = Join-Path $PSScriptRoot 'runtime/latest-physical-session.json'
    if (Test-Path -LiteralPath $latest) {
        $SessionDirectory = (Get-Content -LiteralPath $latest -Raw | ConvertFrom-Json).directory
    }
}
$directory = LinuxPath (Resolve-Path -LiteralPath $SessionDirectory).Path
$arguments = @('--directory',$directory)
if (-not $OpenTask2B) { $arguments += '--no-task2b' }
& wsl -d $Distro --exec bash "$root/scripts/ros/ros-command.sh" python3 "$root/scripts/deployment/prepare_physical_monitor.py" @arguments
if ($LASTEXITCODE -ne 0) { throw 'Physical monitor preparation failed.' }
$ready = Join-Path $SessionDirectory 'monitor-ready.json'
Remove-Item -LiteralPath $ready -ErrorAction SilentlyContinue
$readyLinux = LinuxPath $ready
$workerArguments = @('-d',$Distro,'--exec','python3',"$root/scripts/remote/simulation_monitor.py",'--physical',
    '--directory',$directory,'--host',$R1Address,'--ready-file',$readyLinux)
$worker = Start-Process wsl.exe -ArgumentList $workerArguments -WindowStyle Hidden -PassThru `
    -RedirectStandardOutput (Join-Path $SessionDirectory 'monitor.log') `
    -RedirectStandardError (Join-Path $SessionDirectory 'monitor-error.log')
$deadline = (Get-Date).AddSeconds(45)
while (-not (Test-Path -LiteralPath $ready)) {
    if ($worker.HasExited -or (Get-Date) -gt $deadline) {
        throw 'Monitor startup not confirmed; inspect monitor.log and monitor-error.log. Robot tasks remain running.'
    }
    Start-Sleep -Milliseconds 200
}
$state = Get-Content -LiteralPath $ready -Raw | ConvertFrom-Json
if ($state.status -ne 'ready') { throw "Physical monitor failed: $($state.error)" }
Write-Output "Physical RViz, live logs and command monitor ready: $SessionDirectory"
