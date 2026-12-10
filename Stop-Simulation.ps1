param(
    [string]$Distro = 'Ubuntu-24.04',
    [switch]$KeepTerminals,
    [int]$KeepProcessId = $PID,
    # Startup scripts skip window closing while retaining worker cleanup.
    [switch]$ProcessesOnly
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/ros/windows-host-tools.ps1')
# WSL resolves the Windows working directory itself. No shell startup or
# preliminary wslpath invocation is needed, including for paths with spaces.
# Stop owned mission sessions first, then the independent simulator.
& $wslExe -d $Distro --cd $PSScriptRoot --exec python3 'scripts/simulation/stop-test-sessions.py'
if ($LASTEXITCODE -ne 0) { throw "WSL mission cleanup failed (exit $LASTEXITCODE). See the WSL error above; cleanup has not been confirmed." }
& $wslExe -d $Distro --cd $PSScriptRoot --exec bash scripts/simulation/stop-simulation.sh
if ($LASTEXITCODE -ne 0) { throw "WSL simulation cleanup failed (exit $LASTEXITCODE). See the WSL error above; cleanup has not been confirmed." }

if ($KeepTerminals) { return }
$processes = @(Get-CimInstance Win32_Process)
$scriptNames = @('Open-ROS-Terminal.ps1', 'Open-ROS-Monitor.ps1',
    'Start-Autonomous-Mission.ps1', 'Start-Simulation.ps1',
    'Start-Autonomous-Exploration.ps1', 'Start-SimulationOnly.ps1')
$paths = $scriptNames | ForEach-Object { [regex]::Escape((Join-Path $PSScriptRoot $_)) }
$pathPattern = '(?i)(?:' + ($paths -join '|') + ')(?:"|\s|$)'
$targets = @($processes | Where-Object {
    $_.ProcessId -ne $KeepProcessId -and $_.ProcessId -ne $PID -and
    $_.Name -in @('powershell.exe', 'pwsh.exe') -and
    $_.CommandLine -match $pathPattern -and
    $_.CommandLine -match '(?i)(?:^|\s)-InCurrentWindow(?:\s|$)'
})
foreach ($target in $targets) {
    # A Windows Terminal host can own unrelated windows. Close only these
    # project workers and their WSL clients, never the shared terminal host.
    foreach ($client in @($processes | Where-Object {
        $_.ParentProcessId -eq $target.ProcessId -and $_.Name -eq 'wsl.exe'
    })) {
        Stop-Process -Id $client.ProcessId -ErrorAction SilentlyContinue
    }
    Stop-Process -Id $target.ProcessId -ErrorAction SilentlyContinue
}
Write-Host "Closed $($targets.Count) previous project terminal(s)."
if (-not $ProcessesOnly) {
    & (Join-Path $PSScriptRoot 'scripts/ros/Close-ProjectTerminalWindows.ps1')
}
