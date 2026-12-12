param([string]$Distro = 'Ubuntu-24.04', [ValidateRange(-1, 232)][int]$DomainId = -1, [string]$SessionDirectory, [string]$LifetimeFile, [switch]$InCurrentWindow)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/ros/windows-host-tools.ps1')
$linuxRoot = (& $wslExe -d $Distro -- wslpath -a -u ($PSScriptRoot.Replace('\','/')) | Out-String).Trim()
if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve repository path in WSL.' }
if (-not $InCurrentWindow) {
    $consoleArgs = @('-NoLogo', '-NoProfile', '-NoExit', '-ExecutionPolicy', 'Bypass',
        '-File', "`"$PSCommandPath`"", '-InCurrentWindow', '-Distro', "`"$Distro`"", '-DomainId', $DomainId)
    if ($SessionDirectory) { $consoleArgs += @('-SessionDirectory', "`"$SessionDirectory`"") }
    if ($LifetimeFile) { $consoleArgs += @('-LifetimeFile', "`"$LifetimeFile`"") }
    if ($windowsTerminal) {
        Start-Process $windowsTerminal -ArgumentList (@('-w', 'new', 'new-tab', '--title', "`"EdgeAI ROS Live Monitor | domain $DomainId`"",
            '--suppressApplicationTitle', '-d', "`"$PSScriptRoot`"", "`"$windowsPowerShell`"") + $consoleArgs) -WorkingDirectory $PSScriptRoot -WindowStyle Normal
    } else {
        Start-Process $windowsPowerShell -ArgumentList $consoleArgs -WorkingDirectory $PSScriptRoot -WindowStyle Normal
    }
    Write-Host 'ROS live monitor window opened.'
    return
}
$Host.UI.RawUI.WindowTitle = "EdgeAI ROS Live Monitor | $Distro"
if ($SessionDirectory) {
    [Console]::OutputEncoding = [Text.Encoding]::UTF8
    Write-Host "Live key events: $SessionDirectory\events.log"
    Write-Host 'Raw simulator/planner/navigation logs are saved in the same session directory.'
    function Show-Event([string]$Line) {
        $_ = $Line
        $eventColor = if ($_ -match '\[ERROR\]|启动失败|必要进程提前退出') { 'Red' }
            elseif ($_ -match '\[WARN\]|超时') { 'Yellow' }
            else { $null }
        if ($env:NO_COLOR -or -not $eventColor) { Write-Host $_ }
        else { Write-Host $_ -ForegroundColor $eventColor }
    }
    $events = Join-Path $SessionDirectory 'events.log'
    if ($LifetimeFile) {
        $offset = 0L
        $pending = ''
        $firstRead = $true
        while (Test-Path -LiteralPath $LifetimeFile) {
            if (Test-Path -LiteralPath $events) {
                $stream = [IO.File]::Open($events, [IO.FileMode]::Open, [IO.FileAccess]::Read,
                    ([IO.FileShare]::ReadWrite -bor [IO.FileShare]::Delete))
                try {
                    if ($stream.Length -lt $offset) { $offset=0L; $pending='' }
                    [void]$stream.Seek($offset,[IO.SeekOrigin]::Begin)
                    $reader = [IO.StreamReader]::new($stream,[Text.Encoding]::UTF8)
                    $chunk = $pending + $reader.ReadToEnd()
                    $offset = $stream.Position
                    $lines = $chunk -split "`n", 0, 'SimpleMatch'
                    $pending = $lines[-1]
                    $begin = if ($firstRead) { [Math]::Max(0,$lines.Count-61) } else { 0 }
                    for ($i=$begin; $i -lt $lines.Count-1; $i++) { Show-Event ($lines[$i].TrimEnd("`r")) }
                    if ($lines.Count -gt 1) { $firstRead=$false }
                } finally { if ($reader) { $reader.Dispose() }; $stream.Dispose() }
            }
            Start-Sleep -Milliseconds 500
        }
        exit
    }
    Get-Content -LiteralPath $events -Encoding UTF8 -Wait | ForEach-Object { Show-Event $_ }
    return
}
Write-Host 'Live /rosout messages and graph status. No additional log file is saved.' -ForegroundColor Cyan
Write-Host 'Only new ROS messages are shown; Gazebo native startup output is in the simulation window.'
Write-Host 'Ctrl+C stops this monitor without stopping the simulation.'
if ($DomainId -ge 0) {
    Write-Host "ROS_DOMAIN_ID=$DomainId"
    & $wslExe -d $Distro -- bash $linuxRoot/scripts/ros/ros-command.sh env "ROS_DOMAIN_ID=$DomainId" python -u $linuxRoot/scripts/ros/monitor_ros.py
} else {
    & $wslExe -d $Distro -- bash $linuxRoot/scripts/ros/ros-command.sh python -u $linuxRoot/scripts/ros/monitor_ros.py
}
if ($LASTEXITCODE -ne 0 -and $LASTEXITCODE -ne 130) { throw "ROS monitor exited with code $LASTEXITCODE." }
