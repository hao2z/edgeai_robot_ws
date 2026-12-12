param(
    [string]$Robot = 'robot2',
    [ValidateSet('rotate', 'translate')][string]$Mode = 'rotate',
    [double]$Speed = 0.15,
    [double]$AngularSpeed = 0.3,
    [double]$Seconds = 3.0,
    [double]$Pause = 1.5,
    [switch]$Execute = $true,
    [switch]$Preview,
    [switch]$FetchOnly,
    [switch]$ReportOnly,
    [string]$RunId = '',
    [string]$Config = '',
    [string]$Python = ''
)
$ErrorActionPreference = 'Stop'
if ($Preview -or $FetchOnly -or $ReportOnly) {
    if ($PSBoundParameters.ContainsKey('Execute') -and $Execute) { throw 'Execute cannot be combined with Preview, FetchOnly or ReportOnly.' }
    $Execute = $false
}
if ($Preview -and ($FetchOnly -or $ReportOnly)) { throw 'Preview cannot be combined with FetchOnly or ReportOnly.' }
if ((@($Execute, $FetchOnly, $ReportOnly) | Where-Object { $_ }).Count -gt 1) { throw 'Choose Execute, FetchOnly or ReportOnly.' }
if (-not $Config) { $Config = Join-Path $PSScriptRoot 'scripts/deployment/robot_hosts.json' }
$profiles = Get-Content -LiteralPath $Config -Raw | ConvertFrom-Json
if ($Robot -notin $profiles.PSObject.Properties.Name) { throw "Unknown robot: $Robot" }
if ($Execute) {
    $name = $profiles.$Robot.username
    Write-Host "Physical $Mode test: $Robot / $name. Check the area and physical stop first."
    if ((Read-Host "Type $name to start this test") -cne $name) { Write-Host 'Canceled.'; return }
}
$invariant = [Globalization.CultureInfo]::InvariantCulture
$arguments = @('--mode', $Mode, '--speed', $Speed.ToString($invariant),
    '--angular-speed', $AngularSpeed.ToString($invariant), '--seconds', $Seconds.ToString($invariant),
    '--pause', $Pause.ToString($invariant))
if ($Execute) { $arguments += '--execute' }
if ($FetchOnly) { $arguments += '--fetch-only' }
if ($ReportOnly) { $arguments += '--report-only' }
if ($RunId) { $arguments += @('--run-id', $RunId) }
. (Join-Path $PSScriptRoot 'scripts/deployment/robot-client.ps1')
$savedPythonEncoding = $env:PYTHONIOENCODING
$savedConsoleEncoding = [Console]::OutputEncoding
$savedOutputEncoding = $OutputEncoding
try {
    $env:PYTHONIOENCODING = 'utf-8'
    [Console]::OutputEncoding = New-Object Text.UTF8Encoding($false)
    $OutputEncoding = New-Object Text.UTF8Encoding($false)
    Invoke-RobotTool -Tool 'remote_motion_test.py' -ToolArguments $arguments -Robots @($Robot) -Config $Config -Python $Python
} finally {
    $env:PYTHONIOENCODING = $savedPythonEncoding
    [Console]::OutputEncoding = $savedConsoleEncoding
    $OutputEncoding = $savedOutputEncoding
}
