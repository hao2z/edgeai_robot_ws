# Communication and per-robot management, after Start-Robots.ps1.
param(
    [ValidateSet('Start','Stop','Status')][string]$Action = 'Start',
    [string[]]$Robots = @('robot1','robot2','robot3'),
    [string]$MissionConfig = (Join-Path $PSScriptRoot 'config/arenas/real_test.yaml'),
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$Session,
    [string]$BridgeBinary = '',
    [string]$TokenFile = '',
    [switch]$EnableMotion = $true,
    # Stop this team's services of another session/configuration first (never foreign processes).
    [switch]$Replace,
    [string]$Config = '',
    [string]$Python = '',
    [switch]$UpdateCredential
)
. (Join-Path $PSScriptRoot 'scripts/deployment/robot-client.ps1')
$arguments = @($Action.ToLowerInvariant())
if ($MissionConfig) { $arguments += @('--mission-config', $MissionConfig) }
if ($Session) { $arguments += @('--session', $Session) }
if ($BridgeBinary) { $arguments += @('--bridge-binary', $BridgeBinary) }
if ($TokenFile) { $arguments += @('--token-file', $TokenFile) }
if ($EnableMotion) { $arguments += '--enable-motion' }
if ($Replace) { $arguments += '--replace' }
Invoke-RobotTool -Tool 'robot_services.py' -ToolArguments $arguments -Robots $Robots -Config $Config -Python $Python -UpdateCredential:$UpdateCredential
