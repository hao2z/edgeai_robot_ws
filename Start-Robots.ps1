# Prepare isolated robot environments and start the hardware stack over SSH.
param(
    [ValidateSet('Status','Start','Stop','Check')][string]$Action = 'Start',
    [string[]]$Robots = @('robot4'),
    [string]$Config = '',
    [string]$Python = '',
    [ValidateSet('official','closed_loop')][string]$Controller = 'closed_loop',
    [switch]$UpdateCredential
)
. (Join-Path $PSScriptRoot 'scripts/deployment/robot-client.ps1')
Invoke-RobotTool -Tool 'robot_hardware.py' -ToolArguments @($Action.ToLowerInvariant(), '--controller', $Controller) -Robots $Robots -Config $Config -Python $Python -UpdateCredential:$UpdateCredential
