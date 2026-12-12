param(
    [ValidateSet('Deploy','Status','Logs')][string]$Action = 'Deploy',
    [string[]]$Robots = @('all'),
    [string]$Config = '',
    [string]$Python = '',
    [switch]$UpdateCredential
)
. (Join-Path $PSScriptRoot 'scripts/deployment/robot-client.ps1')
Invoke-RobotTool -Tool 'deploy_robots.py' -ToolArguments @($Action.ToLowerInvariant()) -Robots $Robots -Config $Config -Python $Python -UpdateCredential:$UpdateCredential
