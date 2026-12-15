# Incremental deployment of one canonical source version to robots and R1.
param(
    [string[]]$Robots = @('all'),
    [string]$Distro = 'Ubuntu-24.04'
)
$ErrorActionPreference = 'Stop'
# R1 and the robots are independent hosts: deploy them concurrently. The R1 job
# runs in a separate PowerShell process; its output is shown when it finishes.
$coordinator = Start-Job -ScriptBlock {
    param($Script, $Distro)
    $ErrorActionPreference = 'Stop'
    & $Script -Distro $Distro
} -ArgumentList (Join-Path $PSScriptRoot 'scripts/remote/deploy-coordinator.ps1'), $Distro
try {
    & "$PSScriptRoot/Deploy-Robots.ps1" -Robots $Robots
} finally {
    if ($coordinator.State -eq 'Running') { Write-Output 'Robots done; waiting for the R1 coordinator deployment...' }
    $null = Wait-Job $coordinator
    $state = $coordinator.State
    $reason = $coordinator.ChildJobs[0].JobStateInfo.Reason.Message
    Receive-Job $coordinator -ErrorAction Continue | ForEach-Object { "[R1] $_" }
    Remove-Job $coordinator
}
if ($state -ne 'Completed') { throw "R1 coordinator deployment failed: $reason" }
Write-Output 'Physical fleet and shared R1 coordinator ready.'
