# Incremental deployment of one canonical source version to robots and R1.
param(
    [string[]]$Robots = @('all'),
    [string]$Distro = 'Ubuntu-24.04'
)
$ErrorActionPreference = 'Stop'
$options = @('-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10')
$root = (& wsl -d $Distro --exec wslpath -a -u $PSScriptRoot | Out-String).Trim()
if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve repository path.' }
$digest = & wsl -d $Distro --exec python3 "$root/scripts/deployment/archive_project.py" "$root/runtime/deployment/physical-source.tar.gz"
if ($LASTEXITCODE -ne 0) { throw 'Source archive failed.' }
$digest = ($digest | Select-Object -Last 1).Trim()
if ($digest -notmatch '^[a-f0-9]{64}$') { throw 'Invalid source digest.' }
$remote = '/home/ypfree/edgeai-coordinator'
$statusText = & ssh @options r1 "python3 $remote/scripts/coordinator_ctl.py status"
if ($LASTEXITCODE -ne 0) { throw 'R1 supervisor unavailable; provision it using R1-Coordinator.ps1 Provision first.' }
$status = $statusText | ConvertFrom-Json
if ($status.running) { throw 'Stop the active R1 task/build before deploying.' }
$old = & ssh @options r1 "test ! -f $remote/run/physical-source.sha256 || cat $remote/run/physical-source.sha256"
if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect R1 deployment version.' }
if (($old | Out-String).Trim() -eq $digest -and $status.built) {
    Write-Output 'R1 source unchanged; deployment and build skipped.'
} else {
    & "$PSScriptRoot/R1-Coordinator.ps1" Deploy
    & "$PSScriptRoot/R1-Coordinator.ps1" Build
    $deadline = (Get-Date).AddMinutes(30)
    do {
        $text = & ssh @options r1 "python3 $remote/scripts/coordinator_ctl.py status"
        if ($LASTEXITCODE -ne 0) { throw 'R1 build status unavailable.' }
        $status = $text | ConvertFrom-Json
        if (-not $status.running) { break }
        if ((Get-Date) -gt $deadline) { throw 'R1 build timed out; inspect R1-Coordinator.ps1 Status.' }
        Start-Sleep -Seconds 2
    } while ($true)
    if (-not $status.built -or $status.exit_code -ne 0) { throw 'R1 build failed; source version was not accepted.' }
    & ssh @options r1 "printf '%s' '$digest' > $remote/run/physical-source.sha256"
    if ($LASTEXITCODE -ne 0) { throw 'Cannot record R1 source version.' }
}
# Existing deployment compares the remote ready digest before upload/build.
& "$PSScriptRoot/Deploy-Robots.ps1" -Robots $Robots
Write-Output "Physical fleet and R1 ready for source $digest"
