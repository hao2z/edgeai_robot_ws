# Shared coordinator deployment for physical and simulated robot fleets.
# -HotSync: push edited task Python into the RUNNING session (no stop, no build,
# router untouched). Each task goal starts a fresh worker, so the next goal uses
# it; retry with R1-Coordinator.ps1 Stage -Stage rescue (or restart, then rescue).
# Session configs/yaml are snapshots taken at session start and are refused.
param([string]$Distro='Ubuntu-24.04', [switch]$HotSync)
$ErrorActionPreference='Stop'
$repository=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
# -n: never read the console (Windows ssh can hang after the remote command exits);
# keepalive ends a silently dropped hotspot connection instead of waiting forever.
$options = @('-n','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10',
             '-o','ServerAliveInterval=15','-o','ServerAliveCountMax=4')
function Invoke-Retry([scriptblock]$Command, [int[]]$RetryCodes=@(255)) {
    # Only for idempotent calls. ssh exits 255 on connection errors such as a
    # banner-exchange timeout; remote command failures keep their own code.
    for ($attempt = 1; ; $attempt++) {
        $output = & $Command
        if ($LASTEXITCODE -eq 0 -or $attempt -ge 3 -or
            ($RetryCodes.Count -and $RetryCodes -notcontains $LASTEXITCODE)) { return $output }
        Write-Warning "R1 connection failed (exit $LASTEXITCODE); retrying ($attempt/3)."
        Start-Sleep -Seconds (3 * $attempt)
    }
}
$root = (& wsl -d $Distro --exec wslpath -a -u $repository | Out-String).Trim()
if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve repository path.' }
$domainText = & wsl -d $Distro --exec python3 -c "import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))['coordinator_domain'])" "$root/config/deployment.yaml"
if ($LASTEXITCODE -ne 0) { throw 'Cannot read shared coordinator domain.' }
$domain = [int](($domainText | Select-Object -Last 1).Trim())
if ($domain -lt 0 -or $domain -gt 232) { throw 'Invalid shared coordinator domain.' }
$digest = & wsl -d $Distro --exec python3 "$root/scripts/deployment/archive_project.py" "$root/runtime/deployment/coordinator-source.tar.gz"
if ($LASTEXITCODE -ne 0) { throw 'Source archive failed.' }
$digest = ($digest | Select-Object -Last 1).Trim()
if ($digest -notmatch '^[a-f0-9]{64}$') { throw 'Invalid source digest.' }
$remote = '~/edgeai-coordinator'  # The R1 login shell (and scp) expands ~ to the SSH user's home.
$statusText = Invoke-Retry { & ssh @options r1 "python3 $remote/scripts/coordinator_ctl.py status" }
if ($LASTEXITCODE -ne 0) { throw 'R1 supervisor unavailable; provision it using R1-Coordinator.ps1 Provision first.' }
$status = $statusText | ConvertFrom-Json
if ($HotSync) {
    if (-not $status.running -or $status.kind -ne 'start') { throw 'Hot sync needs a running R1 session; none is running.' }
} else {
    if ($status.running) { throw 'Stop the active R1 task/build before deploying (or use -HotSync for task Python).' }
    & "$repository/R1-Bridge.ps1" Deploy
}
$old = Invoke-Retry { & ssh @options r1 "test ! -f $remote/run/coordinator-source.sha256 || cat $remote/run/coordinator-source.sha256" }
if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect R1 deployment version.' }
$archive = "$root/runtime/deployment/coordinator-source.tar.gz"
$manifestLocal = Join-Path $repository 'runtime/deployment/coordinator-source.manifest.json'
$manifestRemote = Join-Path $repository 'runtime/deployment/r1-source.manifest.json'
$syncArchive = Join-Path $repository 'runtime/deployment/r1-sync.tar.gz'
$scpOptions = @('-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10')
function Save-R1Manifest {
    # Records exactly what R1 now runs, so the next deployment can diff against it.
    & wsl -d $Distro --exec python3 "$root/scripts/deployment/r1_sync.py" manifest $archive "$root/runtime/deployment/coordinator-source.manifest.json"
    if ($LASTEXITCODE -ne 0) { throw 'Cannot write the R1 source manifest.' }
    Invoke-Retry { & scp @scpOptions $manifestLocal "r1:$remote/run/coordinator-source.manifest.json" } @() | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Cannot record the R1 source manifest.' }
}
if ($HotSync) {
    $session = $status.session
    if (($old | Out-String).Trim() -eq $digest) { Write-Output "R1 source unchanged; nothing to hot-sync into $session."; return }
    Remove-Item -LiteralPath $manifestRemote, $syncArchive -ErrorAction SilentlyContinue
    & scp @scpOptions "r1:$remote/run/coordinator-source.manifest.json" $manifestRemote 2>$null
    $planText = & wsl -d $Distro --exec python3 "$root/scripts/deployment/r1_sync.py" plan --hot $archive "$root/runtime/deployment/r1-source.manifest.json" "$root/runtime/deployment/r1-sync.tar.gz"
    if ($LASTEXITCODE -ne 0) { throw 'Hot sync planning failed.' }
    $hot = ($planText | Select-Object -Last 1) | ConvertFrom-Json
    if (-not $hot.fast) { throw "Hot sync refused: $($hot.reason). Stop the session and use a normal deployment." }
    if ($hot.changed_count -gt 0) {
        Invoke-Retry { & scp @scpOptions $syncArchive "r1:$remote/run/r1-sync.tar.gz" } @() | Out-Null
        if ($LASTEXITCODE -ne 0) { throw 'R1 hot-sync upload failed.' }
        $syncText = & ssh @options r1 "python3 $remote/scripts/coordinator_ctl.py hot_sync --session $session --snapshot $remote/run/r1-sync.tar.gz"
        if ($LASTEXITCODE -ne 0) { throw "R1 hot sync failed: $syncText" }
    }
    Invoke-Retry { & ssh @options r1 "printf '%s' '$digest' > $remote/run/coordinator-source.sha256" } | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Cannot record R1 source version.' }
    Save-R1Manifest
    Write-Output "Hot-synced $($hot.changed_count) Python file(s) into $session`: $($hot.changes.changed -join ', ')"
    Write-Output "Next task goal loads them. Retry: .\R1-Coordinator.ps1 Stage -Session $session -Stage rescue"
    return
}
$fast = $null
if (($old | Out-String).Trim() -ne $digest -and $status.built) {
    Remove-Item -LiteralPath $manifestRemote, $syncArchive -ErrorAction SilentlyContinue
    & scp @scpOptions "r1:$remote/run/coordinator-source.manifest.json" $manifestRemote 2>$null
    $planText = & wsl -d $Distro --exec python3 "$root/scripts/deployment/r1_sync.py" plan $archive "$root/runtime/deployment/r1-source.manifest.json" "$root/runtime/deployment/r1-sync.tar.gz"
    if ($LASTEXITCODE -eq 0) { $fast = ($planText | Select-Object -Last 1) | ConvertFrom-Json }
}
if (($old | Out-String).Trim() -eq $digest -and $status.built) {
    Write-Output 'R1 source unchanged; deployment and build skipped.'
} elseif ($fast -and $fast.fast) {
    # Only edited configs/Python: replace those files in place and keep the build.
    if ($fast.changed_count -gt 0) {
        Invoke-Retry { & scp @scpOptions $syncArchive "r1:$remote/run/r1-sync.tar.gz" } @() | Out-Null
        if ($LASTEXITCODE -ne 0) { throw 'R1 sync upload failed.' }
        $syncText = & ssh @options r1 "python3 $remote/scripts/coordinator_ctl.py sync --snapshot $remote/run/r1-sync.tar.gz"
        if ($LASTEXITCODE -ne 0) { throw "R1 file sync failed: $syncText" }
    }
    Invoke-Retry { & ssh @options r1 "printf '%s' '$digest' > $remote/run/coordinator-source.sha256" } | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Cannot record R1 source version.' }
    Save-R1Manifest
    Write-Output "R1 synced $($fast.changed_count) build-free file(s) without rebuilding ($($fast.reason))."
} else {
    if ($fast) { Write-Output "R1 full deployment: $($fast.reason)." }
    & "$repository/R1-Coordinator.ps1" Deploy
    & "$repository/R1-Coordinator.ps1" Build
    $deadline = (Get-Date).AddMinutes(30)
    do {
        $text = Invoke-Retry { & ssh @options r1 "python3 $remote/scripts/coordinator_ctl.py status" }
        if ($LASTEXITCODE -ne 0) { throw 'R1 build status unavailable.' }
        $status = $text | ConvertFrom-Json
        if (-not $status.running) { break }
        if ((Get-Date) -gt $deadline) { throw 'R1 build timed out; inspect R1-Coordinator.ps1 Status.' }
        Start-Sleep -Seconds 2
    } while ($true)
    if (-not $status.built -or $status.exit_code -ne 0) { throw 'R1 build failed; source version was not accepted.' }
    Invoke-Retry { & ssh @options r1 "printf '%s' '$digest' > $remote/run/coordinator-source.sha256" } | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Cannot record R1 source version.' }
    Save-R1Manifest
}
& ssh @options r1 "python3 $remote/scripts/bridge_service.py stop"
if ($LASTEXITCODE -ne 0) { throw 'Cannot prepare shared R1 router.' }
& ssh @options r1 "python3 $remote/scripts/bridge_service.py start --domain $domain --host 0.0.0.0"
if ($LASTEXITCODE -ne 0) { throw 'Shared R1 router startup failed.' }
