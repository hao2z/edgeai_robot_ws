param(
    [Parameter(Position=0)][ValidateSet('Provision','Deploy','SyncPrompt','Build','Start','Stop','Status','Logs','Stage','Runtime','UpdateResources','SubmissionBegin','SubmissionEnd','SubmissionDownload','SubmissionPublish')][string]$Action = 'Status',
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$Session = 'default',
    [ValidateRange(0,232)][int]$Domain = 199,
    [string]$SessionDirectory,
    [string]$OutputDirectory,
    # restart: relaunch only the mission coordinator in operator mode from its checkpoint
    # (robots, localization and progress kept); then select a stage.
    [ValidateSet('status','restart','mapping','target_search','rescue','task2b')][string]$Stage = 'status',
    [ValidateSet('status','start_mapping','stop_mapping','start_localization','stop_localization','activate_search','activate_rescue','export_targets','quiesce','resume_exploration','save_map','supplement_mapping','enable','disable','restart_navigation')][string]$RuntimeOperation = 'status',
    [string[]]$Robots = @(),
    [string]$ServiceUrl = '',
    [ValidateRange(1,3)][int]$CompetitionStage = 1,
    [string]$Reason = 'Operator ended stage',
    # UpdateResources: payload written by scripts/deployment/session_update_payload.py.
    [string]$PayloadFile,
    # Start: seed the new session with this earlier R1 session's map, localization
    # prior and targets (prepared with Start-Physical-Mission.ps1 -ResumeFrom).
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$')][string]$ResumeFrom
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/deployment/r1-settings.ps1')  # R1 address/ports from config/deployment.yaml
if (-not $ServiceUrl) { $ServiceUrl = $R1ServiceUrl }
. "$PSScriptRoot/scripts/remote/r1-credential.ps1"
$options = @('-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10')
if ($Action -eq 'SyncPrompt') {
    . "$PSScriptRoot/scripts/remote/sync-prompt.ps1"
    Sync-R1Prompt -SshOptions $options
    return
}
$remote = '~/edgeai-coordinator'  # The R1 login shell (and scp) expands ~ to the SSH user's home.
function Remote([string]$Command) {
    & ssh @options r1 $Command
    if ($LASTEXITCODE -ne 0) { throw "Coordinator SSH failed ($LASTEXITCODE)." }
}
function Copy-Remote([string[]]$Files, [string]$Destination) {
    & scp @options @Files "r1:$Destination"
    if ($LASTEXITCODE -ne 0) { throw 'Coordinator upload failed.' }
}
if ($Action -in @('Provision','Deploy')) {
    Remote "mkdir -p $remote/scripts $remote/run"
    $files = @('coordinator_service.py','coordinator_ctl.py','provision-coordinator.sh','bridge_config.py') |
        ForEach-Object { Join-Path $PSScriptRoot "scripts/remote/$_" }
    Copy-Remote $files "$remote/scripts/"
    $archive = Join-Path $PSScriptRoot 'runtime/coordinator-project.tar.gz'
    New-Item -ItemType Directory -Force (Split-Path $archive) | Out-Null
    # Include dirty canonical sources; never package a WSL source tree or runtime credentials.
    # Windows bsdtar: a GNU tar earlier on PATH (Git Bash) reads 'D:' as a remote host.
    $tarExe = Join-Path $env:SystemRoot 'System32\tar.exe'
    if (-not (Test-Path $tarExe)) { $tarExe = 'tar' }
    & $tarExe --exclude=__pycache__ --exclude='*.pyc' -czf $archive -C $PSScriptRoot src scripts config pixi.toml edgeai.sh
    if ($LASTEXITCODE -ne 0) { throw 'Project archive failed.' }
    Copy-Remote @($archive) "$remote/project.tar.gz"
    $mode = $Action.ToLowerInvariant()
    Invoke-R1Sudo -SshOptions $options -Command "bash $remote/scripts/provision-coordinator.sh $mode"
} elseif ($Action -eq 'SubmissionPublish') {
    # Root-only organizer folder: copy the sealed stage as the organizer root account.
    if ($Session -eq 'default') {
        $latest = (Get-Content (Join-Path $PSScriptRoot 'runtime/latest-session.txt') -Raw).Trim()
        $Session = ($latest -replace '\\','/').TrimEnd('/').Split('/')[-1]
    }
    & python (Join-Path $PSScriptRoot 'scripts/remote/publish_submission.py') --session $Session --stage $CompetitionStage
    if ($LASTEXITCODE -ne 0) { throw "Submission publish failed ($LASTEXITCODE)." }
} elseif ($Action -eq 'Logs') {
    if (-not $OutputDirectory) { throw 'Logs requires -OutputDirectory.' }
    # The SSH client writes decoded tar bytes directly; PowerShell text pipelines corrupt binary data.
    Remote "python3 $remote/scripts/coordinator_ctl.py logs --session $Session --output $remote/run/logs/$Session"
    New-Item -ItemType Directory -Force $OutputDirectory | Out-Null
    & scp -r @options "r1:$remote/run/logs/$Session/." $OutputDirectory
    if ($LASTEXITCODE -ne 0) { throw 'Log download failed.' }
} elseif ($Action -in @('Stage','Runtime','UpdateResources','SubmissionBegin','SubmissionEnd','SubmissionDownload')) {
    if ($Session -eq 'default') {
        $latest = (Get-Content (Join-Path $PSScriptRoot 'runtime/latest-session.txt') -Raw).Trim()
        $Session = ($latest -replace '\\','/').TrimEnd('/').Split('/')[-1]
    }
    Add-Type -AssemblyName System.Net.Http
    $handler = [Net.Http.HttpClientHandler]::new()
    $handler.UseProxy = $false
    $client = [Net.Http.HttpClient]::new($handler)
    try {
        $token = (Get-Content (Join-Path $PSScriptRoot 'runtime/r1-bridge.key') -Raw).Trim()
        $client.DefaultRequestHeaders.Authorization = [Net.Http.Headers.AuthenticationHeaderValue]::new('Bearer', $token)
        if ($Action -eq 'SubmissionDownload') {
            $url = $ServiceUrl.TrimEnd('/')+'/submission?session='+[uri]::EscapeDataString($Session)+"&stage=$CompetitionStage"
            $response = $client.GetAsync($url).GetAwaiter().GetResult()
            if (-not $response.IsSuccessStatusCode) {
                throw $response.Content.ReadAsStringAsync().GetAwaiter().GetResult()
            }
            if (-not $OutputDirectory) { $OutputDirectory = Join-Path $PSScriptRoot "tests/results/runs/$Session/submission" }
            [void](New-Item -ItemType Directory -Force $OutputDirectory)
            $destination = Join-Path $OutputDirectory "stage$CompetitionStage.zip"
            [IO.File]::WriteAllBytes($destination, $response.Content.ReadAsByteArrayAsync().GetAwaiter().GetResult())
            Write-Output $destination
        } else {
            $payload = @{session=$Session; operation='stage_status'}
            if ($Action -eq 'Stage' -and $Stage -ne 'status') { $payload.operation='start_stage'; $payload.stage=$Stage }
            if ($Action -eq 'Runtime') {
                $payload.operation='runtime'; $payload.command=$RuntimeOperation
                $payload.robots=@($Robots); $payload.job_id=[guid]::NewGuid().ToString('N')
            }
            if ($Action -eq 'SubmissionBegin') { $payload.operation='submission_begin'; $payload.stage=$CompetitionStage }
            if ($Action -eq 'SubmissionEnd') { $payload.operation='submission_end'; $payload.stage=$CompetitionStage; $payload.reason=$Reason }
            $json = $payload | ConvertTo-Json -Compress
            if ($Action -eq 'UpdateResources') {
                if (-not $PayloadFile) { throw 'UpdateResources requires -PayloadFile.' }
                $update = Get-Content -LiteralPath $PayloadFile -Raw | ConvertFrom-Json
                if ($update.session -ne $Session) { throw "Payload session $($update.session) differs from $Session." }
                $json = Get-Content -LiteralPath $PayloadFile -Raw
            }
            $body = [Net.Http.StringContent]::new($json, [Text.Encoding]::UTF8, 'application/json')
            $response = $client.PostAsync($ServiceUrl.TrimEnd('/')+'/commands', $body).GetAwaiter().GetResult()
            $text = $response.Content.ReadAsStringAsync().GetAwaiter().GetResult()
            if (-not $response.IsSuccessStatusCode) { throw "R1 command failed ($([int]$response.StatusCode)): $text" }
            if ($Action -eq 'Runtime') {
                $job = $text | ConvertFrom-Json
                Write-Output "R1 lifecycle request: $($job.job_id)"
                while ($job.status -eq 'running') {
                    Start-Sleep -Milliseconds 500
                    $query = @{session=$Session; operation='runtime_status'; job_id=$job.job_id}
                    $body = [Net.Http.StringContent]::new(($query | ConvertTo-Json -Compress), [Text.Encoding]::UTF8, 'application/json')
                    $response = $client.PostAsync($ServiceUrl.TrimEnd('/')+'/commands', $body).GetAwaiter().GetResult()
                    $text = $response.Content.ReadAsStringAsync().GetAwaiter().GetResult()
                    if (-not $response.IsSuccessStatusCode) { throw "Lifecycle status failed: $text" }
                    $job = $text | ConvertFrom-Json
                }
                if ($job.status -eq 'failed') { throw $job.error }
            }
            Write-Output $text
        }
    } finally { $client.Dispose() }
} else {
    if ($Action -eq 'Start') {
        if (-not $SessionDirectory) { throw 'Start requires -SessionDirectory with prepared mission resources.' }
        $source = (Resolve-Path -LiteralPath $SessionDirectory).Path
        if ((Split-Path $source -Leaf) -ne $Session) { throw 'SessionDirectory name must match -Session.' }
        $config = Get-Content (Join-Path $source 'mission-runtime.json') -Raw | ConvertFrom-Json
        $preparedDomain = [int]$config.deployment.coordinator_domain
        if ($PSBoundParameters.ContainsKey('Domain') -and $Domain -ne $preparedDomain) {
            throw 'Domain differs from the prepared coordinator domain.'
        }
        $Domain = $preparedDomain
        $bootstrap = Join-Path $source 'session-bootstrap.json'
        if (-not (Test-Path -LiteralPath $bootstrap)) { throw 'Prepare the session bootstrap before Start.' }
        Copy-Remote @($bootstrap) "$remote/run/bootstrap-$Session.json"
        $resume = ''
        if ($ResumeFrom) {
            if ($config.resumed_from -ne $ResumeFrom) { throw "Prepared session does not declare resumed_from=$ResumeFrom." }
            $resume = " --resume-from $ResumeFrom"
        }
        Remote "python3 $remote/scripts/coordinator_ctl.py stage --session $Session --domain $Domain --bootstrap-file $remote/run/bootstrap-$Session.json$resume"
    }
    $operation = $Action.ToLowerInvariant()
    Remote "python3 $remote/scripts/coordinator_ctl.py $operation --session $Session --domain $Domain"
}
