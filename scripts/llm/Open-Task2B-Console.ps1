param(
    [Parameter(Mandatory)][string]$SessionDirectory,
    [string]$Distro = 'Ubuntu-24.04',
    [ValidatePattern('^https?://[A-Za-z0-9.-]+(:[0-9]+)?/?$')][string]$R1Url = 'http://130.237.11.123:18080',
    [switch]$WaitForStage,
    [string]$CommandServiceUrl,
    [string]$CommandTokenFile,
    [string]$LifetimeFile,
    [string]$SessionName
)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot '../ros/windows-host-tools.ps1')
$directory = (Resolve-Path -LiteralPath $SessionDirectory).ProviderPath
$ready = Join-Path $directory 'task2b-ready'
$finished = Join-Path $directory 'mission-result.json'
$submitted = Join-Path $directory 'task2b-submitted.json'
$log = Join-Path $directory 'task2b-console.log'
function Write-ConsoleLog([string]$Message) {
    Add-Content -LiteralPath $log -Value "$(Get-Date -Format o) $Message" -Encoding UTF8
}

try {
    if ($WaitForStage) {
        while (-not $CommandServiceUrl -and -not (Test-Path -LiteralPath $ready)) {
            if ((Test-Path -LiteralPath $finished) -or (Test-Path -LiteralPath (Join-Path $directory 'exit-code.txt'))) { return }
            Start-Sleep -Milliseconds 400
        }
        if ((Test-Path -LiteralPath $finished) -or (Test-Path -LiteralPath $submitted)) { return }
        $cli = @('-NoLogo', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"",
            '-SessionDirectory', "`"$directory`"", '-Distro', "`"$Distro`"", '-R1Url', $R1Url)
        if ($CommandServiceUrl) {
            $cli += @('-CommandServiceUrl',$CommandServiceUrl,'-CommandTokenFile',"`"$CommandTokenFile`"")
            if ($SessionName) { $cli += @('-SessionName',$SessionName) }
        }
        $terminal = Start-Process -FilePath $windowsPowerShell -ArgumentList $cli -WindowStyle Normal -PassThru
        Write-ConsoleLog "Opened Windows PowerShell PID $($terminal.Id)."
        try {
            while (-not $terminal.WaitForExit(500)) {
                if (Test-Path -LiteralPath $finished) { break }
                if ($LifetimeFile -and -not (Test-Path -LiteralPath $LifetimeFile)) { break }
            }
        } finally {
            if (-not $terminal.HasExited) { $terminal.Kill() }
        }
        return
    }

    if (-not $CommandServiceUrl -and (-not (Test-Path -LiteralPath $ready) -or (Test-Path -LiteralPath $finished) -or (Test-Path -LiteralPath $submitted))) {
        throw 'This run is not waiting for a Task 2B instruction.'
    }
    $Host.UI.RawUI.WindowTitle = 'EdgeAI Task 2B'
    & (Join-Path $nativeSystem 'chcp.com') 65001 | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Cannot set the Task 2B console to UTF-8.' }
    [Console]::InputEncoding = [System.Text.UTF8Encoding]::new($false)
    [Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
    $settings = if (-not $CommandServiceUrl) { Get-Content -LiteralPath (Join-Path $directory 'mission-runtime.json') -Raw | ConvertFrom-Json } else { $null }
    $remoteMode = $CommandServiceUrl -or $settings.coordinator_host -eq 'r1'
    $scriptPath = if ($remoteMode) { Join-Path $PSScriptRoot '../remote/remote_console.py' } else { Join-Path $PSScriptRoot 'task2b-console.py' }
    $linuxScript = (& $wslExe -d $Distro --exec wslpath -a -u ($scriptPath.Replace('\','/')) | Out-String).Trim()
    if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve the Task 2B console path in WSL.' }
    if ($remoteMode) {
        # The local WSL terminal edits input; the client still talks to R1 over HTTP.
        & $wslExe -d $Distro --exec python3 -c "import importlib.util,sys; sys.exit(0 if importlib.util.find_spec('prompt_toolkit') else 1)"
        if ($LASTEXITCODE -ne 0) { throw 'Install python3-prompt-toolkit in WSL before opening the instruction console.' }
        $keyPath = if ($CommandTokenFile) { $CommandTokenFile } else { Join-Path $PSScriptRoot '../../runtime/r1-bridge.key' }
        $key = (Resolve-Path -LiteralPath $keyPath).ProviderPath
        $linuxKey = (& $wslExe -d $Distro --exec wslpath -a -u ($key.Replace('\','/')) | Out-String).Trim()
        if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve the command token path in WSL.' }
        $serviceUrl = if ($CommandServiceUrl) { $CommandServiceUrl } else { ([uri]$R1Url).GetLeftPart([System.UriPartial]::Authority) -replace ':\d+$', ':18989' }
        Write-ConsoleLog 'Starting WSL HTTP instruction console.'
        $waitArgs = @()
        if ($CommandServiceUrl) { $waitArgs += '--wait-for-stage' }
        $sessionId = if ($SessionName) { $SessionName } else { Split-Path $directory -Leaf }
        & $wslExe -d $Distro --exec env PYTHONUTF8=1 python3 -u $linuxScript --session $sessionId --url $serviceUrl --token-file $linuxKey @waitArgs
    } else {
        $linuxSession = (& $wslExe -d $Distro --exec wslpath -a -u ($directory.Replace('\','/')) | Out-String).Trim()
        if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve the Task 2B session path in WSL.' }
        Write-ConsoleLog 'Starting interactive WSL console.'
        & $wslExe -d $Distro --exec env PYTHONUTF8=1 python3 $linuxScript $linuxSession --url $R1Url
    }
    if ($LASTEXITCODE -ne 0) { throw "Task 2B console exited with code $LASTEXITCODE." }
    Write-ConsoleLog 'Console closed.'
} catch {
    Write-ConsoleLog $_.Exception.Message
    throw
}
