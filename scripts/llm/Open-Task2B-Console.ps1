# HTTP-only Task2B operator window; R1 owns inference, validation and plans.
param(
    [Parameter(Mandatory)][string]$SessionDirectory,
    [string]$Distro = 'Ubuntu-24.04',
    [switch]$WaitForStage,
    [ValidatePattern('^(https?://[A-Za-z0-9.-]+(:[0-9]+)?/?)?$')][string]$CommandServiceUrl = '',
    [string]$CommandTokenFile,
    [string]$LifetimeFile,
    [string]$SessionName
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot '../deployment/r1-settings.ps1')  # R1 address/ports from config/deployment.yaml
if (-not $CommandServiceUrl) { $CommandServiceUrl = $R1ServiceUrl }
. (Join-Path $PSScriptRoot '../ros/windows-host-tools.ps1')
$directory = (Resolve-Path -LiteralPath $SessionDirectory).ProviderPath
$finished = Join-Path $directory 'mission-result.json'
$log = Join-Path $directory 'task2b-console.log'
function Write-ConsoleLog([string]$Message) {
    Add-Content -LiteralPath $log -Value "$(Get-Date -Format o) $Message" -Encoding UTF8
}
try {
    if ($WaitForStage) {
        $cli = @('-NoLogo', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"",
            '-SessionDirectory', "`"$directory`"", '-Distro', "`"$Distro`"", '-CommandServiceUrl',$CommandServiceUrl)
        if ($CommandTokenFile) { $cli += @('-CommandTokenFile',"`"$CommandTokenFile`"") }
        if ($SessionName) { $cli += @('-SessionName',$SessionName) }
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
    $Host.UI.RawUI.WindowTitle = 'EdgeAI Task 2B'
    & (Join-Path $nativeSystem 'chcp.com') 65001 | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Cannot set the Task 2B console to UTF-8.' }
    [Console]::InputEncoding = [System.Text.UTF8Encoding]::new($false)
    [Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
    $scriptPath = Join-Path $PSScriptRoot '../remote/remote_console.py'
    $linuxScript = (& $wslExe -d $Distro --exec wslpath -a -u ($scriptPath.Replace('\','/')) | Out-String).Trim()
    if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve the Task 2B console path in WSL.' }
    & $wslExe -d $Distro --exec python3 -c "import importlib.util,sys; sys.exit(0 if importlib.util.find_spec('prompt_toolkit') else 1)"
    if ($LASTEXITCODE -ne 0) { throw 'Install python3-prompt-toolkit in WSL before opening the instruction console.' }
    $keyPath = if ($CommandTokenFile) { $CommandTokenFile } else { Join-Path $PSScriptRoot '../../runtime/r1-bridge.key' }
    $key = (Resolve-Path -LiteralPath $keyPath).ProviderPath
    $linuxKey = (& $wslExe -d $Distro --exec wslpath -a -u ($key.Replace('\','/')) | Out-String).Trim()
    if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve the command token path in WSL.' }
    $sessionId = if ($SessionName) { $SessionName } else { Split-Path $directory -Leaf }
    Write-ConsoleLog 'Starting WSL HTTP instruction console.'
    & $wslExe -d $Distro --exec env PYTHONUTF8=1 python3 -u $linuxScript --session $sessionId `
        --url $CommandServiceUrl --token-file $linuxKey --wait-for-stage
    if ($LASTEXITCODE -ne 0) { throw "Task 2B console exited with code $LASTEXITCODE." }
    Write-ConsoleLog 'Console closed.'
} catch {
    Write-ConsoleLog $_.Exception.Message
    throw
}
