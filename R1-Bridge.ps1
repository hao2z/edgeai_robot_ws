param(
    [Parameter(Position=0)][ValidateSet('Deploy','Start','Stop','Status','Connect','Logs')][string]$Action = 'Status',
    [string]$SshHost = 'r1',
    [ValidatePattern('^[A-Za-z0-9.-]+$')][string]$ListenAddress = '130.237.11.123',
    [ValidateRange(0,232)][int]$Domain = 199,
    [ValidateRange(0,232)][int]$LocalDomain = 198,
    [ValidateRange(1024,65535)][int]$BridgePort = 18988,
    [ValidateRange(1024,65535)][int]$LogPort = 18989,
    [string]$Distro = 'Ubuntu-24.04',
    [string]$OutputDirectory
)
$ErrorActionPreference = 'Stop'
$options = @('-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=10')
$remoteHome = 'edgeai-coordinator'
$key = Join-Path $PSScriptRoot 'runtime/r1-bridge.key'

function Invoke-Remote([string]$Command) {
    & ssh @options $SshHost $Command
    if ($LASTEXITCODE -ne 0) { throw "R1 bridge command failed (exit $LASTEXITCODE)." }
}

if ($Action -eq 'Deploy') {
    Invoke-Remote "mkdir -p ~/$remoteHome/scripts ~/$remoteHome/run"
    if (-not (Test-Path -LiteralPath $key)) {
        & ssh @options $SshHost "test -f ~/$remoteHome/run/bridge.key"
        if ($LASTEXITCODE -eq 0) {
            & scp @options "${SshHost}:$remoteHome/run/bridge.key" $key
            if ($LASTEXITCODE -ne 0) { throw 'Cannot copy existing bridge credential.' }
        } else {
            $bytes = New-Object byte[] 32
            $random = [Security.Cryptography.RandomNumberGenerator]::Create()
            try { $random.GetBytes($bytes) } finally { $random.Dispose() }
            New-Item -ItemType Directory -Force (Split-Path $key) | Out-Null
            [IO.File]::WriteAllText($key, ([BitConverter]::ToString($bytes)).Replace('-','').ToLowerInvariant())
        }
    }
    # Refuse to silently replace another deployment's credential.
    $remoteHash = & ssh @options $SshHost "if test -f ~/$remoteHome/run/bridge.key; then sha256sum ~/$remoteHome/run/bridge.key; fi"
    if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect remote bridge credential.' }
    if ($remoteHash -and (($remoteHash -split '\s+')[0] -ne (Get-FileHash $key -Algorithm SHA256).Hash.ToLowerInvariant())) {
        throw 'Local and remote bridge credentials differ; deployment left unchanged.'
    }
    & scp @options $key "${SshHost}:$remoteHome/run/bridge.key"
    if ($LASTEXITCODE -ne 0) { throw 'Cannot deploy bridge credential.' }
    $files = @('bridge_config.py','bridge_service.py','log_service.py','probe-routes.json','install-bridge.sh') |
        ForEach-Object { Join-Path $PSScriptRoot "scripts/remote/$_" }
    & scp @options @files "${SshHost}:$remoteHome/scripts/"
    if ($LASTEXITCODE -ne 0) { throw 'Cannot deploy bridge scripts.' }
    Invoke-Remote "chmod 600 ~/$remoteHome/run/bridge.key; bash ~/$remoteHome/scripts/install-bridge.sh ~/$remoteHome/bin"
} elseif ($Action -eq 'Connect') {
    if ($LocalDomain -eq $Domain) { throw 'Local and remote DDS domains must differ.' }
    & wsl -d $Distro --cd $PSScriptRoot --exec bash scripts/remote/connect-bridge.sh `
        $LocalDomain "tcp/${ListenAddress}:$BridgePort"
    if ($LASTEXITCODE -ne 0) { throw 'Local bridge exited with an error.' }
} elseif ($Action -eq 'Logs') {
    if (-not $OutputDirectory) { throw 'Logs requires -OutputDirectory (the local experiment log directory).' }
    $directory = [IO.Path]::GetFullPath($OutputDirectory)
    $linuxDirectory = & wsl -d $Distro --exec wslpath -a -u $directory
    if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve log destination in WSL.' }
    & wsl -d $Distro --cd $PSScriptRoot --exec python3 scripts/remote/log_service.py sync `
        --directory $linuxDirectory --token-file runtime/r1-bridge.key --url "http://${ListenAddress}:$LogPort"
    if ($LASTEXITCODE -ne 0) { throw 'Remote log synchronization failed.' }
} else {
    $operation = $Action.ToLowerInvariant()
    Invoke-Remote "python3 ~/$remoteHome/scripts/bridge_service.py $operation --domain $Domain --host $ListenAddress --bridge-port $BridgePort --log-port $LogPort"
}
