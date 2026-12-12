function Invoke-RobotTool {
param([string]$Tool, [string[]]$ToolArguments, [string[]]$Robots=@('all'), [string]$Config='', [string]$Python='', [switch]$UpdateCredential)
$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
if (-not $Config) { $Config = Join-Path $repository 'config/robot_hosts.json' }
$profiles = Get-Content -LiteralPath $Config -Raw | ConvertFrom-Json
if ($Robots -contains 'all') { $Robots = @($profiles.PSObject.Properties.Name) }
foreach ($robot in $Robots) {
    if ($robot -notin $profiles.PSObject.Properties.Name) { throw "Unknown robot: $robot" }
}
if (-not $Python) {
    if ($env:EDGEAI_HOST_PYTHON) { $Python = $env:EDGEAI_HOST_PYTHON }
    elseif (Test-Path (Join-Path $env:USERPROFILE '.venv/Scripts/python.exe')) {
        $Python = Join-Path $env:USERPROFILE '.venv/Scripts/python.exe'
    } else { $Python = 'python' }
}
$deps = Join-Path $repository 'runtime/robot-tools/deps'
if (-not (Test-Path (Join-Path $deps 'paramiko/__init__.py'))) {
    & $Python -m pip install --target $deps 'paramiko>=3.5,<5' --disable-pip-version-check
    if ($LASTEXITCODE -ne 0) { throw 'Cannot prepare local SSH client dependencies.' }
}
if ($Tool -eq 'robot_services.py' -and -not (Test-Path (Join-Path $deps 'yaml/__init__.py'))) {
    & $Python -m pip install --target $deps 'PyYAML>=6,<7' --disable-pip-version-check
    if ($LASTEXITCODE -ne 0) { throw 'Cannot prepare local configuration reader.' }
}
$credentialDirectory = Join-Path $env:LOCALAPPDATA 'EdgeAI/robots'
[void](New-Item -ItemType Directory -Force $credentialDirectory)
$passwords = @{}
foreach ($robot in $Robots) {
    $profile = $profiles.$robot
    $file = Join-Path $credentialDirectory "$($profile.username).credential.xml"
    if ($UpdateCredential -or -not (Test-Path -LiteralPath $file)) {
        $secret = Read-Host "$robot / $($profile.username) SSH password (saved with Windows DPAPI)" -AsSecureString
        $credential = New-Object System.Management.Automation.PSCredential($profile.username, $secret)
        $credential | Export-Clixml -LiteralPath $file
    } else { $credential = Import-Clixml -LiteralPath $file }
    $passwords[$robot] = $credential.GetNetworkCredential().Password
}
try {
    # Passwords travel through stdin, never through command-line arguments or logs.
    $passwords | ConvertTo-Json -Compress | & $Python (Join-Path $repository ('scripts/deployment/' + $Tool)) @ToolArguments --config $Config --robots @Robots
    $result = $LASTEXITCODE
} finally { $passwords.Clear() }
if ($result -ne 0) { throw "Robot operation incomplete; inspect the per-robot results above." }

}
