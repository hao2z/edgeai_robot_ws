# Windows DPAPI protects this file for the current Windows user and computer.
function Get-R1SudoCredential {
    $directory = Join-Path $env:LOCALAPPDATA 'EdgeAI'
    $path = Join-Path $directory 'r1-sudo.credential.xml'
    if (Test-Path -LiteralPath $path) {
        return Import-Clixml -LiteralPath $path
    }
    $secret = Read-Host 'R1 sudo password (saved encrypted for this Windows account)' -AsSecureString
    $credential = New-Object System.Management.Automation.PSCredential('r1-sudo', $secret)
    [void](New-Item -ItemType Directory -Force $directory)
    $credential | Export-Clixml -LiteralPath $path
    return $credential
}

function Save-R1SudoCredential {
    param([System.Security.SecureString]$Password)
    $directory = Join-Path $env:LOCALAPPDATA 'EdgeAI'
    [void](New-Item -ItemType Directory -Force $directory)
    $credential = New-Object System.Management.Automation.PSCredential('r1-sudo', $Password)
    $credential | Export-Clixml -LiteralPath (Join-Path $directory 'r1-sudo.credential.xml')
}

function Invoke-R1Sudo {
    param([string[]]$SshOptions, [string]$Command)
    $credential = Get-R1SudoCredential
    $pointer = [Runtime.InteropServices.Marshal]::SecureStringToBSTR($credential.Password)
    try {
        # No PTY: sudo reads only the password line, with no terminal echo.
        # Windows PowerShell pipes a UTF-8 BOM and CRLF to native commands; sudo
        # would read them as part of the password, so strip both on R1 first.
        $plain = [Runtime.InteropServices.Marshal]::PtrToStringBSTR($pointer)
        $sshOutput = $plain | & ssh @SshOptions r1 "sed -e '1s/^\xEF\xBB\xBF//' -e 's/\r`$//' | sudo -S -p '' -- $Command" 2>&1
        $code = $LASTEXITCODE
        $sshOutput | ForEach-Object { Write-Output $_ }
    } finally {
        $plain = $null
        [Runtime.InteropServices.Marshal]::ZeroFreeBSTR($pointer)
    }
    if ($code -ne 0) {
        throw "R1 privileged command failed (exit $code). To replace the saved credential, remove $env:LOCALAPPDATA/EdgeAI/r1-sudo.credential.xml and retry."
    }
}
