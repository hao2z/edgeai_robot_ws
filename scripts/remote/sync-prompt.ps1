# Shared lightweight entry; does not launch containers or restart services.
function Sync-R1Prompt {
    param([string[]]$SshOptions)
    $root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
    . (Join-Path $PSScriptRoot 'r1-credential.ps1')
    $files = @(
        (Join-Path $root 'scripts/llm/task2b-prompt.txt'),
        (Join-Path $root 'scripts/llm/task2b-example-request.json'),
        (Join-Path $PSScriptRoot 'sync_prompt.py')
    )
    $stage = & ssh @SshOptions r1 'mktemp -d /tmp/edgeai-prompt.XXXXXX'
    if ($LASTEXITCODE -ne 0) { throw 'Cannot prepare R1 prompt upload.' }
    $stage = ($stage | Select-Object -Last 1).Trim()
    if ($stage -notmatch '^/tmp/edgeai-prompt\.[A-Za-z0-9]+$') { throw 'Invalid R1 staging directory.' }
    & scp @SshOptions @files "r1:$stage/"
    if ($LASTEXITCODE -ne 0) { throw 'Prompt upload failed.' }
    Invoke-R1Sudo -SshOptions $SshOptions -Command "python3 $stage/sync_prompt.py --directory $stage"
}
