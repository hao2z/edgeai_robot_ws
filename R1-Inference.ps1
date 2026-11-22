param(
    [Parameter(Position=0)][ValidateSet('Start','Stop','Status','Reply')][string]$Action = 'Status',
    [ValidateSet('8B','14B')][string]$Model = '14B',
    [string]$Prompt,
    [string]$RequestFile,
    [ValidateRange(1,12288)][int]$MaxTokens = 8192,
    [switch]$Raw
)

$ErrorActionPreference = 'Stop'
$sshOptions = @('-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8')
$remote = 'bash ~/edgeai-inference/r1-llama.sh'

if ($Action -eq 'Reply') {
    if ([bool]$Prompt -eq [bool]$RequestFile) { throw 'Use exactly one of -Prompt or -RequestFile.' }
    $body = if ($RequestFile) { Get-Content -LiteralPath $RequestFile -Raw -Encoding UTF8 } else {
        @{
            model = 'edgeai-qwen3'
            messages = @(@{role='user'; content=$Prompt})
            temperature = 0.2
            max_tokens = $MaxTokens
        } | ConvertTo-Json -Depth 6 -Compress
    }
    $utf8 = [System.Text.UTF8Encoding]::new($false)
    $savedEncoding = [Console]::OutputEncoding
    try {
        $OutputEncoding = $utf8
        [Console]::OutputEncoding = $utf8
        $response = $body | & ssh @sshOptions r1 "$remote reply"
        if ($LASTEXITCODE -ne 0) { throw "R1 inference API failed with code $LASTEXITCODE." }
        if ($Raw) { $response -join "`n" }
        else {
            $choice = ($response | ConvertFrom-Json).choices[0]
            if ($choice.finish_reason -ne 'stop' -or [string]::IsNullOrWhiteSpace($choice.message.content)) {
                throw "R1 did not return a complete answer (finish_reason: $($choice.finish_reason))."
            }
            $choice.message.content
        }
    } finally { [Console]::OutputEncoding = $savedEncoding }
} else {
    $operation = $Action.ToLowerInvariant()
    $command = if ($Action -eq 'Start') { "$remote $operation $($Model.ToUpperInvariant())" } else { "$remote $operation" }
    & ssh @sshOptions r1 $command
    if ($LASTEXITCODE -ne 0) { throw "R1 $Action failed with code $LASTEXITCODE." }
}
