param(
    [Parameter(Position=0)][ValidateSet('Start','Stop','Status','Reply')][string]$Action = 'Start',
    [ValidateSet('8B','14B')][string]$Model = '14B',
    [string]$Prompt,
    [string]$RequestFile,
    [ValidateRange(1,12288)][int]$MaxTokens = 8192,
    [ValidatePattern('^(https?://[A-Za-z0-9.-]+(:[0-9]+)?/?)?$')][string]$R1Url = '',
    [ValidatePattern('^((?:[0-9]{1,3}\.){3}[0-9]{1,3})?$')][string]$ListenAddress = '',
    [switch]$Raw
)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'scripts/deployment/r1-settings.ps1')  # R1 address/ports from config/deployment.yaml
if (-not $ListenAddress) { $ListenAddress = $R1Settings.host }
if (-not $R1Url) { $R1Url = "http://$($R1Settings.host):$($R1Settings.inference_port)" }
$sshOptions = @('-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8')
$remote = 'bash ~/edgeai-inference/r1-llama.sh'

if ($Action -eq 'Reply') {
    if ([bool]$Prompt -eq [bool]$RequestFile) { throw 'Use exactly one of -Prompt or -RequestFile.' }
    $body = if ($RequestFile) { Get-Content -LiteralPath $RequestFile -Raw -Encoding UTF8 } else {
        @{
            model = 'edgeai-qwen3'
            chat_template_kwargs = @{enable_thinking = $false}
            messages = @(@{role='user'; content=$Prompt})
            temperature = 0.6
            top_p = 0.95
            top_k = 20
            min_p = 0
            max_tokens = $MaxTokens
        } | ConvertTo-Json -Depth 6 -Compress
    }
    $key = $env:EDGEAI_R1_API_KEY
    $keyFile = Join-Path $PSScriptRoot 'runtime/r1-api.key'
    if (-not $key -and (Test-Path -LiteralPath $keyFile)) { $key = (Get-Content -LiteralPath $keyFile -Raw).Trim() }
    $headers = @{}
    if ($key) { $headers.Authorization = "Bearer $key" }
    $response = (Invoke-WebRequest -UseBasicParsing -Uri ($R1Url.TrimEnd('/') + '/v1/chat/completions') -Headers $headers `
        -Method Post -ContentType 'application/json; charset=utf-8' `
        -Body ([Text.Encoding]::UTF8.GetBytes($body)) -TimeoutSec 480).Content
    if ($Raw) { $response }
    else {
        $choice = ($response | ConvertFrom-Json).choices[0]
        if ($choice.finish_reason -ne 'stop' -or [string]::IsNullOrWhiteSpace($choice.message.content)) {
            throw "R1 did not return a complete answer (finish_reason: $($choice.finish_reason))."
        }
        $choice.message.content
    }
} else {
    $operation = $Action.ToLowerInvariant()
    $command = "EDGEAI_R1_LISTEN_ADDRESS=$ListenAddress $remote $operation"
    if ($Action -eq 'Start') { $command += " $($Model.ToUpperInvariant())" }
    & ssh @sshOptions r1 $command
    if ($LASTEXITCODE -ne 0) { throw "R1 $Action failed with code $LASTEXITCODE." }
}
