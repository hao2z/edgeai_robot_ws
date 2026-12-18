# Dot-source: R1 address and ports from config/deployment.yaml (the single source).
# Defines $R1Settings (host, bridge_port, service_port, inference_port, desktop_port)
# and $R1ServiceUrl. EDGEAI_R1_HOST overrides host, matching deployment_settings.py.
# Only the flat `r1:` mapping is read, so no YAML module is needed on Windows.
$R1Settings = @{}
$deploymentFile = Join-Path $PSScriptRoot '../../config/deployment.yaml'
$inR1 = $false
foreach ($line in Get-Content -LiteralPath $deploymentFile -Encoding UTF8) {
    if ($line -match '^r1:\s*(#.*)?$') { $inR1 = $true; continue }
    if ($inR1 -and $line -match '^\S') { break }
    if ($inR1 -and $line -match '^\s+([A-Za-z_]+):\s*([^#\s]+)') { $R1Settings[$Matches[1]] = $Matches[2] }
}
foreach ($key in 'host','bridge_port','service_port','inference_port','desktop_port') {
    if (-not $R1Settings.ContainsKey($key)) { throw "config/deployment.yaml r1 block lacks $key" }
}
if ($env:EDGEAI_R1_HOST) { $R1Settings.host = $env:EDGEAI_R1_HOST }
$R1ServiceUrl = "http://$($R1Settings.host):$($R1Settings.service_port)"
