$ErrorActionPreference = 'Stop'
$client = [System.Net.Sockets.TcpClient]::new()
try {
    $client.Connect('127.0.0.1', 8944)
    $occupied = $true
}
catch {
    $occupied = $false
}
finally {
    $client.Dispose()
}
if ($occupied) {
    Write-Host 'The demo is already running. Stop it with stop_demo.cmd, then open this launcher again.'
    exit 1
}

$secureKey = Read-Host 'Enter your Xiaomi MiMo API Key (input is hidden)' -AsSecureString
$key = [System.Net.NetworkCredential]::new('', $secureKey).Password
if ([string]::IsNullOrWhiteSpace($key)) {
    Write-Host 'No API Key was entered.'
    exit 1
}

try {
    if ($key.StartsWith('tp-') -or $key.StartsWith('ttp-')) {
        $env:ANTHROPIC_BASE_URL = 'https://token-plan-cn.xiaomimimo.com/anthropic'
    }
    else {
        $env:ANTHROPIC_BASE_URL = 'https://api.xiaomimimo.com/anthropic'
    }
    $env:ANTHROPIC_AUTH_TOKEN = $key.Trim()
    $env:ANTHROPIC_DEFAULT_HAIKU_MODEL = 'mimo-v2.6-flash'
    $env:ANTHROPIC_DEFAULT_SONNET_MODEL = 'mimo-v2.6-flash'
    Write-Host 'Starting the workbench with MiMo-V2.6-Flash. Wait for LIVE_READY.'
    & (Join-Path $PSScriptRoot 'start_demo.cmd') baseline
    exit $LASTEXITCODE
}
finally {
    Remove-Item Env:ANTHROPIC_AUTH_TOKEN -ErrorAction SilentlyContinue
    $key = $null
    $secureKey = $null
}
