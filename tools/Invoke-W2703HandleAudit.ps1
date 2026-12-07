<#
.SYNOPSIS
    Read-only Windows global handle audit for W2.70.3 C-drive source directories.
.DESCRIPTION
    Strictly read-only. Never closes handles, never kills processes, never deletes files.
    Requires a real elevated Administrator PowerShell session and Microsoft-signed Sysinternals Handle.
    Outputs HANDLE_VERIFIED only when elevated and Handle explicitly reports "No matching handles found."
    Otherwise outputs HANDLE_BLOCKED with full evidence.
#>
[CmdletBinding()]
param(
    [string]$HandlePath = 'D:\Tools\handle64.exe',
    [string]$OutputDir = 'D:\毕业设计_治理恢复点\W2.70.1\handle-audit'
)

$ErrorActionPreference = 'Stop'
$utf8NoBom = [System.Text.UTF8Encoding]::new($false)
$timestampUtc = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ssZ')
$stampFile = (Get-Date).ToUniversalTime().ToString('yyyyMMddTHHmmssZ')

if (-not (Test-Path -LiteralPath $OutputDir)) {
    New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null
}

$identity = [Security.Principal.WindowsIdentity]::GetCurrent()
$principal = New-Object Security.Principal.WindowsPrincipal($identity)
$isAdmin = $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)

$toolExists = Test-Path -LiteralPath $HandlePath -PathType Leaf
$toolInfo = [ordered]@{
    path = $HandlePath
    exists = $toolExists
    file_version = $null
    product_version = $null
    signature_status = $null
    signer = $null
    valid_microsoft_signature = $false
}

if ($toolExists) {
    $item = Get-Item -LiteralPath $HandlePath
    $sig = Get-AuthenticodeSignature -LiteralPath $HandlePath
    $toolInfo.file_version = $item.VersionInfo.FileVersion
    $toolInfo.product_version = $item.VersionInfo.ProductVersion
    $toolInfo.signature_status = $sig.Status.ToString()
    $toolInfo.signer = if ($sig.SignerCertificate) { $sig.SignerCertificate.Subject } else { $null }
    $toolInfo.valid_microsoft_signature = (
        $sig.Status -eq 'Valid' -and
        $toolInfo.signer -and
        $toolInfo.signer -match 'CN=Microsoft Corporation'
    )
}

$targets = @(
    [ordered]@{
        batch = 'W260'
        c_source_path = 'C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs'
    },
    [ordered]@{
        batch = 'W26717B'
        c_source_path = 'C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs'
    },
    [ordered]@{
        batch = 'W2682_SINGLE'
        c_source_path = 'C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_single'
    }
)

$results = @()
$overallStatus = 'HANDLE_VERIFIED'

if (-not $toolExists -or -not $toolInfo.valid_microsoft_signature) {
    $overallStatus = 'HANDLE_BLOCKED'
    foreach ($t in $targets) {
        $results += [ordered]@{
            batch = $t.batch
            c_source_path = $t.c_source_path
            status = 'HANDLE_BLOCKED'
            reason = 'HANDLE_TOOL_MISSING_OR_INVALID_SIGNATURE'
            exit_code = $null
            matched_handles = @()
            raw_output_file = $null
        }
    }
} elseif (-not $isAdmin) {
    $overallStatus = 'HANDLE_BLOCKED'
    foreach ($t in $targets) {
        $results += [ordered]@{
            batch = $t.batch
            c_source_path = $t.c_source_path
            status = 'HANDLE_BLOCKED'
            reason = 'NON_ELEVATED_SESSION_CANNOT_VERIFY_GLOBAL_HANDLES'
            exit_code = $null
            matched_handles = @()
            raw_output_file = $null
        }
    }
} else {
    foreach ($t in $targets) {
        $rawFile = Join-Path $OutputDir ("raw_{0}_{1}.txt" -f $t.batch, $stampFile)
        $targetPath = $t.c_source_path
        $rawLines = @(& $HandlePath -accepteula -nobanner -a -u $targetPath 2>&1 | ForEach-Object { $_.ToString() })
        $exitCode = $LASTEXITCODE
        [System.IO.File]::WriteAllText($rawFile, ($rawLines -join "`r`n") + "`r`n", $utf8NoBom)

        $joined = ($rawLines -join "`n")
        $matched = @()
        $prefixNorm = $targetPath.TrimEnd('\').ToLowerInvariant()

        foreach ($line in $rawLines) {
            if ($line -match '^(?<proc>\S+)\s+pid:\s*(?<pid>\d+)\s+type:\s*(?<type>\S+)\s+(?<user>\S+.*?)?\s+[0-9A-Fa-f]+:\s+(?<path>.+)$') {
                $foundPath = $Matches['path'].Trim()
                $foundNorm = $foundPath.ToLowerInvariant()
                if ($foundNorm -eq $prefixNorm -or $foundNorm.StartsWith($prefixNorm + '\')) {
                    $matched += [ordered]@{
                        process = $Matches['proc']
                        pid = [int]$Matches['pid']
                        type = $Matches['type']
                        path = $foundPath
                    }
                }
            }
        }

        if ($matched.Count -gt 0) {
            $status = 'HANDLE_BLOCKED'
            $reason = 'ACTIVE_C_SOURCE_HANDLES_FOUND'
            $overallStatus = 'HANDLE_BLOCKED'
        } elseif (($exitCode -eq 0 -or $exitCode -eq 1) -and $joined.Trim() -eq 'No matching handles found.') {
            $status = 'HANDLE_VERIFIED'
            $reason = 'ZERO_MATCHING_HANDLES'
        } elseif ($exitCode -ne 0) {
            $status = 'HANDLE_BLOCKED'
            $reason = "HANDLE_NONZERO_EXIT_$exitCode"
            $overallStatus = 'HANDLE_BLOCKED'
        } else {
            $status = 'HANDLE_BLOCKED'
            $reason = 'UNRECOGNIZED_HANDLE_OUTPUT'
            $overallStatus = 'HANDLE_BLOCKED'
        }

        $results += [ordered]@{
            batch = $t.batch
            c_source_path = $targetPath
            status = $status
            reason = $reason
            exit_code = $exitCode
            matched_handle_count = $matched.Count
            matched_handles = $matched
            raw_output_file = $rawFile
        }
    }
}

$report = [ordered]@{
    schema = 'W2.70.3-D/handle-audit/v1'
    audited_at_utc = $timestampUtc
    user = $identity.Name
    sid = $identity.User.Value
    is_admin = $isAdmin
    tool = $toolInfo
    overall_status = $overallStatus
    batches = $results
}

$reportPath = Join-Path $OutputDir ("handle-audit-{0}.json" -f $stampFile)
$jsonText = $report | ConvertTo-Json -Depth 6
[System.IO.File]::WriteAllText($reportPath, $jsonText + "`r`n", $utf8NoBom)
Write-Output $jsonText
Write-Output ("REPORT_SAVED=" + $reportPath)

if ($overallStatus -eq 'HANDLE_VERIFIED') {
    exit 0
}
exit 2
