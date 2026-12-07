# Allocate isolated destinations for offline analysis of historical evidence.
param(
    [Parameter(Mandatory)]
    [string] $SourceArchive
)

$ErrorActionPreference = 'Stop'

function Get-PhysicalDirectory([string] $Path) {
    if (![IO.Path]::IsPathFullyQualified($Path) -or $Path.StartsWith('\\')) {
        throw "Use an absolute local filesystem path: $Path"
    }
    $directory = [IO.DirectoryInfo]::new([IO.Path]::GetFullPath($Path))
    for ($component = $directory; $null -ne $component; $component = $component.Parent) {
        $item = Get-Item -LiteralPath $component.FullName -Force
        if (!$item.PSIsContainer -or ($item.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
            throw "Directory or reparse-point check failed: $($component.FullName)"
        }
    }
    return $directory.FullName
}

$source = Get-PhysicalDirectory $SourceArchive
$archiveRoot = (Get-PhysicalDirectory 'D:\毕业设计_归档\W2.70').TrimEnd('\') + '\'
if (!$source.StartsWith($archiveRoot, [StringComparison]::OrdinalIgnoreCase)) {
    throw 'Select a physical archive directory below D:\毕业设计_归档\W2.70.'
}

$repository = Get-PhysicalDirectory (Split-Path -Parent $PSScriptRoot)
$outputRoot = $repository
foreach ($part in 'artifacts', 'analysis-output') {
    $outputRoot = Join-Path $outputRoot $part
    if (!(Test-Path -LiteralPath $outputRoot)) {
        New-Item -ItemType Directory -Path $outputRoot | Out-Null
    }
    $outputRoot = Get-PhysicalDirectory $outputRoot
}

$job = Join-Path $outputRoot ([Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $job | Out-Null
$copy = Join-Path $job 'working-copy'
$output = Join-Path $job 'output'
New-Item -ItemType Directory -Path $copy, $output | Out-Null

[ordered]@{
    SOURCE_ARCHIVE     = $source
    READ_ONLY_EVIDENCE = $source
    WORKING_COPY       = $copy
    OUTPUT_DIRECTORY   = $output
} | ConvertTo-Json
