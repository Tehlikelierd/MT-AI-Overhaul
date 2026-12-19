<#
.SYNOPSIS
    Discovers or imports Motor Town's Jeju WorldMap Overview PNG into tools\assets\jeju_map.png
    for calibrated background rendering in tools\analyze_incidents.ps1 (report.html).
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\extract_world_map.ps1
    powershell -ExecutionPolicy Bypass -File tools\extract_world_map.ps1 -SourcePng C:\path\to\WorldMap.png
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $false)]
    [string]$SourcePng = '',

    [Parameter(Mandatory = $false)]
    [string]$OutDir = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$scriptRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path $scriptRoot 'assets'
}
if (-not (Test-Path -LiteralPath $OutDir)) {
    New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
}

$destPng  = Join-Path $OutDir 'jeju_map.png'
$destMeta = Join-Path $OutDir 'jeju_map_meta.json'

if ([string]::IsNullOrWhiteSpace($SourcePng)) {
    $searchRoots = @(
        'C:\mtmod\tools\fmodel\Output\Exports',
        'C:\mtmod\extract',
        $OutDir
    )
    foreach ($root in $searchRoots) {
        if (-not (Test-Path -LiteralPath $root)) { continue }
        $cand = Get-ChildItem -LiteralPath $root -Recurse -File -Filter '*.png' -ErrorAction SilentlyContinue |
                Where-Object {
                    $_.FullName -ne $destPng -and
                    $_.Length -gt 10240 -and
                    ($_.Name -match 'WorldMap|Overview|Jeju.*Map|Minimap')
                } |
                Sort-Object Length -Descending |
                Select-Object -First 1
        if ($cand) {
            $SourcePng = $cand.FullName
            break
        }
    }
}

if (-not [string]::IsNullOrWhiteSpace($SourcePng) -and (Test-Path -LiteralPath $SourcePng)) {
    Copy-Item -LiteralPath $SourcePng -Destination $destPng -Force
    Write-Output "Imported Motor Town map image: $SourcePng -> $destPng"
} elseif (Test-Path -LiteralPath $destPng) {
    Write-Output "Using existing map image: $destPng"
} else {
    Write-Output "No exported Motor Town WorldMap PNG found automatically."
    Write-Output "To add the official Jeju island texture:"
    Write-Output "  1. Open C:\mtmod\tools\fmodel\FModel.exe (MotorTown-Windows.pak), export the WorldMap Overview UTexture2D as PNG."
    Write-Output "  2. Run: powershell -ExecutionPolicy Bypass -File tools\extract_world_map.ps1 -SourcePng <exported.png>"
    Write-Output "  (You can also load any PNG directly in report.html via the 'Load Map PNG' button; road_overlay.json still renders automatically.)"
}

if (-not (Test-Path -LiteralPath $destMeta)) {
    # Fallback default meta (overridden automatically at runtime by session map_meta.json from UMTMapTileManifest!)
    $defaultMeta = '{"mapId":"Jeju","worldMin":[-450000,-450000],"worldMax":[450000,450000],"source":"fallback_until_live_session"}'
    [System.IO.File]::WriteAllText($destMeta, $defaultMeta, [System.Text.Encoding]::UTF8)
    Write-Output "Wrote fallback metadata: $destMeta (will be superseded by live session map_meta.json)"
}
exit 0
