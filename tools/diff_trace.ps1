<#
.SYNOPSIS
    Compares numeric KPIs between two mt_plugin_aioverhaul trace logs.
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\diff_trace.ps1 -BaselineLog C:\mtmod\logs\police_ai_trace-prev1.log -CandidateLog C:\mtmod\logs\police_ai_trace.log
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [Alias('Before')]
    [string]$BaselineLog,

    [Parameter(Mandatory = $true)]
    [Alias('After')]
    [string]$CandidateLog
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Get-TraceMetrics {
    param([string]$Path)

    if (-not (Test-Path -LiteralPath $Path)) {
        throw "Trace log not found: $Path"
    }

    $aiCopLines = 0
    $rescue5s = 0
    $stalled = 0
    $distGt250 = 0
    $rdFlips = 0
    $dmgCleared = 0
    $brakeFight = 0
    $shiftLoop = 0

    $lastRdByRole = @{}

    foreach ($line in [System.IO.File]::ReadLines($Path)) {
        if ($line -match 'RESCUE_5S') {
            $rescue5s++
        }
        if ($line -match 'DMG_CLEARED') {
            $dmgCleared++
        }

        if ($line -match '\bAI_COP\b') {
            $aiCopLines++

            if ($line -match '\[STALLED\]') {
                $stalled++
            }
            if ($line -match '\[BRAKE_FIGHT\]') {
                $brakeFight++
            }
            if ($line -match '\[SHIFT_LOOP\]') {
                $shiftLoop++
            }
            if ($line -match '\bD=(\d+)m\b') {
                $distM = [int]$matches[1]
                if ($distM -gt 250) {
                    $distGt250++
                }
            }
            $roleKey = 'DEFAULT'
            if ($line -match '\bR=(\S+)') {
                $roleKey = $matches[1]
            }
            if ($line -match '\bRd=([01])\b') {
                $rdVal = [int]$matches[1]
                if ($lastRdByRole.ContainsKey($roleKey)) {
                    if ($lastRdByRole[$roleKey] -eq 1 -and $rdVal -eq 0) {
                        $rdFlips++
                    }
                }
                $lastRdByRole[$roleKey] = $rdVal
            }
        }
    }

    $stalledPct = if ($aiCopLines -gt 0) { [math]::Round((100.0 * $stalled) / $aiCopLines, 2) } else { 0.0 }
    $distGt250Pct = if ($aiCopLines -gt 0) { [math]::Round((100.0 * $distGt250) / $aiCopLines, 2) } else { 0.0 }

    return [pscustomobject]@{
        AiCopLines   = $aiCopLines
        Rescue5s     = $rescue5s
        Stalled      = $stalled
        StalledPct   = $stalledPct
        DistGt250    = $distGt250
        DistGt250Pct = $distGt250Pct
        RdFlips      = $rdFlips
        DmgCleared   = $dmgCleared
        BrakeFight   = $brakeFight
        ShiftLoop    = $shiftLoop
    }
}

$base = Get-TraceMetrics -Path $BaselineLog
$cand = Get-TraceMetrics -Path $CandidateLog

function Format-Row {
    param(
        [string]$Name,
        [string]$BaseVal,
        [string]$CandVal,
        [string]$DeltaVal
    )
    return ("{0,-18} | {1,14} | {2,14} | {3,14}" -f $Name, $BaseVal, $CandVal, $DeltaVal)
}

function Format-Signed {
    param([double]$Delta, [string]$Suffix = '')
    if ($Delta -gt 0) { return ("+{0}{1}" -f $Delta, $Suffix) }
    return ("{0}{1}" -f $Delta, $Suffix)
}

Write-Output ("Baseline : {0}" -f $BaselineLog)
Write-Output ("Candidate: {0}" -f $CandidateLog)
Write-Output ("-" * 69)
Write-Output (Format-Row "KPI" "Baseline" "Candidate" "Delta")
Write-Output ("-" * 69)
Write-Output (Format-Row "AI_COP lines"  $base.AiCopLines $cand.AiCopLines (Format-Signed ($cand.AiCopLines - $base.AiCopLines)))
Write-Output (Format-Row "RESCUE_5S"     $base.Rescue5s   $cand.Rescue5s   (Format-Signed ($cand.Rescue5s - $base.Rescue5s)))
Write-Output (Format-Row "STALLED"       ("{0} ({1:0.00}%)" -f $base.Stalled, $base.StalledPct) ("{0} ({1:0.00}%)" -f $cand.Stalled, $cand.StalledPct) (Format-Signed ($cand.Stalled - $base.Stalled)))
Write-Output (Format-Row "STALLED %"     ("{0:0.00}%" -f $base.StalledPct) ("{0:0.00}%" -f $cand.StalledPct) (Format-Signed ([math]::Round($cand.StalledPct - $base.StalledPct, 2)) "%"))
Write-Output (Format-Row "D > 250 m"     ("{0} ({1:0.00}%)" -f $base.DistGt250, $base.DistGt250Pct) ("{0} ({1:0.00}%)" -f $cand.DistGt250, $cand.DistGt250Pct) (Format-Signed ($cand.DistGt250 - $base.DistGt250)))
Write-Output (Format-Row "D > 250 m %"   ("{0:0.00}%" -f $base.DistGt250Pct) ("{0:0.00}%" -f $cand.DistGt250Pct) (Format-Signed ([math]::Round($cand.DistGt250Pct - $base.DistGt250Pct, 2)) "%"))
Write-Output (Format-Row "Rd=1->0 flips" $base.RdFlips    $cand.RdFlips    (Format-Signed ($cand.RdFlips - $base.RdFlips)))
Write-Output (Format-Row "DMG_CLEARED"   $base.DmgCleared $cand.DmgCleared (Format-Signed ($cand.DmgCleared - $base.DmgCleared)))
Write-Output (Format-Row "BRAKE_FIGHT"   $base.BrakeFight $cand.BrakeFight (Format-Signed ($cand.BrakeFight - $base.BrakeFight)))
Write-Output (Format-Row "SHIFT_LOOP"    $base.ShiftLoop  $cand.ShiftLoop  (Format-Signed ($cand.ShiftLoop - $base.ShiftLoop)))
Write-Output ("-" * 69)

exit 0
