<#
.SYNOPSIS
    Generates a self-contained HTML incident & telemetry report from a DrivingDebugger session directory.
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\analyze_incidents.ps1 -SessionDir C:\mtmod\logs\sessions\session_20261215_180000
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $false)]
    [string]$SessionDir = '',

    [Parameter(Mandatory = $false)]
    [string]$OutHtml = '',

    [Parameter(Mandatory = $false)]
    [string]$MapImage = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

if ([string]::IsNullOrWhiteSpace($SessionDir)) {
    $sessionsRoot = 'C:\mtmod\logs\sessions'
    if (-not (Test-Path -LiteralPath $sessionsRoot)) {
        throw "Sessions root not found: $sessionsRoot"
    }
    $latest = Get-ChildItem -LiteralPath $sessionsRoot -Directory -Filter 'session_*' |
              Sort-Object Name -Descending |
              Select-Object -First 1
    if (-not $latest) {
        throw "No session_* directories found under $sessionsRoot"
    }
    $SessionDir = $latest.FullName
}

if (-not (Test-Path -LiteralPath $SessionDir)) {
    throw "Session directory not found: $SessionDir"
}

if ([string]::IsNullOrWhiteSpace($OutHtml)) {
    $OutHtml = Join-Path $SessionDir 'report.html'
}

function Read-JsonLines {
    param([string]$Path)
    $list = New-Object System.Collections.Generic.List[object]
    if (-not (Test-Path -LiteralPath $Path)) {
        return ,@()
    }
    foreach ($line in [System.IO.File]::ReadLines($Path)) {
        $trimmed = $line.Trim()
        if ([string]::IsNullOrEmpty($trimmed)) { continue }
        try {
            $obj = $trimmed | ConvertFrom-Json
            if ($null -ne $obj) {
                $list.Add($obj)
            }
        } catch {
            # Skip partially flushed trailing lines cleanly
        }
    }
    return ,$list.ToArray()
}

$eventsPath = Join-Path $SessionDir 'events.jsonl'
$playerPath = Join-Path $SessionDir 'player.jsonl'
$copsDir = Join-Path $SessionDir 'cops'
$incDir = Join-Path $SessionDir 'incidents'

$events = Read-JsonLines -Path $eventsPath
$playerFrames = Read-JsonLines -Path $playerPath

$copsList = New-Object System.Collections.Generic.List[object]
if (Test-Path -LiteralPath $copsDir) {
    foreach ($f in (Get-ChildItem -LiteralPath $copsDir -File -Filter '*.jsonl' | Sort-Object Name)) {
        $frames = Read-JsonLines -Path $f.FullName
        $copsList.Add([pscustomobject]@{
            id     = $f.BaseName
            file   = $f.Name
            frames = $frames
        })
    }
}

$incidentsList = New-Object System.Collections.Generic.List[object]
if (Test-Path -LiteralPath $incDir) {
    foreach ($f in (Get-ChildItem -LiteralPath $incDir -File -Filter '*.jsonl' | Sort-Object Name)) {
        $raw = Read-JsonLines -Path $f.FullName
        $header = $null
        $frames = New-Object System.Collections.Generic.List[object]
        foreach ($row in $raw) {
            $isHdr = ($row.PSObject.Properties.Name -contains 'header') -and ($row.header -eq $true)
            if ($isHdr) {
                $header = $row
            } else {
                $frames.Add($row)
            }
        }
        $mistake = if ($header -and ($header.PSObject.Properties.Name -contains 'mistake')) { [string]$header.mistake } else { 'Incident' }
        $copId = if ($header -and ($header.PSObject.Properties.Name -contains 'copId')) { [int]$header.copId } else { 0 }
        $vehClass = if ($header -and ($header.PSObject.Properties.Name -contains 'vehClass')) { [string]$header.vehClass } else { 'Unknown' }
        $triggerTs = if ($header -and ($header.PSObject.Properties.Name -contains 'triggerTs')) { [int64]$header.triggerTs } elseif ($frames.Count -gt 0) { [int64]$frames[0].ts } else { 0 }

        $incidentsList.Add([pscustomobject]@{
            id        = $f.BaseName
            file      = $f.Name
            mistake   = $mistake
            copId     = $copId
            vehClass  = $vehClass
            triggerTs = $triggerTs
            frames    = $frames.ToArray()
        })
    }
}

$scriptRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
if ([string]::IsNullOrWhiteSpace($MapImage)) {
    $candidates = @(
        (Join-Path $SessionDir 'map.png'),
        (Join-Path $scriptRoot 'assets\jeju_map.png')
    )
    foreach ($c in $candidates) {
        if (Test-Path -LiteralPath $c) { $MapImage = $c; break }
    }
}

$mapDataUri = ''
if (-not [string]::IsNullOrWhiteSpace($MapImage) -and (Test-Path -LiteralPath $MapImage)) {
    $fi = Get-Item -LiteralPath $MapImage
    if ($fi.Length -gt 0 -and $fi.Length -le 10485760) {
        $bytes = [System.IO.File]::ReadAllBytes($MapImage)
        $b64 = [Convert]::ToBase64String($bytes)
        $ext = [System.IO.Path]::GetExtension($MapImage).ToLowerInvariant().TrimStart('.')
        if ($ext -eq 'jpg') { $ext = 'jpeg' }
        $mapDataUri = "data:image/$ext;base64,$b64"
    }
}

$mapMeta = $null
foreach ($mp in @((Join-Path $SessionDir 'map_meta.json'), (Join-Path $scriptRoot 'assets\jeju_map_meta.json'))) {
    if (Test-Path -LiteralPath $mp) {
        try {
            $mapMeta = (Get-Content -LiteralPath $mp -Raw) | ConvertFrom-Json
            break
        } catch {}
    }
}

$roadOverlay = $null
$roadOverlayPath = Join-Path $SessionDir 'road_overlay.json'
if (Test-Path -LiteralPath $roadOverlayPath) {
    try {
        $roadOverlay = (Get-Content -LiteralPath $roadOverlayPath -Raw) | ConvertFrom-Json
    } catch {}
}

$payloadObj = [pscustomobject]@{
    sessionName = (Split-Path -Leaf $SessionDir)
    events      = $events
    player      = $playerFrames
    cops        = $copsList.ToArray()
    incidents   = $incidentsList.ToArray()
    mapMeta     = $mapMeta
    mapImage    = $mapDataUri
    roadOverlay = $roadOverlay
}

$jsonPayload = $payloadObj | ConvertTo-Json -Depth 10 -Compress
# Prevent premature </script> termination inside embedded JSON
$jsonPayload = $jsonPayload -replace '</script', '<\/script'

$html = @'
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>PoliceAI Driving Mistake Report</title>
<style>
  :root {
    --bg: #0c0f16;
    --panel: #131824;
    --panel2: #192030;
    --border: #283349;
    --text: #e6edf7;
    --muted: #8b9bb4;
    --accent: #38bdf8;
    --amber: #f59e0b;
    --red: #ef4444;
    --green: #22c55e;
    --magenta: #e879f9;
    --yellow: #facc15;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: "Segoe UI", system-ui, -apple-system, sans-serif;
    background: var(--bg); color: var(--text); font-size: 13px;
  }
  header {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
    padding: 12px 18px; background: #101521; border-bottom: 1px solid var(--border); gap: 12px;
  }
  header h1 { margin: 0; font-size: 16px; letter-spacing: 0.4px; color: var(--accent); }
  .stats { display: flex; flex-wrap: wrap; gap: 10px; }
  .chip {
    background: var(--panel2); border: 1px solid var(--border); border-radius: 6px;
    padding: 4px 10px; font-size: 12px; color: var(--text);
  }
  .chip.warn { border-color: rgba(239,68,68,0.5); color: #fca5a5; }
  .layout {
    display: grid; grid-template-columns: 310px 1fr; min-height: calc(100vh - 54px);
  }
  aside {
    background: var(--panel); border-right: 1px solid var(--border);
    display: flex; flex-direction: column; max-height: calc(100vh - 54px);
  }
  .tabs { display: flex; border-bottom: 1px solid var(--border); }
  .tab-btn {
    flex: 1; background: transparent; border: none; color: var(--muted);
    padding: 10px 6px; cursor: pointer; font-weight: 600; border-bottom: 2px solid transparent;
  }
  .tab-btn.active { color: var(--accent); border-bottom-color: var(--accent); background: rgba(56,189,248,0.06); }
  .list { overflow-y: auto; padding: 8px; flex: 1; }
  .item {
    padding: 9px 10px; margin-bottom: 6px; border-radius: 6px; cursor: pointer;
    background: var(--panel2); border: 1px solid var(--border);
  }
  .item:hover { border-color: var(--accent); }
  .item.selected { border-color: var(--accent); background: rgba(56,189,248,0.12); }
  .item-title { font-weight: 600; display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  .item-sub { font-size: 11px; color: var(--muted); margin-top: 3px; }
  .badge {
    font-size: 10px; padding: 2px 6px; border-radius: 4px; font-weight: 700;
    background: rgba(239,68,68,0.2); color: #fca5a5; border: 1px solid rgba(239,68,68,0.45);
  }
  .badge.cop { background: rgba(56,189,248,0.16); color: #7dd3fc; border-color: rgba(56,189,248,0.4); }
  main { padding: 14px 18px; overflow-y: auto; }
  .controls {
    display: flex; flex-wrap: wrap; align-items: center; gap: 10px;
    background: var(--panel); border: 1px solid var(--border); border-radius: 8px;
    padding: 10px 14px; margin-bottom: 14px;
  }
  .controls input[type=range] { flex: 1; min-width: 180px; }
  button.btn {
    background: var(--panel2); color: var(--text); border: 1px solid var(--border);
    border-radius: 5px; padding: 5px 10px; cursor: pointer; font-size: 12px;
  }
  button.btn:hover { border-color: var(--accent); color: var(--accent); }
  .grid-top { display: grid; grid-template-columns: 1.15fr 1fr; gap: 14px; margin-bottom: 14px; }
  .card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 8px;
    padding: 10px 12px;
  }
  .card h2 {
    margin: 0 0 8px 0; font-size: 13px; color: var(--accent);
    display: flex; justify-content: space-between; align-items: center;
  }
  svg.plot { width: 100%; height: auto; background: #090c12; border: 1px solid #1f293d; border-radius: 6px; display: block; }
  .legend { display: flex; flex-wrap: wrap; gap: 10px; margin-top: 6px; font-size: 11px; color: var(--muted); }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }
  .charts { display: grid; grid-template-columns: 1fr 1fr; gap: 14px; margin-bottom: 14px; }
  table.kv { width: 100%; border-collapse: collapse; font-size: 12px; }
  table.kv td { padding: 4px 6px; border-bottom: 1px solid #1e2638; }
  table.kv td.k { color: var(--muted); width: 42%; }
  table.kv td.v { font-family: Consolas, monospace; color: var(--text); }
  .events-table { width: 100%; border-collapse: collapse; font-size: 12px; }
  .events-table th, .events-table td { text-align: left; padding: 6px 8px; border-bottom: 1px solid var(--border); }
  .events-table th { color: var(--accent); background: var(--panel2); position: sticky; top: 0; }
  .empty { color: var(--muted); padding: 24px; text-align: center; }
  @media (max-width: 1100px) {
    .layout { grid-template-columns: 1fr; }
    .grid-top, .charts { grid-template-columns: 1fr; }
  }
</style>
</head>
<body>
<header>
  <h1>Motor Town PoliceAI — Driving Mistake &amp; Telemetry Analyzer</h1>
  <div style="display:flex;flex-wrap:wrap;align-items:center;gap:10px;">
    <label class="btn" style="display:inline-block;cursor:pointer;background:#192030;border:1px solid #283349;border-radius:5px;padding:4px 10px;">
      Load Map PNG <input type="file" id="mapFileInput" accept="image/*" style="display:none" onchange="handleMapUpload(this)" />
    </label>
    <div class="stats" id="headerStats"></div>
  </div>
</header>
<div class="layout">
  <aside>
    <div class="tabs">
      <button class="tab-btn active" id="tabInc" onclick="switchTab('incidents')">Incidents</button>
      <button class="tab-btn" id="tabCops" onclick="switchTab('cops')">Cops</button>
      <button class="tab-btn" id="tabMap" onclick="switchTab('map')">Full Map</button>
      <button class="tab-btn" id="tabEvt" onclick="switchTab('events')">Events</button>
    </div>
    <div class="list" id="sidebarList"></div>
  </aside>
  <main id="mainView"></main>
</div>

<script id="session-data" type="application/json">__JSON_PAYLOAD__</script>
<script>
const DATA = JSON.parse(document.getElementById('session-data').textContent);
let activeTab = 'incidents';
let selectedKind = null; // 'incident' | 'cop' | 'map' | 'events'
let selectedIndex = 0;
let frameIdx = 0;
let loadedMapImg = null;
let mapOpacity = 0.72;
let showMapBg = true;
let showRoadGraph = true;
let showWhiskers = true;
let mapView = { zoom: 1.0, panX: 0, panY: 0, initialized: false };

if (DATA.mapImage) {
  const img = new Image();
  img.onload = () => { loadedMapImg = img; renderMain(); };
  img.src = DATA.mapImage;
}

function handleMapUpload(input) {
  const file = input.files && input.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = ev => {
    const img = new Image();
    img.onload = () => { loadedMapImg = img; renderMain(); };
    img.src = ev.target.result;
  };
  reader.readAsDataURL(file);
}

function getWorldBounds() {
  if (DATA.mapMeta && DATA.mapMeta.worldMin && DATA.mapMeta.worldMax) {
    return {
      minX: DATA.mapMeta.worldMin[0], minY: DATA.mapMeta.worldMin[1],
      maxX: DATA.mapMeta.worldMax[0], maxY: DATA.mapMeta.worldMax[1],
      hasMeta: true
    };
  }
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  const expand = (x, y) => {
    if (!isFinite(x) || !isFinite(y)) return;
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  };
  for (const p of (DATA.player || [])) { if (p.pos) expand(p.pos[0], p.pos[1]); }
  for (const c of (DATA.cops || [])) {
    for (const f of (c.frames || [])) { if (f.pos) expand(f.pos[0], f.pos[1]); }
  }
  if (DATA.roadOverlay && DATA.roadOverlay.edges) {
    for (const e of DATA.roadOverlay.edges) { expand(e[0], e[1]); expand(e[2], e[3]); }
  }
  if (!isFinite(minX)) return { minX: -200000, minY: -200000, maxX: 200000, maxY: 200000, hasMeta: false };
  const pad = Math.max(maxX - minX, maxY - minY) * 0.08 + 5000;
  return { minX: minX - pad, minY: minY - pad, maxX: maxX + pad, maxY: maxY + pad, hasMeta: false };
}

function esc(s) {
  return String(s == null ? '' : s)
    .replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
}

function fmt(v, d = 2) {
  return (typeof v === 'number' && isFinite(v)) ? v.toFixed(d) : '0';
}

function renderHeader() {
  const counts = {};
  for (const inc of (DATA.incidents || [])) {
    counts[inc.mistake] = (counts[inc.mistake] || 0) + 1;
  }
  let roadFrames = 0, remLe2 = 0, conflict = 0, ttcHits = 0;
  for (const c of (DATA.cops || [])) {
    for (const f of (c.frames || [])) {
      if (f.limiter && f.limiter.winningLimiter === 'TRAFFIC_TTC') ttcHits++;
      if (f.mode === 'PURSUIT_ROAD') {
        roadFrames++;
        const rem = (f.pathCount || 0) - (f.pathCursor || 0);
        if (rem <= 2) remLe2++;
        const pp = (f.steer && f.steer.ppAngle) || 0;
        const stH = (f.steer && f.steer.stanleyHeadingErr) || 0;
        if (Math.abs(pp) > 0.08 && Math.abs(stH) > 0.08 && (pp * stH < 0)) conflict++;
      }
    }
  }
  const remPct = roadFrames ? ((100 * remLe2 / roadFrames).toFixed(1) + '%') : '0%';
  const confPct = roadFrames ? ((100 * conflict / roadFrames).toFixed(1) + '%') : '0%';
  const parts = [
    `<span class="chip">Session: <b>${esc(DATA.sessionName)}</b></span>`,
    `<span class="chip ${(DATA.incidents || []).length ? 'warn' : ''}">Incidents: <b>${(DATA.incidents || []).length}</b></span>`,
    `<span class="chip">Cops: <b>${(DATA.cops || []).length}</b></span>`,
    `<span class="chip ${roadFrames && (remLe2 / roadFrames > 0.1) ? 'warn' : ''}">rem&lt;=2: <b>${remPct}</b></span>`,
    `<span class="chip ${roadFrames && (conflict / roadFrames > 0.1) ? 'warn' : ''}">pp*stH&lt;0: <b>${confPct}</b></span>`,
    `<span class="chip">TRAFFIC_TTC: <b>${ttcHits}</b></span>`
  ];
  for (const [k, v] of Object.entries(counts)) {
    parts.push(`<span class="chip warn">${esc(k)}: <b>${v}</b></span>`);
  }
  document.getElementById('headerStats').innerHTML = parts.join('');
}

function switchTab(tab) {
  activeTab = tab;
  document.getElementById('tabInc').classList.toggle('active', tab === 'incidents');
  document.getElementById('tabCops').classList.toggle('active', tab === 'cops');
  document.getElementById('tabMap').classList.toggle('active', tab === 'map');
  document.getElementById('tabEvt').classList.toggle('active', tab === 'events');
  renderSidebar();
  if (tab === 'events') {
    selectedKind = 'events';
    renderMain();
  } else if (tab === 'map') {
    selectedKind = 'map';
    renderMain();
  } else if (tab === 'incidents' && (DATA.incidents || []).length > 0) {
    selectItem('incident', 0);
  } else if (tab === 'cops' && (DATA.cops || []).length > 0) {
    selectItem('cop', 0);
  } else {
    renderMain();
  }
}

function renderSidebar() {
  const el = document.getElementById('sidebarList');
  if (activeTab === 'incidents') {
    const arr = DATA.incidents || [];
    if (!arr.length) { el.innerHTML = '<div class="empty">No incidents recorded.</div>'; return; }
    el.innerHTML = arr.map((inc, i) => `
      <div class="item ${selectedKind === 'incident' && selectedIndex === i ? 'selected' : ''}"
           onclick="selectItem('incident', ${i})">
        <div class="item-title">
          <span>Cop #${inc.copId} (${esc(inc.vehClass)})</span>
          <span class="badge">${esc(inc.mistake)}</span>
        </div>
        <div class="item-sub">ts=${inc.triggerTs} ms &bull; ${(inc.frames || []).length} frames</div>
      </div>
    `).join('');
  } else if (activeTab === 'cops') {
    const arr = DATA.cops || [];
    if (!arr.length) { el.innerHTML = '<div class="empty">No cop traces recorded.</div>'; return; }
    el.innerHTML = arr.map((c, i) => {
      const mCount = (c.frames || []).filter(f => (f.activeMistakeMask || 0) !== 0).length;
      return `
        <div class="item ${selectedKind === 'cop' && selectedIndex === i ? 'selected' : ''}"
             onclick="selectItem('cop', ${i})">
          <div class="item-title">
            <span>${esc(c.id)}</span>
            <span class="badge ${mCount ? '' : 'cop'}">${mCount ? mCount + ' flags' : 'OK'}</span>
          </div>
          <div class="item-sub">${(c.frames || []).length} frames</div>
        </div>
      `;
    }).join('');
  } else if (activeTab === 'map') {
    const arr = DATA.incidents || [];
    el.innerHTML = `
      <div class="item selected">
        <div class="item-title"><span>Full Island Map</span><span class="badge cop">${arr.length} pins</span></div>
        <div class="item-sub">Scroll to zoom, drag to pan, click any incident pin to inspect</div>
      </div>
    ` + arr.map((inc, i) => `
      <div class="item" onclick="switchTab('incidents');selectItem('incident', ${i});">
        <div class="item-title"><span>#${inc.copId} ${esc(inc.vehClass)}</span><span class="badge">${esc(inc.mistake)}</span></div>
        <div class="item-sub">ts=${inc.triggerTs} ms</div>
      </div>
    `).join('');
  } else {
    const types = [...new Set((DATA.events || []).map(e => e.type))];
    el.innerHTML = `
      <div class="item selected" onclick="selectedKind='events';renderMain();">
        <div class="item-title"><span>All Session Events</span><span class="badge cop">${(DATA.events || []).length}</span></div>
        <div class="item-sub">Types: ${esc(types.join(', ') || 'None')}</div>
      </div>
    `;
  }
}

function selectItem(kind, idx) {
  selectedKind = kind;
  selectedIndex = idx;
  if (kind === 'incident') {
    const inc = DATA.incidents[idx];
    const frames = inc.frames || [];
    let trig = 0;
    for (let i = 0; i < frames.length; i++) {
      if (frames[i].ts >= inc.triggerTs) { trig = i; break; }
    }
    frameIdx = trig;
  } else {
    frameIdx = 0;
  }
  renderSidebar();
  renderMain();
}

function setFrame(idx) {
  const frames = getActiveFrames();
  if (!frames.length) return;
  frameIdx = Math.max(0, Math.min(frames.length - 1, idx));
  renderMain();
}

function getActiveFrames() {
  if (selectedKind === 'incident' && DATA.incidents[selectedIndex]) {
    return DATA.incidents[selectedIndex].frames || [];
  }
  if (selectedKind === 'cop' && DATA.cops[selectedIndex]) {
    return DATA.cops[selectedIndex].frames || [];
  }
  return [];
}

function buildTrajectorySvg(frames, curIdx) {
  const W = 540, H = 380, PAD = 28;
  const pts = [];
  for (const f of frames) {
    if (f.pos && f.pos.length >= 2) pts.push({ x: f.pos[0], y: f.pos[1] });
    if (f.playerPos && f.playerPos.length >= 2 && (f.playerPos[0] !== 0 || f.playerPos[1] !== 0)) {
      pts.push({ x: f.playerPos[0], y: f.playerPos[1] });
    }
  }
  const f = frames[curIdx] || {};
  if (f.steer && f.steer.aimPoint && f.steer.aimPoint.length >= 2) {
    pts.push({ x: f.steer.aimPoint[0], y: f.steer.aimPoint[1] });
  }
  if (f.pathPts) {
    for (const p of f.pathPts) {
      if (p && p.length >= 2) pts.push({ x: p[0], y: p[1] });
    }
  }
  if (f.hasNearestCiv && f.nearestCivPos && f.nearestCivPos.length >= 2) {
    pts.push({ x: f.nearestCivPos[0], y: f.nearestCivPos[1] });
  }
  if (!pts.length) {
    return `<svg class="plot" viewBox="0 0 ${W} ${H}"><text x="20" y="30" fill="#8b9bb4">No spatial coordinates</text></svg>`;
  }

  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const p of pts) {
    if (p.x < minX) minX = p.x;
    if (p.x > maxX) maxX = p.x;
    if (p.y < minY) minY = p.y;
    if (p.y > maxY) maxY = p.y;
  }
  const span = Math.max(maxX - minX, maxY - minY, 1500);
  const cx = 0.5 * (minX + maxX);
  const cy = 0.5 * (minY + maxY);
  const scale = (Math.min(W, H) - 2 * PAD) / span;
  const sx = x => (W * 0.5 + (x - cx) * scale).toFixed(1);
  const sy = y => (H * 0.5 + (y - cy) * scale).toFixed(1);

  const copPoly = frames.filter(r => r.pos).map(r => `${sx(r.pos[0])},${sy(r.pos[1])}`).join(' ');
  const plyPoly = frames.filter(r => r.playerPos && (r.playerPos[0] !== 0 || r.playerPos[1] !== 0))
                        .map(r => `${sx(r.playerPos[0])},${sy(r.playerPos[1])}`).join(' ');
  const pathPoly = (f.pathPts || []).map(p => `${sx(p[0])},${sy(p[1])}`).join(' ');

  let svg = `<svg class="plot" viewBox="0 0 ${W} ${H}">`;
  if (showMapBg && loadedMapImg) {
    const wb = getWorldBounds();
    const imgX = Number(sx(wb.minX));
    const imgY = Number(sy(wb.minY));
    const imgW = (wb.maxX - wb.minX) * scale;
    const imgH = (wb.maxY - wb.minY) * scale;
    svg += `<image href="${esc(loadedMapImg.src)}" x="${imgX.toFixed(1)}" y="${imgY.toFixed(1)}" width="${imgW.toFixed(1)}" height="${imgH.toFixed(1)}" opacity="${mapOpacity}" preserveAspectRatio="none" />`;
  }
  if (showRoadGraph && DATA.roadOverlay && DATA.roadOverlay.edges) {
    let segs = '';
    for (const e of DATA.roadOverlay.edges) {
      if ((e[0] < minX - 5000 && e[2] < minX - 5000) || (e[0] > maxX + 5000 && e[2] > maxX + 5000)) continue;
      if ((e[1] < minY - 5000 && e[3] < minY - 5000) || (e[1] > maxY + 5000 && e[3] > maxY + 5000)) continue;
      segs += `<line x1="${sx(e[0])}" y1="${sy(e[1])}" x2="${sx(e[2])}" y2="${sy(e[3])}" stroke="${e[4] ? '#334155' : '#4b3621'}" stroke-width="1.2" opacity="0.75" />`;
    }
    svg += segs;
  }
  if (showWhiskers && f.pos && f.whiskerDist && typeof f.yawDeg === 'number') {
    const yawRad = f.yawDeg * Math.PI / 180;
    const angs = [0, -0.38, 0.38, -0.78, 0.78];
    for (let wi = 0; wi < 5; wi++) {
      const wd = Math.min(f.whiskerDist[wi] || 2000, 2000);
      if (wd <= 1) continue;
      const a = yawRad + angs[wi];
      const wx = f.pos[0] + Math.cos(a) * wd;
      const wy = f.pos[1] + Math.sin(a) * wd;
      const hit = (f.whiskerDist[wi] || 1e6) < 1950;
      svg += `<line x1="${sx(f.pos[0])}" y1="${sy(f.pos[1])}" x2="${sx(wx)}" y2="${sy(wy)}" stroke="${hit ? '#f97316' : '#475569'}" stroke-width="1.2" stroke-dasharray="3,2" opacity="0.8" />`;
    }
  }
  if (plyPoly) svg += `<polyline fill="none" stroke="#22c55e" stroke-width="2" stroke-dasharray="4,3" points="${plyPoly}" />`;
  if (copPoly) svg += `<polyline fill="none" stroke="#38bdf8" stroke-width="2.4" points="${copPoly}" />`;
  if (pathPoly) svg += `<polyline fill="none" stroke="#06b6d4" stroke-width="2" points="${pathPoly}" />`;

  for (let i = 0; i < frames.length; i++) {
    const r = frames[i];
    if ((r.activeMistakeMask || 0) !== 0 && r.pos) {
      svg += `<circle cx="${sx(r.pos[0])}" cy="${sy(r.pos[1])}" r="3.5" fill="#ef4444" />`;
    }
  }

  if (f.pos && f.steer && f.steer.aimPoint) {
    svg += `<line x1="${sx(f.pos[0])}" y1="${sy(f.pos[1])}" x2="${sx(f.steer.aimPoint[0])}" y2="${sy(f.steer.aimPoint[1])}" stroke="#facc15" stroke-width="2" />`;
    svg += `<circle cx="${sx(f.steer.aimPoint[0])}" cy="${sy(f.steer.aimPoint[1])}" r="4" fill="#facc15" />`;
  }
  if (f.hasNearestCiv && f.nearestCivPos) {
    svg += `<rect x="${Number(sx(f.nearestCivPos[0])) - 4}" y="${Number(sy(f.nearestCivPos[1])) - 4}" width="8" height="8" fill="#e879f9" />`;
  }
  if (f.playerPos && (f.playerPos[0] !== 0 || f.playerPos[1] !== 0)) {
    svg += `<circle cx="${sx(f.playerPos[0])}" cy="${sy(f.playerPos[1])}" r="5" fill="#22c55e" stroke="#090c12" stroke-width="1.5" />`;
  }
  if (f.pos) {
    svg += `<circle cx="${sx(f.pos[0])}" cy="${sy(f.pos[1])}" r="6" fill="#facc15" stroke="#090c12" stroke-width="1.5" />`;
  }
  svg += `</svg>`;
  return svg;
}

function buildTimelineSvg(frames, curIdx, title, yMin, yMax, series) {
  const W = 560, H = 200, PL = 40, PR = 12, PT = 14, PB = 22;
  const cw = W - PL - PR;
  const ch = H - PT - PB;
  const n = frames.length;
  const mapX = i => (n <= 1) ? PL : (PL + (i / (n - 1)) * cw);
  const mapY = v => {
    const cl = Math.max(yMin, Math.min(yMax, v));
    return PT + ch - ((cl - yMin) / (yMax - yMin || 1)) * ch;
  };

  let svg = `<svg class="plot" viewBox="0 0 ${W} ${H}">`;
  // Grid lines
  for (let g = 0; g <= 4; g++) {
    const val = yMin + (g / 4) * (yMax - yMin);
    const yy = mapY(val).toFixed(1);
    svg += `<line x1="${PL}" y1="${yy}" x2="${W - PR}" y2="${yy}" stroke="#1c2436" stroke-width="1" />`;
    svg += `<text x="4" y="${Number(yy) + 3}" fill="#64748b" font-size="10">${val.toFixed(1)}</text>`;
  }

  for (const s of series) {
    const pts = frames.map((f, i) => `${mapX(i).toFixed(1)},${mapY(s.get(f)).toFixed(1)}`).join(' ');
    svg += `<polyline fill="none" stroke="${s.color}" stroke-width="${s.w || 1.7}" points="${pts}" />`;
  }

  const cx = mapX(curIdx).toFixed(1);
  svg += `<line x1="${cx}" y1="${PT}" x2="${cx}" y2="${H - PB}" stroke="#facc15" stroke-width="1.5" stroke-dasharray="3,2" />`;
  svg += `</svg>`;
  return svg;
}

function drawFullMap() {
  const cv = document.getElementById('fullMapCanvas');
  if (!cv) return;
  const ctx = cv.getContext('2d');
  const W = cv.width, H = cv.height;
  ctx.fillStyle = '#090c12';
  ctx.fillRect(0, 0, W, H);

  const wb = getWorldBounds();
  const span = Math.max(wb.maxX - wb.minX, wb.maxY - wb.minY, 10000);
  const baseScale = (Math.min(W, H) - 40) / span;
  const cx = 0.5 * (wb.minX + wb.maxX);
  const cy = 0.5 * (wb.minY + wb.maxY);
  const sc = baseScale * mapView.zoom;
  const toX = wx => W * 0.5 + mapView.panX + (wx - cx) * sc;
  const toY = wy => H * 0.5 + mapView.panY + (wy - cy) * sc;

  if (showMapBg && loadedMapImg) {
    ctx.save();
    ctx.globalAlpha = mapOpacity;
    ctx.drawImage(loadedMapImg, toX(wb.minX), toY(wb.minY), (wb.maxX - wb.minX) * sc, (wb.maxY - wb.minY) * sc);
    ctx.restore();
  }

  if (showRoadGraph && DATA.roadOverlay && DATA.roadOverlay.edges) {
    ctx.lineWidth = 1;
    for (const e of DATA.roadOverlay.edges) {
      ctx.strokeStyle = e[4] ? 'rgba(100,116,139,0.55)' : 'rgba(146,64,14,0.45)';
      ctx.beginPath();
      ctx.moveTo(toX(e[0]), toY(e[1]));
      ctx.lineTo(toX(e[2]), toY(e[3]));
      ctx.stroke();
    }
  }

  for (const c of (DATA.cops || [])) {
    const fr = c.frames || [];
    if (fr.length < 2) continue;
    ctx.strokeStyle = 'rgba(56,189,248,0.45)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < fr.length; i += 2) {
      if (!fr[i].pos) continue;
      const px = toX(fr[i].pos[0]), py = toY(fr[i].pos[1]);
      if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
    }
    ctx.stroke();
  }

  const ply = DATA.player || [];
  if (ply.length >= 2) {
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < ply.length; i += 2) {
      if (!ply[i].pos) continue;
      const px = toX(ply[i].pos[0]), py = toY(ply[i].pos[1]);
      if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
    }
    ctx.stroke();
  }

  const pinColor = m => {
    if (m === 'F10Marker') return '#facc15';
    if (m === 'UndersteerRunOff') return '#ef4444';
    if (m === 'OffroadUTurn') return '#e879f9';
    if (m === 'SteerOscillation') return '#a855f7';
    return '#f97316';
  };

  window._mapPins = [];
  (DATA.incidents || []).forEach((inc, idx) => {
    const fr = inc.frames || [];
    if (!fr.length) return;
    let best = fr[0], bd = Infinity;
    for (const f of fr) {
      const d = Math.abs((f.ts || 0) - (inc.triggerTs || 0));
      if (d < bd) { bd = d; best = f; }
    }
    if (!best.pos) return;
    const px = toX(best.pos[0]), py = toY(best.pos[1]);
    window._mapPins.push({ x: px, y: py, idx, label: `#${inc.copId} ${inc.vehClass} - ${inc.mistake}` });
    ctx.fillStyle = pinColor(inc.mistake);
    ctx.strokeStyle = '#090c12';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(px, py, inc.mistake === 'F10Marker' ? 6 : 4.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  });
}

function attachFullMapHandlers() {
  const cv = document.getElementById('fullMapCanvas');
  if (!cv) return;
  let dragging = false, lastX = 0, lastY = 0, moved = false;
  cv.onmousedown = e => { dragging = true; moved = false; lastX = e.clientX; lastY = e.clientY; };
  window.onmouseup = () => { dragging = false; };
  cv.onmousemove = e => {
    if (dragging) {
      const dx = e.clientX - lastX, dy = e.clientY - lastY;
      if (Math.abs(dx) > 2 || Math.abs(dy) > 2) moved = true;
      mapView.panX += dx; mapView.panY += dy;
      lastX = e.clientX; lastY = e.clientY;
      drawFullMap();
      return;
    }
    const r = cv.getBoundingClientRect();
    const mx = (e.clientX - r.left) * (cv.width / r.width);
    const my = (e.clientY - r.top) * (cv.height / r.height);
    const tip = document.getElementById('mapHoverTip');
    let hit = null;
    for (const p of (window._mapPins || [])) {
      if (Math.hypot(p.x - mx, p.y - my) <= 8) { hit = p; break; }
    }
    if (tip) tip.textContent = hit ? hit.label : 'Hover pin to inspect; click pin to jump to frame';
  };
  cv.onclick = e => {
    if (moved) return;
    const r = cv.getBoundingClientRect();
    const mx = (e.clientX - r.left) * (cv.width / r.width);
    const my = (e.clientY - r.top) * (cv.height / r.height);
    for (const p of (window._mapPins || [])) {
      if (Math.hypot(p.x - mx, p.y - my) <= 8) {
        switchTab('incidents');
        selectItem('incident', p.idx);
        break;
      }
    }
  };
  cv.onwheel = e => {
    e.preventDefault();
    const factor = (e.deltaY < 0) ? 1.18 : 0.85;
    mapView.zoom = Math.max(0.4, Math.min(25.0, mapView.zoom * factor));
    drawFullMap();
  };
}

function renderMain() {
  const el = document.getElementById('mainView');
  if (selectedKind === 'map') {
    el.innerHTML = `
      <div class="controls">
        <button class="btn" onclick="mapView={zoom:1,panX:0,panY:0,initialized:true};drawFullMap();">Reset View</button>
        <label><input type="checkbox" ${showMapBg ? 'checked' : ''} onchange="showMapBg=this.checked;drawFullMap();" /> Map Image</label>
        <label><input type="checkbox" ${showRoadGraph ? 'checked' : ''} onchange="showRoadGraph=this.checked;drawFullMap();" /> Road Graph</label>
        <label>Opacity <input type="range" min="0.1" max="1" step="0.05" value="${mapOpacity}" oninput="mapOpacity=Number(this.value);drawFullMap();" style="width:90px" /></label>
        <span id="mapHoverTip" style="color:var(--muted)">Hover pin to inspect; click pin to jump to frame</span>
      </div>
      <div class="card">
        <h2>Motor Town Full-Island Overview ${loadedMapImg ? '(Map Image Loaded)' : '(No Map PNG Yet — Use Load Map PNG or Road Graph)'}</h2>
        <canvas id="fullMapCanvas" width="1100" height="720" style="width:100%;height:auto;background:#090c12;border:1px solid #1f293d;border-radius:6px;cursor:grab"></canvas>
        <div class="legend">
          <span><i class="dot" style="background:#22c55e"></i>Player</span>
          <span><i class="dot" style="background:#38bdf8"></i>Cops</span>
          <span><i class="dot" style="background:#facc15"></i>F10 Marker</span>
          <span><i class="dot" style="background:#ef4444"></i>UndersteerRunOff</span>
          <span><i class="dot" style="background:#f97316"></i>StalledOrWedged</span>
          <span><i class="dot" style="background:#e879f9"></i>OffroadUTurn</span>
          <span><i class="dot" style="background:#a855f7"></i>SteerOscillation</span>
        </div>
      </div>
    `;
    drawFullMap();
    attachFullMapHandlers();
    return;
  }
  if (selectedKind === 'events') {
    const evs = DATA.events || [];
    if (!evs.length) { el.innerHTML = '<div class="empty">No events recorded in events.jsonl.</div>'; return; }
    el.innerHTML = `
      <div class="card">
        <h2>Session Events Log (${evs.length})</h2>
        <table class="events-table">
          <thead><tr><th>Timestamp (ms)</th><th>Type</th><th>Detail</th></tr></thead>
          <tbody>
            ${evs.map(e => `<tr><td>${e.ts}</td><td><b>${esc(e.type)}</b></td><td>${esc(e.detail)}</td></tr>`).join('')}
          </tbody>
        </table>
      </div>
    `;
    return;
  }

  const frames = getActiveFrames();
  if (!frames.length) {
    el.innerHTML = '<div class="empty">Select an incident or cop trace from the sidebar.</div>';
    return;
  }
  const f = frames[frameIdx] || frames[0];
  const st = f.steer || {};
  const lim = f.limiter || {};

  const steerSeries = [
    { name: 'finalSteer', color: '#facc15', w: 2.2, get: r => (r.steer && r.steer.finalSteer) || 0 },
    { name: 'ppAngle', color: '#38bdf8', get: r => (r.steer && r.steer.ppAngle) || 0 },
    { name: 'stanleyHdg', color: '#22c55e', get: r => (r.steer && r.steer.stanleyHeadingErr) || 0 },
    { name: 'stanleyCTE', color: '#a855f7', get: r => (r.steer && r.steer.stanleyCteTerm) || 0 },
    { name: 'yawDamp', color: '#f97316', get: r => (r.steer && r.steer.yawDampTerm) || 0 },
    { name: 'counterSteer', color: '#ef4444', get: r => (r.steer && r.steer.counterSteerTerm) || 0 }
  ];

  const capVal = v => (typeof v === 'number' && isFinite(v) && v < 400) ? v : 220;
  const speedSeries = [
    { name: 'speedKph', color: '#facc15', w: 2.3, get: r => r.speedKph || 0 },
    { name: 'reqTargetKph', color: '#38bdf8', get: r => capVal((r.limiter && r.limiter.requestedTargetKph) || 0) },
    { name: 'roadCap', color: '#22c55e', get: r => capVal(r.limiter && r.limiter.roadLimitCapKph) },
    { name: 'lookaheadCap', color: '#f97316', get: r => capVal(r.limiter && r.limiter.lookaheadBrakeCapKph) },
    { name: 'junctionCap', color: '#ef4444', get: r => capVal(r.limiter && r.limiter.junctionCapKph) },
    { name: 'slipCap', color: '#a855f7', get: r => capVal(r.limiter && r.limiter.slipCapKph) },
    { name: 'trafficTTCCap', color: '#e879f9', get: r => capVal(r.limiter && r.limiter.trafficTTCCapKph) }
  ];

  el.innerHTML = `
    <div class="controls">
      <button class="btn" onclick="setFrame(${frameIdx - 1})">&laquo; Prev</button>
      <input type="range" min="0" max="${frames.length - 1}" value="${frameIdx}" oninput="setFrame(Number(this.value))" />
      <button class="btn" onclick="setFrame(${frameIdx + 1})">Next &raquo;</button>
      <span>Frame <b>${frameIdx + 1}/${frames.length}</b> &bull; ts=<b>${f.ts}</b> &bull; Mode=<b>${esc(f.mode)}</b> &bull; WinLim=<b>${esc(lim.winningLimiter)}</b></span>
    </div>

    <div class="grid-top">
      <div class="card">
        <h2>
          <span>2D Top-Down Trajectory (Cop + Player + Path + Aim)</span>
          <span style="font-size:11px;font-weight:400;color:var(--muted)">
            <label><input type="checkbox" ${showMapBg ? 'checked' : ''} onchange="showMapBg=this.checked;renderMain();" /> Map</label>
            <label style="margin-left:8px"><input type="checkbox" ${showRoadGraph ? 'checked' : ''} onchange="showRoadGraph=this.checked;renderMain();" /> Roads</label>
            <label style="margin-left:8px"><input type="checkbox" ${showWhiskers ? 'checked' : ''} onchange="showWhiskers=this.checked;renderMain();" /> Whiskers</label>
          </span>
        </h2>
        ${buildTrajectorySvg(frames, frameIdx)}
        <div class="legend">
          <span><i class="dot" style="background:#38bdf8"></i>Cop Path</span>
          <span><i class="dot" style="background:#22c55e"></i>Player</span>
          <span><i class="dot" style="background:#06b6d4"></i>A* Path</span>
          <span><i class="dot" style="background:#facc15"></i>Aim Vector</span>
          <span><i class="dot" style="background:#e879f9"></i>Nearest Civ</span>
          <span><i class="dot" style="background:#ef4444"></i>Mistake Frame</span>
        </div>
      </div>

      <div class="card">
        <h2>Frame Inspector (Cop #${f.copId || 0} &bull; ${esc(f.vehClass)})</h2>
        <table class="kv">
          <tr><td class="k">Role / Mode</td><td class="v">${esc(f.role)} / ${esc(f.mode)}</td></tr>
          <tr><td class="k">Speed / ReqTarget</td><td class="v">${fmt(f.speedKph, 1)} / ${fmt(lim.requestedTargetKph, 1)} kph</td></tr>
          <tr><td class="k">Gear / RPM / OnRoad</td><td class="v">${f.gear} / ${fmt(f.rpm, 0)} / onRd=${f.onRoad} brdg=${f.isOnBridge}</td></tr>
          <tr><td class="k">SlipBeta / YawRate</td><td class="v">${fmt(f.slipBetaDeg, 1)} deg / ${fmt(f.yawRateRadS, 2)} rad/s</td></tr>
          <tr><td class="k">Steer (Raw/Clamp/Final)</td><td class="v">${fmt(st.rawSteer, 2)} / ${fmt(st.clampedSteer, 2)} / ${fmt(st.finalSteer, 2)}</td></tr>
          <tr><td class="k">PP / StanHdg / StanCTE</td><td class="v">${fmt(st.ppAngle, 2)} / ${fmt(st.stanleyHeadingErr, 2)} / ${fmt(st.stanleyCteTerm, 2)}</td></tr>
          <tr><td class="k">YawDamp / CounterStr</td><td class="v">${fmt(st.yawDampTerm, 2)} / ${fmt(st.counterSteerTerm, 2)}</td></tr>
          <tr><td class="k">Corridor [L, R]</td><td class="v">[${fmt(st.corridorMinLeftCm, 0)}, ${fmt(st.corridorMaxRightCm, 0)}] cm</td></tr>
          <tr><td class="k">Throttle / Brake / HB / Cl</td><td class="v">${fmt(lim.throttle, 2)} / ${fmt(lim.brake, 2)} / ${fmt(lim.handBrake, 2)} / ${fmt(lim.clutch, 2)}</td></tr>
          <tr><td class="k">Winning Limiter</td><td class="v">${esc(lim.winningLimiter)}</td></tr>
          <tr><td class="k">Curvature / Junction</td><td class="v">${fmt(f.upcomingCurvature, 4)} (junc=${f.isJunctionAhead})</td></tr>
          <tr><td class="k">Nearest Civ (Dist/Lat/TTC)</td><td class="v">${fmt(f.nearestCivDistCm, 0)} cm / ${fmt(f.nearestCivLatCm, 0)} cm / ${fmt(f.nearestCivTTCSec, 2)} s</td></tr>
          <tr><td class="k">Mistake Mask</td><td class="v">0x${(f.activeMistakeMask || 0).toString(16)}</td></tr>
        </table>
      </div>
    </div>

    <div class="charts">
      <div class="card">
        <h2>Synced Steering-Term Timeline</h2>
        ${buildTimelineSvg(frames, frameIdx, 'Steer', -1.2, 1.2, steerSeries)}
        <div class="legend">
          ${steerSeries.map(s => `<span><i class="dot" style="background:${s.color}"></i>${s.name}</span>`).join('')}
        </div>
      </div>
      <div class="card">
        <h2>Synced Speed-Limiter Timeline (kph)</h2>
        ${buildTimelineSvg(frames, frameIdx, 'Speed', 0, 220, speedSeries)}
        <div class="legend">
          ${speedSeries.map(s => `<span><i class="dot" style="background:${s.color}"></i>${s.name}</span>`).join('')}
        </div>
      </div>
    </div>
  `;
}

renderHeader();
if ((DATA.incidents || []).length > 0) {
  switchTab('incidents');
} else if ((DATA.cops || []).length > 0) {
  switchTab('cops');
} else {
  switchTab('events');
}
</script>
</body>
</html>
'@

$finalHtml = $html.Replace('__JSON_PAYLOAD__', $jsonPayload)
[System.IO.File]::WriteAllText($OutHtml, $finalHtml, [System.Text.Encoding]::UTF8)
Write-Output ("Generated report: {0} (Incidents={1}, Cops={2}, Events={3})" -f $OutHtml, $incidentsList.Count, $copsList.Count, $events.Count)
exit 0
