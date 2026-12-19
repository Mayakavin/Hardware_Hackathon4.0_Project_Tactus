#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ===================== WI-FI SOFTAP SETTINGS =====================
const char* AP_SSID = "SCARA-Metrology";
const char* AP_PASS = "12345678";
WebServer server(80);

// ===================== PINOUT (ESP32-S3) =====================
const int PIN_SERVO_BASE   = 9;   // Lower servo (cradle / base)
const int PIN_SERVO_ELBOW  = 10;  // Upper servo (elbow -> probe)
const int PIN_SDA          = 4;   // QMC6309 SDA
const int PIN_SCL          = 5;   // QMC6309 SCL
const int LIMIT_SW1_PIN    = 13;  // Length switch (NO -> GND)
const int LIMIT_SW2_PIN    = 14;  // Breadth switch (NO -> GND)
const int PIN_MISALIGN_LED = 8;   // D8: Misalignment LED (HIGH = misaligned, LOW = aligned)

// ===================== ARM GEOMETRY (mm) =====================
const float L1 = 91.0f;           // Base axis to elbow axis
const float L2 = 91.0f;           // Elbow axis to probe tip

// ===================== MEASURED DECK GEOMETRY (mm) =====================
// Origin (0, 0) = Base Servo Shaft
// +X = Right, +Y = Up (toward the black Mock PCB)
// 0° Straight Line = Down (-Y, toward the open original PCB bay)
const float SHAFT_FROM_LEFT_BORDER = 48.0f; // 45–50 mm measurement
const float BOARD_FROM_LEFT_BORDER = 40.0f; // Mock PCB left edge (~40 mm from left border)

const float BOARD_LEFT_X   = BOARD_FROM_LEFT_BORDER - SHAFT_FROM_LEFT_BORDER; // -8.0 mm
const float BOARD_RIGHT_X  = BOARD_LEFT_X + 100.0f;                           // +92.0 mm
const float BOARD_BOTTOM_Y = 40.0f;                                           // 40 mm above shaft
const float BOARD_TOP_Y    = BOARD_BOTTOM_Y + 50.0f;                          // +90.0 mm

const float LINE_STEP_MM   = 2.0f;   // 2 mm spacing between raster lines
const float PATH_STEP_MM   = 1.5f;   // Smooth micro-step along each line

// ===================== 100 x 50 mm GRID (2 mm RESOLUTION) =====================
// 51 columns along 100 mm length (0..50 -> 0..100 mm from L-Datum)
// 26 rows along 50 mm breadth (0..25 -> 0..50 mm from L-Datum)
// Cell values: 0 = unscanned, 1 = normal, 2 = confirmed anomaly
const int GRID_COLS = 51;
const int GRID_ROWS = 26;
uint8_t gridMap[GRID_ROWS][GRID_COLS];

struct AnomalyPoint {
  float x;
  float y;
  float refMag;
  float peakMag;
};

const int MAX_ANOMALY_LOG = 200;
AnomalyPoint anomalyLog[MAX_ANOMALY_LOG];
int totalAnomalies = 0;

// ===================== SERVO CALIBRATION =====================
const int US_MIN = 500;              // MG90S 0° pulse width (µs)
const int US_MAX = 2400;             // MG90S 180° pulse width (µs)

const float MIN_ANGLE = 5.0f;
const float MAX_ANGLE = 175.0f;

const float BASE_TRIM_DEG  = 0.0f;
const float ELBOW_TRIM_DEG = 0.0f;

// Curl / Triangle Home Pose (folded cleanly above the cradle)
const float CURL_BASE_DEG  = 55.0f;
const float CURL_ELBOW_DEG = 160.0f;

const int STEP_DELAY_MS = 25;

// ===================== LIMIT SWITCH LATCH SETTINGS =====================
const unsigned long HOLD_CONFIRM_MS         = 150;  // Both must stay ON for 150 ms to latch
const unsigned long MISALIGN_PRINT_INTERVAL = 1000; // Print MISALIGNED every 1 s while waiting

bool isAlignedLatch = false;
bool scanCompleted  = false;
bool qmcInitialized = false;
unsigned long bothOnStartMs   = 0;
unsigned long lastMisalignLog = 0;

// ===================== QMC6309 MAGNETOMETER & ANOMALY DETECTOR =====================
uint8_t qmcAddr = 0x7C;

const int   STABLE_COUNT_REQ  = 5;     // 5 consecutive readings within ±3 to lock constant
const float STABLE_TOLERANCE  = 3.0f;  // ±3 units tolerance
const float TRIGGER_DIFF      = 5.0f;  // >5 units difference starts tracking candidate
const int   CONFIRM_SAMPLES   = 4;     // Track next 4 samples to confirm vs forget

enum DetectorState {
  STATE_ACQUIRING_BASELINE,
  STATE_MONITORING,
  STATE_TRACKING_CANDIDATE
};

DetectorState detState = STATE_ACQUIRING_BASELINE;

float baselineMag      = 0.0f;
float stableWindowSum  = 0.0f;
float stableAnchorMag  = 0.0f;
int   stableCount      = 0;

// Candidate tracking variables (stored in board-local mm from L-Datum)
float candBoardX       = 0.0f;
float candBoardY       = 0.0f;
float candPeakMag      = 0.0f;
int   candTrackCount   = 0;
int   candShootCount   = 0;

// Live telemetry variables for the Web Dashboard
float curBoardX        = 0.0f;
float curBoardY        = 0.0f;
float curMag           = 0.0f;
unsigned long lastIdleMagReadMs = 0;

Servo servoBase;
Servo servoElbow;

float curBaseDeg  = CURL_BASE_DEG;
float curElbowDeg = CURL_ELBOW_DEG;

// ===================== EMBEDDED WEB DASHBOARD (PROGMEM) =====================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>SCARA 2-DOF Surface Metrology</title>
<style>
  :root {
    --bg: #0b1120;
    --panel: #111827;
    --border: #1f2937;
    --text: #f3f4f6;
    --muted: #9ca3af;
    --unscanned: #1e293b;
    --normal: #10b981;
    --anomaly: #ef4444;
    --accent: #38bdf8;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    padding: 16px;
    line-height: 1.4;
  }
  .container { max-width: 1180px; margin: 0 auto; }
  header {
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 12px;
    margin-bottom: 16px;
    padding-bottom: 12px;
    border-bottom: 1px solid var(--border);
  }
  .title-block h1 { font-size: 1.25rem; font-weight: 700; letter-spacing: -0.01em; }
  .title-block p { font-size: 0.82rem; color: var(--muted); }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    padding: 6px 14px;
    border-radius: 999px;
    font-size: 0.8rem;
    font-weight: 700;
    letter-spacing: 0.04em;
    text-transform: uppercase;
  }
  .badge-dot { width: 8px; height: 8px; border-radius: 50%; background: currentColor; }
  .state-misaligned { background: rgba(239,68,68,0.16); color: #fca5a5; border: 1px solid rgba(239,68,68,0.45); }
  .state-scanning   { background: rgba(245,158,11,0.16); color: #fcd34d; border: 1px solid rgba(245,158,11,0.45); }
  .state-complete   { background: rgba(16,185,129,0.16); color: #6ee7b7; border: 1px solid rgba(16,185,129,0.45); }

  .telemetry-grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(175px, 1fr));
    gap: 10px;
    margin-bottom: 16px;
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 12px 14px;
  }
  .card-label { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }
  .card-value {
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    font-size: 1.2rem;
    font-weight: 700;
    margin-top: 4px;
  }
  .card-sub { font-size: 0.75rem; color: var(--muted); margin-top: 2px; font-family: ui-monospace, monospace; }

  .tabs {
    display: flex;
    gap: 8px;
    margin-bottom: 12px;
  }
  .tab-btn {
    background: var(--panel);
    color: var(--muted);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 16px;
    font-size: 0.86rem;
    font-weight: 600;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    gap: 8px;
    transition: all 0.15s ease;
  }
  .tab-btn:hover { color: var(--text); border-color: #374151; }
  .tab-btn.active {
    background: #1e293b;
    color: var(--text);
    border-color: var(--accent);
  }
  .count-pill {
    background: rgba(239,68,68,0.2);
    color: #fca5a5;
    border: 1px solid rgba(239,68,68,0.45);
    padding: 1px 7px;
    border-radius: 999px;
    font-size: 0.75rem;
    font-family: ui-monospace, monospace;
  }

  .panel-box {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 16px;
  }
  .hidden { display: none !important; }

  .matrix-header {
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 10px;
    margin-bottom: 12px;
  }
  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 14px;
    font-size: 0.8rem;
    color: var(--muted);
  }
  .legend-item { display: inline-flex; align-items: center; gap: 6px; }
  .swatch { width: 12px; height: 12px; border-radius: 3px; display: inline-block; }
  .swatch-0 { background: var(--unscanned); border: 1px solid #334155; }
  .swatch-1 { background: var(--normal); }
  .swatch-2 { background: var(--anomaly); box-shadow: 0 0 8px rgba(239,68,68,0.8); }

  .cell-inspector {
    font-family: ui-monospace, monospace;
    font-size: 0.82rem;
    background: #0f172a;
    border: 1px solid var(--border);
    padding: 6px 12px;
    border-radius: 6px;
    color: #e2e8f0;
  }

  .matrix-scroll { overflow-x: auto; padding-bottom: 4px; }
  .matrix-layout {
    display: inline-grid;
    grid-template-columns: 46px auto;
    grid-template-rows: 22px auto;
    gap: 4px;
    min-width: 720px;
    width: 100%;
  }
  .x-axis {
    grid-column: 2;
    grid-row: 1;
    display: grid;
    grid-template-columns: repeat(51, minmax(10px, 1fr));
    font-family: ui-monospace, monospace;
    font-size: 0.65rem;
    color: var(--muted);
    align-items: end;
  }
  .x-tick { text-align: center; white-space: nowrap; }
  .y-axis {
    grid-column: 1;
    grid-row: 2;
    display: grid;
    grid-template-rows: repeat(26, 1fr);
    font-family: ui-monospace, monospace;
    font-size: 0.65rem;
    color: var(--muted);
    align-items: center;
    text-align: right;
    padding-right: 6px;
  }
  .grid-map {
    grid-column: 2;
    grid-row: 2;
    display: grid;
    grid-template-columns: repeat(51, minmax(10px, 1fr));
    gap: 2px;
    background: #090d16;
    padding: 4px;
    border-radius: 6px;
    border: 1px solid var(--border);
  }
  .cell {
    aspect-ratio: 1 / 1;
    border-radius: 2px;
    background: var(--unscanned);
    cursor: crosshair;
    transition: transform 0.08s ease;
  }
  .cell:hover {
    outline: 1.5px solid #ffffff;
    transform: scale(1.25);
    z-index: 2;
  }
  .cell.s0 { background: var(--unscanned); }
  .cell.s1 { background: var(--normal); }
  .cell.s2 {
    background: var(--anomaly);
    box-shadow: 0 0 6px rgba(239, 68, 68, 0.85);
  }
  .cell.probe-active {
    outline: 2px solid var(--accent);
    z-index: 3;
  }

  .table-wrap { overflow-x: auto; }
  table {
    width: 100%;
    border-collapse: collapse;
    font-size: 0.86rem;
    font-family: ui-monospace, monospace;
  }
  th, td {
    text-align: left;
    padding: 10px 12px;
    border-bottom: 1px solid var(--border);
  }
  th {
    color: var(--muted);
    font-size: 0.74rem;
    text-transform: uppercase;
    letter-spacing: 0.05em;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  }
  tr:hover td { background: rgba(255,255,255,0.03); }
  .delta-val { color: #fca5a5; font-weight: 700; }
  .empty-msg { color: var(--muted); text-align: center; padding: 28px 12px; font-family: sans-serif; }
</style>
</head>
<body>
<div class="container">
  <header>
    <div class="title-block">
      <h1>SCARA 2-DOF Surface Metrology</h1>
      <p>100 &times; 50 mm QMC6309 Magnetic Field Scanner &bull; 2 mm Resolution (L-Datum Origin)</p>
    </div>
    <div id="stateBadge" class="badge state-misaligned">
      <span class="badge-dot"></span>
      <span id="stateText">CONNECTING...</span>
    </div>
  </header>

  <section class="telemetry-grid">
    <div class="card">
      <div class="card-label">Probe Position (Board)</div>
      <div class="card-value" id="valXY">0.0, 0.0 mm</div>
      <div class="card-sub" id="valAngles">Base 55.0&deg; | Elbow 160.0&deg;</div>
    </div>
    <div class="card">
      <div class="card-label">Live Field |B|</div>
      <div class="card-value" id="valMag">0.00</div>
      <div class="card-sub">QMC6309 Scalar Magnitude</div>
    </div>
    <div class="card">
      <div class="card-label">Baseline Constant</div>
      <div class="card-value" id="valBase">Acquiring...</div>
      <div class="card-sub" id="valBaseSub">Waiting for 5 stable samples</div>
    </div>
    <div class="card">
      <div class="card-label">Deviation |B &minus; Ref|</div>
      <div class="card-value" id="valDiff">0.00</div>
      <div class="card-sub">Trigger threshold &gt; 5.00</div>
    </div>
  </section>

  <div class="tabs">
    <button class="tab-btn active" id="tabMatrixBtn" onclick="switchTab('matrix')">Surface Matrix (100 &times; 50 mm)</button>
    <button class="tab-btn" id="tabAnomBtn" onclick="switchTab('anomalies')">
      Recorded Anomalies <span class="count-pill" id="anomCountPill">0</span>
    </button>
  </div>

  <div id="viewMatrix" class="panel-box">
    <div class="matrix-header">
      <div class="legend">
        <span class="legend-item"><span class="swatch swatch-0"></span>Unscanned (0)</span>
        <span class="legend-item"><span class="swatch swatch-1"></span>Normal (1)</span>
        <span class="legend-item"><span class="swatch swatch-2"></span>Confirmed Anomaly (2)</span>
      </div>
      <div class="cell-inspector" id="cellInspector">Hover or tap a cell to inspect (X, Y)</div>
    </div>
    <div class="matrix-scroll">
      <div class="matrix-layout">
        <div class="x-axis" id="xAxis"></div>
        <div class="y-axis" id="yAxis"></div>
        <div class="grid-map" id="gridMap"></div>
      </div>
    </div>
  </div>

  <div id="viewAnomalies" class="panel-box hidden">
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>#</th>
            <th>X (mm)</th>
            <th>Y (mm)</th>
            <th>Baseline Ref</th>
            <th>Peak Mag</th>
            <th>Delta |Peak &minus; Ref|</th>
          </tr>
        </thead>
        <tbody id="anomTableBody">
          <tr><td colspan="6" class="empty-msg">No surface anomalies recorded yet.</td></tr>
        </tbody>
      </table>
    </div>
  </div>
</div>

<script>
const ROWS = 26, COLS = 51;
const cells = new Array(ROWS * COLS);
const prevGrid = new Array(ROWS * COLS).fill('0');
let lastAnomCount = -1;
let lastActiveIdx = -1;
const statusLabels = ['Unscanned', 'Normal Surface', 'Confirmed Anomaly'];

function buildGrid() {
  const xAxis = document.getElementById('xAxis');
  const yAxis = document.getElementById('yAxis');
  const gridEl = document.getElementById('gridMap');

  for (let c = 0; c < COLS; c++) {
    const t = document.createElement('div');
    t.className = 'x-tick';
    t.textContent = (c % 5 === 0) ? (c * 2) : '';
    xAxis.appendChild(t);
  }
  for (let r = 0; r < ROWS; r++) {
    const t = document.createElement('div');
    t.textContent = (r % 5 === 0) ? (r * 2 + 'mm') : '';
    yAxis.appendChild(t);
  }

  const frag = document.createDocumentFragment();
  for (let r = 0; r < ROWS; r++) {
    for (let c = 0; c < COLS; c++) {
      const idx = r * COLS + c;
      const cell = document.createElement('div');
      cell.className = 'cell s0';
      cell.dataset.r = r;
      cell.dataset.c = c;
      cell.dataset.s = '0';
      cells[idx] = cell;
      frag.appendChild(cell);
    }
  }
  gridEl.appendChild(frag);

  const inspectCell = (e) => {
    const el = e.target;
    if (!el.classList.contains('cell')) return;
    const xMm = parseInt(el.dataset.c, 10) * 2;
    const yMm = parseInt(el.dataset.r, 10) * 2;
    const st = parseInt(el.dataset.s, 10);
    document.getElementById('cellInspector').textContent =
      `(${xMm} mm, ${yMm} mm) — ${statusLabels[st] || 'Unknown'}`;
  };
  gridEl.addEventListener('mousemove', inspectCell);
  gridEl.addEventListener('click', inspectCell);
}

function switchTab(tab) {
  const isMatrix = tab === 'matrix';
  document.getElementById('viewMatrix').classList.toggle('hidden', !isMatrix);
  document.getElementById('viewAnomalies').classList.toggle('hidden', isMatrix);
  document.getElementById('tabMatrixBtn').classList.toggle('active', isMatrix);
  document.getElementById('tabAnomBtn').classList.toggle('active', !isMatrix);
  if (!isMatrix) fetchAnomalies();
}

async function fetchAnomalies() {
  try {
    const res = await fetch('/anomalies');
    if (!res.ok) return;
    const list = await res.json();
    const tbody = document.getElementById('anomTableBody');
    if (!list.length) {
      tbody.innerHTML = '<tr><td colspan="6" class="empty-msg">No surface anomalies recorded yet.</td></tr>';
      return;
    }
    tbody.innerHTML = list.map((a, idx) => {
      const delta = Math.abs(a.peak - a.ref).toFixed(2);
      return `<tr>
        <td>#${idx + 1}</td>
        <td>${a.x.toFixed(1)}</td>
        <td>${a.y.toFixed(1)}</td>
        <td>${a.ref.toFixed(2)}</td>
        <td>${a.peak.toFixed(2)}</td>
        <td class="delta-val">${delta}</td>
      </tr>`;
    }).join('');
  } catch (err) {
    // Ignore transient poll errors
  }
}

async function pollStatus() {
  try {
    const res = await fetch('/status');
    if (res.ok) {
      const d = await res.json();
      const badge = document.getElementById('stateBadge');
      const stateText = document.getElementById('stateText');
      badge.className = 'badge ' + (
        d.state === 'SCAN COMPLETE' ? 'state-complete' :
        d.state === 'ALIGNED / SCANNING' ? 'state-scanning' : 'state-misaligned'
      );
      stateText.textContent = d.state;

      document.getElementById('valXY').textContent = `${d.bx.toFixed(1)}, ${d.by.toFixed(1)} mm`;
      document.getElementById('valAngles').textContent = `Base ${d.bDeg.toFixed(1)}\u00B0 | Elbow ${d.eDeg.toFixed(1)}\u00B0`;
      document.getElementById('valMag').textContent = d.mag.toFixed(2);

      if (d.locked) {
        document.getElementById('valBase').textContent = d.base.toFixed(2);
        document.getElementById('valBaseSub').textContent = 'Baseline locked';
        document.getElementById('valDiff').textContent = d.diff.toFixed(2);
      } else {
        document.getElementById('valBase').textContent = 'Acquiring...';
        document.getElementById('valBaseSub').textContent = 'Stabilizing reference';
        document.getElementById('valDiff').textContent = '0.00';
      }

      document.getElementById('anomCountPill').textContent = d.anomCount;
      if (d.anomCount !== lastAnomCount) {
        lastAnomCount = d.anomCount;
        fetchAnomalies();
      }

      if (d.grid && d.grid.length === ROWS * COLS) {
        for (let i = 0; i < d.grid.length; i++) {
          const ch = d.grid[i];
          if (prevGrid[i] !== ch) {
            prevGrid[i] = ch;
            cells[i].dataset.s = ch;
            cells[i].classList.remove('s0', 's1', 's2');
            cells[i].classList.add('s' + ch);
          }
        }
      }

      if (lastActiveIdx >= 0 && cells[lastActiveIdx]) {
        cells[lastActiveIdx].classList.remove('probe-active');
      }
      if (d.state === 'ALIGNED / SCANNING') {
        const c = Math.max(0, Math.min(COLS - 1, Math.round(d.bx / 2)));
        const r = Math.max(0, Math.min(ROWS - 1, Math.round(d.by / 2)));
        lastActiveIdx = r * COLS + c;
        cells[lastActiveIdx].classList.add('probe-active');
      } else {
        lastActiveIdx = -1;
      }
    }
  } catch (err) {
    // Ignore transient network errors
  } finally {
    setTimeout(pollStatus, 250);
  }
}

buildGrid();
pollStatus();
</script>
</body>
</html>
)rawliteral";

// ===================== WEB SERVER HANDLERS =====================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  static char statusBuf[2048];

  const char* stateStr = "MISALIGNED";
  if (!qmcInitialized) {
    stateStr = "QMC6309 NOT FOUND";
  } else if (scanCompleted) {
    stateStr = "SCAN COMPLETE";
  } else if (isAlignedLatch) {
    stateStr = "ALIGNED / SCANNING";
  }

  bool locked = (detState != STATE_ACQUIRING_BASELINE);
  float diff  = locked ? fabsf(curMag - baselineMag) : 0.0f;

  int offset = snprintf(
    statusBuf, sizeof(statusBuf),
    "{\"state\":\"%s\",\"bx\":%.1f,\"by\":%.1f,\"bDeg\":%.1f,\"eDeg\":%.1f,"
    "\"mag\":%.2f,\"base\":%.2f,\"diff\":%.2f,\"locked\":%s,\"anomCount\":%d,\"grid\":\"",
    stateStr, curBoardX, curBoardY, curBaseDeg, curElbowDeg,
    curMag, baselineMag, diff, locked ? "true" : "false", totalAnomalies
  );

  if (offset > 0 && offset + (GRID_ROWS * GRID_COLS) + 4 < (int)sizeof(statusBuf)) {
    for (int r = 0; r < GRID_ROWS; r++) {
      for (int c = 0; c < GRID_COLS; c++) {
        statusBuf[offset++] = (char)('0' + gridMap[r][c]);
      }
    }
    statusBuf[offset++] = '"';
    statusBuf[offset++] = '}';
    statusBuf[offset]   = '\0';
  }

  server.send(200, "application/json", statusBuf);
}

void handleAnomalies() {
  int count = min(totalAnomalies, MAX_ANOMALY_LOG);
  String json;
  json.reserve(count * 72 + 16);
  json += '[';

  char item[80];
  for (int i = 0; i < count; i++) {
    if (i > 0) json += ',';
    snprintf(item, sizeof(item),
             "{\"x\":%.1f,\"y\":%.1f,\"ref\":%.2f,\"peak\":%.2f}",
             anomalyLog[i].x, anomalyLog[i].y,
             anomalyLog[i].refMag, anomalyLog[i].peakMag);
    json += item;
  }
  json += ']';

  server.send(200, "application/json", json);
}

// ===================== SERVO OUTPUT (µs PRECISION) =====================
int degToMicros(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  return (int)roundf(US_MIN + (deg / 180.0f) * (US_MAX - US_MIN));
}

void writeServos(float baseDeg, float elbowDeg) {
  float b = constrain(baseDeg + BASE_TRIM_DEG, 0.0f, 180.0f);
  float e = constrain(elbowDeg + ELBOW_TRIM_DEG, 0.0f, 180.0f);

  servoBase.writeMicroseconds(degToMicros(b));
  servoElbow.writeMicroseconds(degToMicros(e));

  curBaseDeg  = baseDeg;
  curElbowDeg = elbowDeg;
}

void moveSmoothAngles(float targetBase, float targetElbow, int stepDelayMs = 18) {
  float dB = targetBase - curBaseDeg;
  float dE = targetElbow - curElbowDeg;
  int steps = (int)ceilf(max(fabsf(dB), fabsf(dE)) * 2.0f); // 0.5° increments
  if (steps < 1) steps = 1;

  float startB = curBaseDeg;
  float startE = curElbowDeg;

  for (int i = 1; i <= steps; i++) {
    float t = (float)i / (float)steps;
    writeServos(startB + dB * t, startE + dE * t);
    server.handleClient();
    delay(stepDelayMs);
  }
}

void goToCurlPose() {
  Serial.println("-> Returning to Curl (triangle) pose");
  moveSmoothAngles(CURL_BASE_DEG, CURL_ELBOW_DEG, 18);
}

// ===================== 2-DOF SCARA IK =====================
// (0°, 0°) = Straight Down (-Y)
// +Base = CCW (Down -> Right -> Up), +Elbow = CCW (leftward bend)
bool solveIK(float x, float y, float &outBaseDeg, float &outElbowDeg) {
  float r = hypotf(x, y);
  if (r > (L1 + L2 - 2.0f) || r < 15.0f) {
    Serial.printf("[IK] Out of reach: (%.1f, %.1f) r=%.1f\n", x, y, r);
    return false;
  }

  float cosAlpha = constrain(r / (2.0f * L1), -1.0f, 1.0f);
  float alphaDeg = acosf(cosAlpha) * 180.0f / PI;
  float phiDeg   = atan2f(y, x) * 180.0f / PI;

  float baseDeg  = (phiDeg - alphaDeg) + 90.0f;
  float elbowDeg = 2.0f * alphaDeg;

  if (baseDeg < MIN_ANGLE || baseDeg > MAX_ANGLE ||
      elbowDeg < MIN_ANGLE || elbowDeg > MAX_ANGLE) {
    Serial.printf("[IK] Limit hit at (%.1f, %.1f): B=%.1f E=%.1f\n",
                  x, y, baseDeg, elbowDeg);
    return false;
  }

  outBaseDeg  = baseDeg;
  outElbowDeg = elbowDeg;
  return true;
}

// ===================== QMC6309 LOW-LEVEL DRIVER =====================
bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool initQMC6309() {
  uint8_t candidates[2] = {0x7C, 0x0D};
  bool found = false;

  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      qmcAddr = candidates[i];
      found = true;
      break;
    }
  }
  if (!found) return false;

  writeReg(qmcAddr, 0x0B, 0x80);
  delay(20);
  writeReg(qmcAddr, 0x0B, 0x00);
  delay(10);

  // Control Reg 1 (0x0A): Continuous mode, ODR = 200Hz, OSR = 8
  writeReg(qmcAddr, 0x0A, 0x63);
  // Control Reg 2 (0x0B): Range ±8G, Set/Reset ON
  writeReg(qmcAddr, 0x0B, 0x08);
  delay(20);
  return true;
}

bool readQMC6309Magnitude(float &outMag) {
  Wire.beginTransmission(qmcAddr);
  Wire.write(0x01);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(qmcAddr, (uint8_t)6) != 6) return false;

  int16_t rawX = (int16_t)(Wire.read() | (Wire.read() << 8));
  int16_t rawY = (int16_t)(Wire.read() | (Wire.read() << 8));
  int16_t rawZ = (int16_t)(Wire.read() | (Wire.read() << 8));

  float bx = rawX / 100.0f;
  float by = rawY / 100.0f;
  float bz = rawZ / 100.0f;

  outMag = sqrtf(bx * bx + by * by + bz * bz);
  return true;
}

// ===================== GRID & ANOMALY DETECTOR =====================
// Board-local coordinates: (0,0) = L-Datum (Top-Right), X in [0..100], Y in [0..50]
void markGridCell(float boardX, float boardY, uint8_t statusVal) {
  int col = constrain((int)roundf(boardX / LINE_STEP_MM), 0, GRID_COLS - 1);
  int row = constrain((int)roundf(boardY / LINE_STEP_MM), 0, GRID_ROWS - 1);

  // Preserve confirmed anomaly (2) over normal (1)
  if (gridMap[row][col] < statusVal) {
    gridMap[row][col] = statusVal;
  }
}

void resetScanData() {
  detState        = STATE_ACQUIRING_BASELINE;
  baselineMag     = 0.0f;
  stableWindowSum = 0.0f;
  stableAnchorMag = 0.0f;
  stableCount     = 0;
  candTrackCount  = 0;
  candShootCount  = 0;
  totalAnomalies  = 0;
  curBoardX       = 0.0f;
  curBoardY       = 0.0f;
  memset(gridMap, 0, sizeof(gridMap));
}

bool updateAnomalyDetector(float mag, float boardX, float boardY) {
  if (detState == STATE_ACQUIRING_BASELINE) {
    if (stableCount == 0) {
      stableAnchorMag = mag;
      stableWindowSum = mag;
      stableCount     = 1;
    } else if (fabsf(mag - stableAnchorMag) <= STABLE_TOLERANCE) {
      stableWindowSum += mag;
      stableCount++;
      if (stableCount >= STABLE_COUNT_REQ) {
        baselineMag = stableWindowSum / (float)STABLE_COUNT_REQ;
        detState = STATE_MONITORING;
        Serial.printf("[LOCKED] Constant = %.2f at (%.1f, %.1f) mm\n",
                      baselineMag, boardX, boardY);
      }
    } else {
      stableAnchorMag = mag;
      stableWindowSum = mag;
      stableCount     = 1;
    }
    return false;
  }

  float diff = fabsf(mag - baselineMag);

  if (detState == STATE_MONITORING) {
    if (diff > TRIGGER_DIFF) {
      candBoardX     = boardX;
      candBoardY     = boardY;
      candPeakMag    = mag;
      candTrackCount = 1;
      candShootCount = 1;
      detState       = STATE_TRACKING_CANDIDATE;
    }
    return false;
  }

  if (detState == STATE_TRACKING_CANDIDATE) {
    candTrackCount++;
    if (diff > TRIGGER_DIFF) {
      candShootCount++;
      if (fabsf(mag - baselineMag) > fabsf(candPeakMag - baselineMag)) {
        candPeakMag = mag;
      }
    }

    if (candTrackCount >= CONFIRM_SAMPLES) {
      if (candShootCount >= (CONFIRM_SAMPLES - 1)) {
        markGridCell(candBoardX, candBoardY, 2);

        if (totalAnomalies < MAX_ANOMALY_LOG) {
          anomalyLog[totalAnomalies] = {candBoardX, candBoardY, baselineMag, candPeakMag};
        }
        totalAnomalies++;

        Serial.printf(">>> ANOMALY #%d at Co-ord (X=%.1f mm, Y=%.1f mm) | Ref=%.2f -> Mag=%.2f <<<\n",
                      totalAnomalies, candBoardX, candBoardY, baselineMag, candPeakMag);

        // Reset to re-lock constant in case probe enters a new plateau
        detState    = STATE_ACQUIRING_BASELINE;
        stableCount = 0;
        return true;
      } else {
        // Spike settled back down -> forget stored point
        detState = STATE_MONITORING;
      }
    }
    return false;
  }

  return false;
}

void sampleMagnetometerAtDeckXY(float deckX, float deckY) {
  float mag = 0.0f;
  if (!readQMC6309Magnitude(mag)) return;

  // Convert deck coordinates into board-local coordinates from L-Datum (Top-Right)
  float boardX = constrain(BOARD_RIGHT_X - deckX, 0.0f, 100.0f);
  float boardY = constrain(BOARD_TOP_Y   - deckY, 0.0f, 50.0f);

  curMag    = mag;
  curBoardX = boardX;
  curBoardY = boardY;

  markGridCell(boardX, boardY, 1);
  updateAnomalyDetector(mag, boardX, boardY);
}

void moveLineXY(float x0, float y0, float x1, float y1, bool scanSurface) {
  float dist = hypotf(x1 - x0, y1 - y0);
  int steps = (int)ceilf(dist / PATH_STEP_MM);
  if (steps < 1) steps = 1;

  for (int i = 1; i <= steps; i++) {
    float t = (float)i / (float)steps;
    float x = x0 + (x1 - x0) * t;
    float y = y0 + (y1 - y0) * t;

    float bDeg, eDeg;
    if (solveIK(x, y, bDeg, eDeg)) {
      writeServos(bDeg, eDeg);
      if (scanSurface) {
        sampleMagnetometerAtDeckXY(x, y);
      } else {
        curBoardX = constrain(BOARD_RIGHT_X - x, 0.0f, 100.0f);
        curBoardY = constrain(BOARD_TOP_Y   - y, 0.0f, 50.0f);
      }
      server.handleClient();
      delay(STEP_DELAY_MS);
    }
  }
}

void printFinalReport() {
  Serial.println("\n================ DETECTED ANOMALIES SUMMARY ================");
  if (totalAnomalies == 0) {
    Serial.println("No surface anomalies detected.");
  } else {
    int countToPrint = min(totalAnomalies, MAX_ANOMALY_LOG);
    for (int i = 0; i < countToPrint; i++) {
      Serial.printf("  #%d -> Co-ord (X = %5.1f mm, Y = %4.1f mm) | Ref=%.2f -> Peak=%.2f\n",
                    i + 1,
                    anomalyLog[i].x,
                    anomalyLog[i].y,
                    anomalyLog[i].refMag,
                    anomalyLog[i].peakMag);
    }
  }

  Serial.println("\n================ 100 x 50 mm GRID MAP (2 mm) ================");
  Serial.println("Origin (0,0) = Top-Left of map (L-Datum Corner) | [X]=Anomaly [.]=Normal");
  for (int r = 0; r < GRID_ROWS; r++) {
    Serial.printf("Y=%2dmm | ", r * 2);
    for (int c = 0; c < GRID_COLS; c++) {
      if (gridMap[r][c] == 2)      Serial.print('X');
      else if (gridMap[r][c] == 1) Serial.print('.');
      else                         Serial.print(' ');
    }
    Serial.println();
  }
  Serial.println("=============================================================\n");
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("SCARA 2-DOF Surface Metrology System Ready");

  // 1. Start SoftAP Wi-Fi FIRST so Dashboard is always reachable
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  delay(100);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  WiFi.setSleep(false);

  if (apOk) {
    Serial.printf("Wi-Fi SoftAP started! SSID: %s | Password: %s\n", AP_SSID, AP_PASS);
    Serial.print("Dashboard URL: http://");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("ERROR: WiFi.softAP() failed!");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/anomalies", HTTP_GET, handleAnomalies);
  server.begin();

  // 2. Initialize GPIO, QMC6309, and Servos
  pinMode(LIMIT_SW1_PIN, INPUT_PULLUP);
  pinMode(LIMIT_SW2_PIN, INPUT_PULLUP);
  pinMode(PIN_MISALIGN_LED, OUTPUT);
  digitalWrite(PIN_MISALIGN_LED, HIGH); // LED ON initially until aligned

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  qmcInitialized = initQMC6309();
  if (!qmcInitialized) {
    Serial.println("ERROR: QMC6309 not found on SDA=4, SCL=5! Check wiring/power.");
    while (true) {
      server.handleClient();
      delay(10);
    }
  }
  Serial.printf("QMC6309 initialized at 0x%02X\n", qmcAddr);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoBase.setPeriodHertz(50);
  servoElbow.setPeriodHertz(50);

  servoBase.attach(PIN_SERVO_BASE, US_MIN, US_MAX);
  servoElbow.attach(PIN_SERVO_ELBOW, US_MIN, US_MAX);

  // Start in Curl (triangle) home pose
  writeServos(CURL_BASE_DEG, CURL_ELBOW_DEG);
  resetScanData();
  delay(500);
}

void loop() {
  server.handleClient();

  // Update live magnetometer reading while parked (without feeding detector)
  if ((!isAlignedLatch || scanCompleted) && (millis() - lastIdleMagReadMs >= 200)) {
    float idleMag = 0.0f;
    if (readQMC6309Magnitude(idleMag)) {
      curMag = idleMag;
    }
    lastIdleMagReadMs = millis();
  }

  // Single-scan lock after completing one full pass
  if (scanCompleted) {
    delay(5);
    return;
  }

  // 1. INITIAL ALIGNMENT CHECK (Only before alignment is latched)
  if (!isAlignedLatch) {
    bool sw1On = (digitalRead(LIMIT_SW1_PIN) == LOW);
    bool sw2On = (digitalRead(LIMIT_SW2_PIN) == LOW);

    if (sw1On && sw2On) {
      if (bothOnStartMs == 0) {
        bothOnStartMs = millis();
      } else if (millis() - bothOnStartMs >= HOLD_CONFIRM_MS) {
        isAlignedLatch = true;
        digitalWrite(PIN_MISALIGN_LED, LOW); // Aligned -> turn LED OFF
        Serial.println("ALIGNED & LATCHED! Starting single 2 mm surface scan...");
        delay(300);
      }
    } else {
      bothOnStartMs = 0;
      digitalWrite(PIN_MISALIGN_LED, HIGH); // Misaligned -> keep LED bright/ON
      if (millis() - lastMisalignLog >= MISALIGN_PRINT_INTERVAL) {
        Serial.printf("MISALIGNED (SW1=%s, SW2=%s) - Arm parked\n",
                      sw1On ? "ON" : "OFF",
                      sw2On ? "ON" : "OFF");
        lastMisalignLog = millis();
      }
    }
    delay(5);
    return;
  }

  // 2. Move smoothly from Curl to L-Datum Origin (Top-Right corner of Mock PCB)
  float origB, origE;
  if (solveIK(BOARD_RIGHT_X, BOARD_TOP_Y, origB, origE)) {
    Serial.printf("-> L-Datum Origin (%.1f, %.1f): B=%.1f E=%.1f\n",
                  BOARD_RIGHT_X, BOARD_TOP_Y, origB, origE);
    moveSmoothAngles(origB, origE, 18);
    curBoardX = 0.0f;
    curBoardY = 0.0f;
    delay(500);
  }

  // 3. Serpentine 2 mm raster sweep + simultaneous magnetometer anomaly check
  float curX = BOARD_RIGHT_X;
  float curY = BOARD_TOP_Y;
  bool goingLeft = true;

  for (float y = BOARD_TOP_Y; y >= BOARD_BOTTOM_Y - 0.01f; y -= LINE_STEP_MM) {
    if (y < BOARD_TOP_Y) {
      moveLineXY(curX, curY, curX, y, true);
      curY = y;
    }

    float targetX = goingLeft ? BOARD_LEFT_X : BOARD_RIGHT_X;
    moveLineXY(curX, curY, targetX, curY, true);
    curX = targetX;
    goingLeft = !goingLeft;
  }

  // 4. Return smoothly to Curl (triangle) pose & output anomaly coordinates + grid
  delay(300);
  goToCurlPose();
  printFinalReport();

  scanCompleted = true;
  Serial.println("Scan finished. Web Dashboard remains active.");
}
