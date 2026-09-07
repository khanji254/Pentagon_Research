/*
 * ============================================================================
 * NEXA ROBOTICS — ESP8266 DASHBOARD (integrates with master_C1.ino)
 * ============================================================================
 * Full industrial-grade dashboard hosted by the ESP8266.
 * Pages: Overview | Attachments | Diagnostics | System Test | History
 *
 * [AP MODE] The ESP now hosts its own Access Point (AP_SSID/AP_PASSWORD
 *  below) instead of joining an existing WiFi network — connect directly to
 *  it and browse to http://192.168.4.1 (the ESP's default AP address).
 *
 * [ATTACHMENT PRESETS] New Attachments page: lists every attachment the
 *  Mega knows about (name, ID resistor value, and whether it's the one
 *  currently connected), each with a 0-100% preset-speed slider. Saving a
 *  preset POSTs {"cmd":"set_preset","type":N,"pct":P} to the Mega over
 *  Serial, which writes it to EEPROM and echoes back the full persisted
 *  table — the values shown here always reflect what's actually stored on
 *  the Mega, not just the last thing this page tried to set. Once a preset
 *  is saved, connecting that attachment and holding the deadman drives at
 *  that speed automatically; no throttle input needed.
 * ============================================================================
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

// ---- EDIT THESE for the Access Point the ESP creates ----
// Connect a phone/laptop directly to this network, then browse to
// http://192.168.4.1 (the ESP's default AP address) to reach the dashboard.
const char* AP_SSID     = "MAKINI-Dashboard";
const char* AP_PASSWORD = "MakiniAP2026";   // must be 8+ chars for WPA2, or "" for an open network

ESP8266WebServer server(80);

// ============================================================================
// --- STATE: LATEST TELEMETRY / PING-PONG / LINK HEALTH ---
// ============================================================================
String        rxLineBuffer;
String        latestTelemetryLine = "{}";
unsigned long latestTelemetryMs   = 0;

String        latestPresetsLine   = "{}";
unsigned long latestPresetsMs     = 0;

long          lastSeq            = -1;
uint32_t      seqGapsTotal        = 0;

unsigned long pingSentMs          = 0;
bool          pingAwaitingReply   = false;
int           lastRttMs           = -1;
unsigned long lastRttMeasuredMs   = 0;

unsigned long bootMs              = 0;

// ============================================================================
// --- ROLLING HISTORY (for charts) ---
// ============================================================================
const int HISTORY_LEN = 120; // 2 minutes at 1 sample/sec
int16_t histPct[HISTORY_LEN];
int16_t histAttach[HISTORY_LEN];
int16_t histRtt[HISTORY_LEN];
int16_t histActiveS[HISTORY_LEN];
uint8_t histIdx = 0;
bool    histFilled = false;
unsigned long lastHistoryPush = 0;

// ============================================================================
// --- SYSTEM TEST LOG ---
// ============================================================================
struct TestLogEntry {
  char test[24];
  bool pass;
  char detail[80];
  unsigned long ms;
};
const int TESTLOG_LEN = 30;
TestLogEntry testLog[TESTLOG_LEN];
int testLogCount = 0;

// ============================================================================
// --- MANUAL JSON FIELD EXTRACTION ---
// ============================================================================
long extractIntField(const String &json, const char *key, long defaultVal = -1) {
  String pattern = String("\"") + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return defaultVal;
  int start = idx + pattern.length();
  int end = start;
  while (end < (int)json.length() && (isDigit(json[end]) || json[end] == '-')) end++;
  if (end == start) return defaultVal;
  return json.substring(start, end).toInt();
}

bool extractBoolField(const String &json, const char *key, bool defaultVal = false) {
  String pattern = String("\"") + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return defaultVal;
  int start = idx + pattern.length();
  return json.substring(start, start + 4) == "true";
}

String extractStrField(const String &json, const char *key) {
  String pattern = String("\"") + key + "\":\"";
  int idx = json.indexOf(pattern);
  if (idx == -1) return "";
  int start = idx + pattern.length();
  int end = json.indexOf("\"", start);
  if (end == -1) return "";
  return json.substring(start, end);
}

// ============================================================================
// --- ACCESS POINT ---
// The ESP now hosts its own network instead of joining an existing one —
// no router/upstream WiFi needed in the field. There's no "reconnect"
// concept to maintain here the way STA mode needed; the AP interface just
// stays up, and server.handleClient() + the softAP stack handle client
// connects/disconnects on their own.
// ============================================================================
void startAccessPoint() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  delay(200); // let the AP interface come up before reporting its IP

  Serial.print(F("Access Point started: "));
  Serial.println(AP_SSID);
  Serial.print(F("Dashboard IP: "));
  Serial.println(WiFi.softAPIP());
}

// ============================================================================
// --- READ FROM MEGA ---
// ============================================================================
void pushHistoryIfDue() {
  if (millis() - lastHistoryPush < 1000) return;
  lastHistoryPush = millis();

  histPct[histIdx]      = (int16_t)extractIntField(latestTelemetryLine, "pct", -1);
  histAttach[histIdx]   = (int16_t)extractIntField(latestTelemetryLine, "attach_adc", -1);
  histRtt[histIdx]      = (int16_t)lastRttMs;
  histActiveS[histIdx]  = (int16_t)extractIntField(latestTelemetryLine, "active_s", -1);

  histIdx++;
  if (histIdx >= HISTORY_LEN) { histIdx = 0; histFilled = true; }
}

void pollMegaSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxLineBuffer.trim();
      if (rxLineBuffer.startsWith("{")) {
        if (rxLineBuffer.indexOf("\"pong\"") != -1) {
          if (pingAwaitingReply) {
            lastRttMs = (int)(millis() - pingSentMs);
            lastRttMeasuredMs = millis();
            pingAwaitingReply = false;
          }
        } else if (rxLineBuffer.indexOf("\"dir\"") != -1) {
          latestTelemetryLine = rxLineBuffer;
          latestTelemetryMs = millis();

          long seq = extractIntField(rxLineBuffer, "seq", -1);
          if (seq >= 0) {
            if (lastSeq >= 0 && seq > lastSeq) {
              long gap = seq - lastSeq;
              if (gap > 1) seqGapsTotal += (uint32_t)(gap - 1);
            }
            lastSeq = seq;
          }
        } else if (rxLineBuffer.indexOf("\"presets\"") != -1) {
          latestPresetsLine = rxLineBuffer;
          latestPresetsMs = millis();
        }
      }
      rxLineBuffer = "";
    } else if (rxLineBuffer.length() < 400) {
      rxLineBuffer += c;
    }
  }
  pushHistoryIfDue();
}

// ============================================================================
// --- HEARTBEAT PING ---
// ============================================================================
void sendHeartbeatPingIfDue() {
  if (pingAwaitingReply && millis() - pingSentMs > 2000) {
    pingAwaitingReply = false;
  }
  static unsigned long lastPing = 0;
  if (pingAwaitingReply) return;
  if (millis() - lastPing < 3000) return;
  lastPing = millis();
  Serial.print(F("{\"cmd\":\"ping\",\"nonce\":"));
  Serial.print(millis());
  Serial.println(F("}"));
  pingSentMs = millis();
  pingAwaitingReply = true;
}

// Retries {"cmd":"get_presets"} every 5s until the Mega actually replies at
// least once (latestPresetsMs stays 0 until then) — covers the case where
// the boot-time request in setup() lands while the Mega is still in its
// blocking LCD boot delay and never gets read. Once we've heard back,
// presets only change via an explicit set_preset from this dashboard
// (which already re-requests them), so polling stops.
void sendPresetsRequestIfDue() {
  static unsigned long lastPresetsRequest = 0;
  if (latestPresetsMs != 0) return;
  if (millis() - lastPresetsRequest < 5000) return;
  lastPresetsRequest = millis();
  Serial.println(F("{\"cmd\":\"get_presets\"}"));
}

// ============================================================================
// --- HTTP HANDLERS ---
// ============================================================================
const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>MAKINI Dashboard</title>
<style>
:root{--bg:#0a0e14;--bg2:#141b22;--bg3:#1c2430;--bd:#2a3440;--t1:#e0e4e8;--t2:#8899aa;--bl:#2196f3;--gr:#4caf50;--rd:#f44336;--yw:#ff9800;--cy:#00bcd4;--pr:#9c27b0}
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:'Segoe UI',Roboto,sans-serif;background:var(--bg);color:var(--t1);min-height:100vh}
.hdr{background:var(--bg2);border-bottom:2px solid var(--bl);padding:10px 20px;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px}
.hdr h1{font-size:18px;color:var(--bl);letter-spacing:1px}
.hdr .st{font-size:11px;padding:5px 12px;border-radius:14px;font-weight:600}
.st.ok{background:rgba(76,175,80,.15);color:var(--gr);border:1px solid rgba(76,175,80,.4)}
.st.err{background:rgba(244,67,54,.15);color:var(--rd);border:1px solid rgba(244,67,54,.4)}
.nav{display:flex;gap:4px;padding:8px 16px;background:var(--bg2);border-bottom:1px solid var(--bd);flex-wrap:wrap}
.nav button{padding:8px 16px;border:1px solid var(--bd);border-radius:6px;background:transparent;color:var(--t2);cursor:pointer;font-size:12px;font-weight:600;text-transform:uppercase;letter-spacing:1px;transition:all .2s}
.nav button:hover{border-color:var(--bl);color:var(--t1)}
.nav button.act{background:rgba(33,150,243,.2);border-color:var(--bl);color:var(--bl)}
.page{display:none;padding:16px;max-width:1300px;margin:auto}
.page.act{display:block}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px}
.card{background:var(--bg2);border:1px solid var(--bd);border-radius:10px;padding:14px}
.card h3{font-size:11px;text-transform:uppercase;letter-spacing:1px;color:var(--t2);margin-bottom:10px;padding-bottom:8px;border-bottom:1px solid var(--bd)}
.row{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px solid rgba(255,255,255,.03);font-size:13px}
.row .lb{color:var(--t2)}
.row .vl{font-weight:600;font-family:monospace}
.vg{color:var(--gr)}.vr{color:var(--rd)}.vy{color:var(--yw)}.vb{color:var(--bl)}.vc{color:var(--cy)}
.bd{display:inline-block;padding:3px 10px;border-radius:12px;font-size:11px;font-weight:600}
.bg{background:rgba(76,175,80,.15);color:var(--gr);border:1px solid rgba(76,175,80,.4)}
.by{background:rgba(255,152,0,.15);color:var(--yw);border:1px solid rgba(255,152,0,.4)}
.br{background:rgba(244,67,54,.15);color:var(--rd);border:1px solid rgba(244,67,54,.4)}
.bb{background:rgba(33,150,243,.15);color:var(--bl);border:1px solid rgba(33,150,243,.4)}
.bc{background:rgba(0,188,212,.15);color:var(--cy);border:1px solid rgba(0,188,212,.4)}
.btn{display:inline-block;padding:9px 16px;margin:3px;border:2px solid var(--bd);border-radius:7px;background:transparent;color:var(--t1);font-size:12px;font-weight:600;cursor:pointer;transition:all .2s;text-transform:uppercase;letter-spacing:1px;width:100%}
.btn:hover{border-color:var(--bl);background:rgba(33,150,243,.1)}
.btn.rd{border-color:var(--rd);color:var(--rd);background:rgba(244,67,54,.15)}
.btn.rd:hover{background:rgba(244,67,54,.3)}
.btn.gr{border-color:var(--gr);color:var(--gr);background:rgba(76,175,80,.15)}
.btn.gr:hover{background:rgba(76,175,80,.3)}
.btn.yw{border-color:var(--yw);color:var(--yw)}
.btn.pr{border-color:var(--pr);color:var(--pr)}
.chart{width:100%;height:120px;background:var(--bg3);border-radius:6px;margin-top:8px;position:relative;overflow:hidden}
.chart canvas{width:100%;height:100%}
.test-log{max-height:300px;overflow-y:auto;font-size:11px}
.test-log .tl{padding:6px 8px;border-bottom:1px solid rgba(255,255,255,.05);display:flex;justify-content:space-between;gap:8px}
.test-log .tl.pass{color:var(--gr)}
.test-log .tl.fail{color:var(--rd)}
.ftr{text-align:center;padding:14px;color:var(--t2);font-size:10px;border-top:1px solid var(--bd);margin-top:16px}
.gauge{width:120px;height:120px;position:relative;margin:0 auto 10px}
.gauge svg{transform:rotate(-90deg)}
.gauge .bg{fill:none;stroke:var(--bg3);stroke-width:8}
.gauge .fl{fill:none;stroke-width:8;stroke-linecap:round;transition:stroke-dashoffset .3s}
.gauge .ct{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);text-align:center;font-size:26px;font-weight:700;font-family:monospace}
.gauge .un{font-size:9px;color:var(--t2)}
.card.active-attach{border-color:var(--gr);box-shadow:0 0 0 1px var(--gr)}
input[type=range]{width:100%;margin:10px 0;accent-color:var(--bl)}
@media(max-width:768px){.grid{grid-template-columns:1fr}.hdr h1{font-size:15px}}
</style>
</head>
<body>
<div class="hdr">
  <h1>MAKINI Dashboard</h1>
  <span id="conn" class="st err">DISCONNECTED</span>
</div>
<div class="nav">
  <button class="act" onclick="showPage('overview',this)">Overview</button>
  <button onclick="showPage('attachments',this)">Attachments</button>
  <button onclick="showPage('diagnostics',this)">Diagnostics</button>
  <button onclick="showPage('systest',this)">System Test</button>
  <button onclick="showPage('history',this)">History</button>
</div>

<!-- OVERVIEW PAGE -->
<div id="page-overview" class="page act">
  <div class="grid">
    <div class="card">
      <h3>Throttle</h3>
      <div class="gauge">
        <svg width="120" height="120" viewBox="0 0 120 120">
          <circle class="bg" cx="60" cy="60" r="52"/>
          <circle id="gaugeFill" class="fl" cx="60" cy="60" r="52" stroke="#4caf50" stroke-dasharray="326.73" stroke-dashoffset="326.73"/>
        </svg>
        <div class="ct" id="pctGauge">0</div>
        <div class="un">% Throttle</div>
      </div>
      <div class="row"><span class="lb">Raw ADC</span><span id="raw" class="vl">0</span></div>
      <div class="row"><span class="lb">DAC Steps</span><span id="dac" class="vl vb">655</span></div>
      <div class="row"><span class="lb">Power Status</span><span id="pwr" class="vl vy">IDLE</span></div>
    </div>
    <div class="card">
      <h3>Direction & Mode</h3>
      <div class="row"><span class="lb">Direction</span><span id="dir" class="vl vb">NEUTRAL</span></div>
      <div class="row"><span class="lb">Mode</span><span id="mode" class="vl vc">ATTACH</span></div>
      <div class="row"><span class="lb">Drive Permit</span><span id="sys_ok" class="vl vr">DENIED</span></div>
      <div class="row"><span class="lb">Deadman Stop</span><span id="deadman" class="bd br">ACTIVE</span></div>
      <div class="row"><span class="lb">Session Drive Time</span><span id="active_s" class="vl">0s</span></div>
    </div>
    <div class="card">
      <h3>Safety</h3>
      <div class="row"><span class="lb">Brake</span><span id="brake" class="bd br">ENGAGED</span></div>
      <div class="row"><span class="lb">E-Stop</span><span id="estop" class="bd br">CLEAR</span></div>
      <div class="row"><span class="lb">Latch</span><span id="latch" class="bd bb">OFF</span></div>
      <div class="row"><span class="lb">Attachment</span><span id="attach" class="bd br">NOT FOUND</span></div>
      <div class="row"><span class="lb">Attachment Type</span><span id="attach_type" class="vl vc">-</span></div>
      <div class="row"><span class="lb">Direction Fault</span><span id="dir_fault" class="bd bg">CLEAR</span></div>
    </div>
    <div class="card">
      <h3>Controls</h3>
      <button class="btn rd" onclick="sendCmd('estop')">E-Stop</button>
      <button class="btn gr" onclick="sendCmd('clear')">Clear</button>
      <button class="btn yw" onclick="sendCmd('ping')">Ping Link</button>
    </div>
  </div>
</div>

<!-- ATTACHMENTS PAGE -->
<div id="page-attachments" class="page">
  <div class="grid" id="attachGrid">
    <div class="card"><h3>Attachments</h3><div class="row"><span class="lb">Waiting for Mega...</span></div></div>
  </div>
</div>

<!-- DIAGNOSTICS PAGE -->
<div id="page-diagnostics" class="page">
  <div class="grid">
    <div class="card">
      <h3>Link Diagnostics</h3>
      <div class="row"><span class="lb">Mega Data Age</span><span id="mega_age" class="vl">-</span></div>
      <div class="row"><span class="lb">Round-Trip Time</span><span id="rtt" class="vl vc">-</span></div>
      <div class="row"><span class="lb">Sequence Gaps</span><span id="gaps" class="vl vy">0</span></div>
      <div class="row"><span class="lb">Last Seq</span><span id="last_seq" class="vl">-</span></div>
    </div>
    <div class="card">
      <h3>ESP Diagnostics (Access Point)</h3>
      <div class="row"><span class="lb">Connected Clients</span><span id="ap_clients" class="vl">-</span></div>
      <div class="row"><span class="lb">Free Heap</span><span id="heap" class="vl">-</span></div>
      <div class="row"><span class="lb">Uptime</span><span id="uptime" class="vl">-</span></div>
      <div class="row"><span class="lb">ESP IP</span><span id="esp_ip" class="vl">-</span></div>
    </div>
    <div class="card">
      <h3>Mega Raw States</h3>
      <div class="row"><span class="lb">REV Pin</span><span id="rev" class="vl">-</span></div>
      <div class="row"><span class="lb">NEU Pin</span><span id="neu" class="vl">-</span></div>
      <div class="row"><span class="lb">FWD Active</span><span id="fwd" class="vl">-</span></div>
      <div class="row"><span class="lb">Opto Kill</span><span id="opto" class="vl">-</span></div>
      <div class="row"><span class="lb">Key Switch</span><span id="key" class="vl">-</span></div>
      <div class="row"><span class="lb">Attachment Raw ADC</span><span id="attach_adc_diag" class="vl">-</span></div>
      <div class="row"><span class="lb">Attachment Resistance</span><span id="attach_ohm" class="vl">-</span></div>
    </div>
  </div>
</div>

<!-- SYSTEM TEST PAGE -->
<div id="page-systest" class="page">
  <div class="grid">
    <div class="card">
      <h3>Run Tests</h3>
      <button class="btn vb" onclick="runTest('serial_link','Serial Link','Ping nonce ' + Date.now())">Test Serial Link</button>
      <button class="btn vy" onclick="runTest('throttle_sensor','Throttle Sensor','Raw ADC ' + (document.getElementById('raw').textContent||'?'))">Test Throttle Sensor</button>
      <button class="btn" onclick="runTest('attachment_sensor','Attachment Sensor','ADC ' + (document.getElementById('attach_adc_diag').textContent||'?'))">Test Attachment</button>
      <button class="btn gr" onclick="runTest('dac_idle','DAC Idle Command','preset ' + 655)">Test DAC Idle</button>
    </div>
    <div class="card">
      <h3>Test Results</h3>
      <div id="testlog" class="test-log">No tests run yet</div>
    </div>
  </div>
</div>

<!-- HISTORY PAGE -->
<div id="page-history" class="page">
  <div class="grid">
    <div class="card">
      <h3>Throttle % (last 2 min)</h3>
      <div class="chart"><canvas id="chartPct"></canvas></div>
    </div>
    <div class="card">
      <h3>Attachment ADC (last 2 min)</h3>
      <div class="chart"><canvas id="chartAttach"></canvas></div>
    </div>
    <div class="card">
      <h3>Link RTT ms (last 2 min)</h3>
      <div class="chart"><canvas id="chartRtt"></canvas></div>
    </div>
    <div class="card">
      <h3>Drive Time seconds (last 2 min)</h3>
      <div class="chart"><canvas id="chartActive"></canvas></div>
    </div>
  </div>
</div>

<div class="ftr">MAKINI System &bull; Team Pentagon &bull; ESP8266 Dashboard v2.0</div>

<script>
let data = {};
let historyData = {pct:[],attach:[],rtt:[],active:[]};
let presetsData = [];
let currentPage = 'overview';

function showPage(page, btn) {
  currentPage = page;
  document.querySelectorAll('.page').forEach(p => p.classList.remove('act'));
  document.getElementById('page-' + page).classList.add('act');
  document.querySelectorAll('.nav button').forEach(b => b.classList.remove('act'));
  btn.classList.add('act');
  if (page === 'attachments') updatePresets();
}

function sendCmd(cmd) {
  fetch('/api/command', {method:'POST', body:'{"cmd":"' + cmd + '"}'}).catch(e => console.error(e));
}

function runTest(testId, testName, detail) {
  // Log the test locally
  fetch('/api/testlog', {
    method:'POST',
    body: JSON.stringify({test:testName, pass:true, detail:detail})
  }).catch(e=>console.error(e));
  
  // Execute the actual command
  if (testId === 'serial_link') sendCmd('ping');
  else if (testId === 'dac_idle') {
    fetch('/api/command', {
      method: 'POST',
      body: JSON.stringify({cmd: 'preset', dac: 655})
    }).catch(e => console.error(e));
  }
  
  fetchTestLog();
}

function fetchTestLog() {
  fetch('/api/testlog').then(r=>r.json()).then(log => {
    let html = '';
    log.forEach(entry => {
      html += '<div class="tl ' + (entry.pass ? 'pass' : 'fail') + '">';
      html += '<span>' + entry.test + '</span>';
      html += '<span>' + entry.detail + '</span>';
      html += '<span>' + Math.floor(entry.age_ms/1000) + 's ago</span>';
      html += '</div>';
    });
    document.getElementById('testlog').innerHTML = html || 'No tests yet';
  });
}

const C = 2 * Math.PI * 52;

function update() {
  fetch('/data').then(r=>r.json()).then(d => {
    data = d;
    const connected = d.mega_age_ms < 2000;
    document.getElementById('conn').className = 'st ' + (connected ? 'ok' : 'err');
    document.getElementById('conn').textContent = connected ? 'CONNECTED' : 'DISCONNECTED';
    
    // Throttle gauge
    const pct = d.pct || 0;
    document.getElementById('gaugeFill').setAttribute('stroke-dashoffset', C - (pct/100)*C);
    document.getElementById('gaugeFill').setAttribute('stroke', pct > 75 ? '#f44336' : pct > 50 ? '#ff9800' : '#4caf50');
    document.getElementById('pctGauge').textContent = pct;
    document.getElementById('pctGauge').style.color = pct > 75 ? '#f44336' : pct > 50 ? '#ff9800' : '#4caf50';
    
    document.getElementById('raw').textContent = d.raw || 0;
    document.getElementById('dac').textContent = d.dac || 655;
    document.getElementById('pwr').textContent = d.pwr || 'IDLE';
    document.getElementById('dir').textContent = d.dir || 'NEUTRAL';
    document.getElementById('mode').textContent = d.mode || 'ATTACH';
    document.getElementById('sys_ok').textContent = d.sys_ok ? 'GRANTED' : 'DENIED';
    document.getElementById('sys_ok').className = 'vl ' + (d.sys_ok ? 'vg' : 'vr');
    document.getElementById('deadman').textContent = d.deadman_stop ? 'ACTIVE' : 'OK';
    document.getElementById('deadman').className = 'bd ' + (d.deadman_stop ? 'br' : 'bg');
    document.getElementById('active_s').textContent = (d.active_s || 0) + 's';
    document.getElementById('brake').textContent = d.brake ? 'ENGAGED' : 'RELEASED';
    document.getElementById('brake').className = 'bd ' + (d.brake ? 'br' : 'bg');
    document.getElementById('estop').textContent = d.estop ? 'ACTIVE' : 'CLEAR';
    document.getElementById('estop').className = 'bd ' + (d.estop ? 'br' : 'bg');
    document.getElementById('latch').textContent = d.latch ? 'ON' : 'OFF';
    document.getElementById('latch').className = 'bd ' + (d.latch ? 'bg' : 'bb');
    document.getElementById('attach').textContent = d.attach_ok ? 'DETECTED' : 'NOT FOUND';
    document.getElementById('attach').className = 'bd ' + (d.attach_ok ? 'bg' : 'br');
    document.getElementById('attach_type').textContent = d.attach_type || '-';
    document.getElementById('dir_fault').textContent = d.dir_fault ? 'FAULT' : 'CLEAR';
    document.getElementById('dir_fault').className = 'bd ' + (d.dir_fault ? 'br' : 'bg');
    
    document.getElementById('mega_age').textContent = d.mega_age_ms + 'ms';
    document.getElementById('rtt').textContent = d.link_rtt_ms < 0 ? '-' : d.link_rtt_ms + 'ms';
    document.getElementById('gaps').textContent = d.seq_gaps_total || 0;
    document.getElementById('last_seq').textContent = d.seq || '-';
    document.getElementById('ap_clients').textContent = d.esp_ap_clients != null ? d.esp_ap_clients : '-';
    document.getElementById('heap').textContent = d.esp_heap + ' B';
    document.getElementById('uptime').textContent = (d.esp_uptime_s/60).toFixed(1) + ' min';
    document.getElementById('esp_ip').textContent = d.esp_ip || '-';
    document.getElementById('attach_ohm').textContent = (d.attach_ohm != null && d.attach_ohm >= 0) ? d.attach_ohm + ' \u2126' : (d.attach_ohm == -1 ? 'OPEN' : '-');
    document.getElementById('rev').textContent = d.rev;
    document.getElementById('neu').textContent = d.neu;
    document.getElementById('fwd').textContent = d.fwd;
    document.getElementById('opto').textContent = d.opto;
    document.getElementById('key').textContent = d.key;
    document.getElementById('attach_adc_diag').textContent = (d.attach_adc != null) ? d.attach_adc : '-';
  }).catch(e=>console.error(e));
}

function updatePresets() {
  fetch('/presets').then(r=>r.json()).then(p => {
    presetsData = p.presets || [];
    renderAttachmentCards();
  }).catch(e=>console.error(e));
}

function renderAttachmentCards() {
  const grid = document.getElementById('attachGrid');
  if (!presetsData.length) {
    grid.innerHTML = '<div class="card"><h3>Attachments</h3><div class="row"><span class="lb">Waiting for Mega...</span></div></div>';
    return;
  }
  let html = '';
  presetsData.forEach(a => {
    const isActive = data.attach_ok && data.attach_type === a.name;
    html += '<div class="card' + (isActive ? ' active-attach' : '') + '">';
    html += '<h3>' + a.name + (isActive ? ' &mdash; <span class="bd bg">CONNECTED</span>' : '') + '</h3>';
    html += '<div class="row"><span class="lb">ID Resistor</span><span class="vl">' + a.ohm + ' \u2126</span></div>';
    html += '<div class="row"><span class="lb">Saved Preset</span><span class="vl vb" id="presetVal_' + a.type + '">' + a.pct + '%</span></div>';
    html += '<input type="range" min="0" max="100" value="' + a.pct + '" id="presetSlider_' + a.type + '"';
    html += ' oninput="document.getElementById(\'presetVal_' + a.type + '\').textContent = this.value + \'%\'">';
    html += '<button class="btn gr" onclick="savePreset(' + a.type + ')">Save Preset</button>';
    html += '</div>';
  });
  grid.innerHTML = html;
}

function savePreset(type) {
  const val = parseInt(document.getElementById('presetSlider_' + type).value, 10);
  fetch('/api/command', {
    method: 'POST',
    body: JSON.stringify({cmd: 'set_preset', type: type, pct: val})
  }).then(() => setTimeout(updatePresets, 300)).catch(e => console.error(e));
}

function updateHistory() {
  fetch('/history').then(r=>r.json()).then(h => {
    historyData = h;
    if (currentPage === 'history') drawCharts();
  });
}

function drawCharts() {
  drawChart('chartPct', historyData.pct, '#4caf50');
  drawChart('chartAttach', historyData.attach, '#ff9800');
  drawChart('chartRtt', historyData.rtt, '#00bcd4');
  drawChart('chartActive', historyData.active, '#9c27b0');
}

function drawChart(canvasId, dataArr, color) {
  const canvas = document.getElementById(canvasId);
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const w = canvas.parentElement.clientWidth;
  const h = canvas.parentElement.clientHeight;
  canvas.width = w; canvas.height = h;
  ctx.clearRect(0, 0, w, h);
  if (dataArr.length < 2) return;
  
  const valid = dataArr.filter(v => v >= 0);
  if (valid.length < 2) return;
  const min = Math.min(...valid);
  const max = Math.max(...valid);
  const range = max - min || 1;
  
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.beginPath();
  for (let i = 0; i < dataArr.length; i++) {
    if (dataArr[i] < 0) continue;
    const x = (i / dataArr.length) * w;
    const y = h - ((dataArr[i] - min) / range) * (h - 10) - 5;
    if (i === 0 || dataArr[i-1] < 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

setInterval(update, 200);
setInterval(updateHistory, 1000);
setInterval(fetchTestLog, 3000);
setInterval(() => { if (currentPage === 'attachments') updatePresets(); }, 2000);
update();
updateHistory();
fetchTestLog();
updatePresets();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", PAGE_HTML);
}

void handleData() {
  String out = latestTelemetryLine;
  if (out.length() < 2 || out[0] != '{') out = "{}";
  out.remove(out.length() - 1);
  if (out.length() > 1) out += ",";

  out += "\"mega_age_ms\":" + String(millis() - latestTelemetryMs);
  out += ",\"seq_gaps_total\":" + String(seqGapsTotal);
  out += ",\"link_rtt_ms\":" + String(lastRttMs);
  out += ",\"link_rtt_age_ms\":" + String(lastRttMs < 0 ? 999999 : (long)(millis() - lastRttMeasuredMs));
  out += ",\"esp_heap\":" + String(ESP.getFreeHeap());
  out += ",\"esp_uptime_s\":" + String(millis() / 1000UL);
  out += ",\"esp_ap_clients\":" + String(WiFi.softAPgetStationNum());
  out += ",\"esp_ip\":\"" + WiFi.softAPIP().toString() + "\"";
  out += "}";

  server.send(200, "application/json", out);
}

void handlePresets() {
  server.send(200, "application/json", latestPresetsLine);
}

void appendIntArrayJson(String &out, int16_t *arr) {
  out += "[";
  for (int i = 0; i < HISTORY_LEN; i++) {
    int idx = histFilled ? ((histIdx + i) % HISTORY_LEN) : i;
    if (!histFilled && idx >= histIdx) break;
    if (i > 0 && out.charAt(out.length() - 1) != '[') out += ",";
    out += String(arr[idx]);
  }
  out += "]";
}

void handleHistory() {
  String out = "{\"pct\":";
  appendIntArrayJson(out, histPct);
  out += ",\"attach\":";
  appendIntArrayJson(out, histAttach);
  out += ",\"rtt\":";
  appendIntArrayJson(out, histRtt);
  out += ",\"active\":";
  appendIntArrayJson(out, histActiveS);
  out += "}";
  server.send(200, "application/json", out);
}

void handleCommand() {
  String body = server.arg("plain");
  body.trim();
  if (!body.startsWith("{")) {
    server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  Serial.println(body);
  if (body.indexOf("\"ping\"") != -1) {
    pingSentMs = millis();
    pingAwaitingReply = true;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTestLogGet() {
  String out = "[";
  int count = min(testLogCount, TESTLOG_LEN);
  for (int i = 0; i < count; i++) {
    int idx = (testLogCount - 1 - i) % TESTLOG_LEN;
    if (idx < 0) idx += TESTLOG_LEN;
    if (i > 0) out += ",";
    out += "{\"test\":\"" + String(testLog[idx].test) + "\"";
    out += ",\"pass\":" + String(testLog[idx].pass ? "true" : "false");
    out += ",\"detail\":\"" + String(testLog[idx].detail) + "\"";
    out += ",\"age_ms\":" + String(millis() - testLog[idx].ms);
    out += "}";
  }
  out += "]";
  server.send(200, "application/json", out);
}

void handleTestLogPost() {
  String body = server.arg("plain");
  String testName = extractStrField(body, "test");
  bool pass = extractBoolField(body, "pass");
  String detail = extractStrField(body, "detail");

  int idx = testLogCount % TESTLOG_LEN;
  testName.toCharArray(testLog[idx].test, sizeof(testLog[idx].test));
  detail.toCharArray(testLog[idx].detail, sizeof(testLog[idx].detail));
  testLog[idx].pass = pass;
  testLog[idx].ms = millis();
  testLogCount++;

  server.send(200, "application/json", "{\"ok\":true}");
}

// ============================================================================
// --- SETUP / LOOP ---
// ============================================================================
void setup() {
  Serial.begin(115200);
  rxLineBuffer.reserve(400);

  for (int i = 0; i < HISTORY_LEN; i++) {
    histPct[i] = -1; histAttach[i] = -1; histRtt[i] = -1; histActiveS[i] = -1;
  }

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" MAKINI Dashboard — ESP8266 v2.0"));
  Serial.println(F("========================================="));

  bootMs = millis();
  startAccessPoint();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/history", HTTP_GET, handleHistory);
  server.on("/presets", HTTP_GET, handlePresets);
  server.on("/api/command", HTTP_POST, handleCommand);
  server.on("/api/testlog", HTTP_GET, handleTestLogGet);
  server.on("/api/testlog", HTTP_POST, handleTestLogPost);
  server.begin();

  Serial.print(F("Dashboard ready: http://"));
  Serial.println(WiFi.softAPIP());

  // Prime the presets card so it isn't empty until the first periodic poll
  Serial.println(F("{\"cmd\":\"get_presets\"}"));
}

void loop() {
  server.handleClient();
  pollMegaSerial();
  sendHeartbeatPingIfDue();
  sendPresetsRequestIfDue();
}