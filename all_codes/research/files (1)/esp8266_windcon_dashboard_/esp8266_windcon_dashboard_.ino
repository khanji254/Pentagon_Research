/*
 * ============================================================================
 * WINDCON — ESP8266 DASHBOARD (companion to WINDCON_MAX485_Decoder_WiFi.ino)
 * ============================================================================
 * Wiring: ESP8266 hardware Serial (RX/TX, i.e. the same pins you'd use to
 * flash it or talk to it over USB) connects to the Mega's Serial2 (pins
 * 16/17). See the wiring notes at the top of the Mega sketch — the Mega's
 * TX2 is 5V and MUST be stepped down before it reaches the ESP's RX pin.
 *
 * Because this uses the ESP's only hardware UART for the Mega link, you
 * won't see Arduino IDE Serial Monitor debug output from the ESP once it's
 * wired to the Mega — that's expected, same tradeoff as the original
 * dashboard sketch. Unplug from the Mega and reflash over USB as normal.
 *
 * Pages: Overview | Registers | Raw Stream | Commands
 * CSV export: /csv/regs (decoded register table) and /csv/raw (raw frame
 * log) — both download directly from the dashboard.
 * ============================================================================
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

// ---- EDIT THESE for your network ----
const char* WIFI_SSID = "Songa Mobility HQ";
const char* WIFI_PASS = "AmpItUp!";

ESP8266WebServer server(80);

// ============================================================================
// --- LINK HEALTH / PING-PONG ---
// ============================================================================
String        rxLineBuffer;
unsigned long lastMegaLineMs     = 0;

long          lastSeq            = -1;
uint32_t      seqGapsTotal       = 0;

unsigned long pingSentMs         = 0;
bool          pingAwaitingReply  = false;
int           lastRttMs          = -1;
unsigned long lastRttMeasuredMs  = 0;

uint32_t      wifiReconnectCount = 0;
bool          wasWifiConnected   = false;
unsigned long bootMs             = 0;

uint32_t      rawFrameCount      = 0;
uint32_t      regUpdateCount     = 0;

// ============================================================================
// --- DECODED REGISTER TABLE (mirrors what the Mega has learned) ---
// ============================================================================
struct RegEntry {
  int32_t  addr;       // Modbus register address
  char     name[20];
  char     unit[6];
  float    val;
  uint16_t raw;
  int16_t  i16;
  bool     mapped;      // true if it matched the Mega's WINDCON_REG_MAP
  uint32_t lastMs;
  uint32_t seenCount;
};
const int MAX_REGS = 200;
RegEntry regTable[MAX_REGS];
int regCount = 0;

int findRegIndex(int32_t addr) {
  for (int i = 0; i < regCount; i++) if (regTable[i].addr == addr) return i;
  return -1;
}

// ============================================================================
// --- RAW STREAM LOG (rolling buffer for the console view + CSV export) ---
// ============================================================================
struct RawLogEntry {
  uint32_t ms;
  char     type[4];  // "raw" or "reg"
  char     dir[3];   // "rx" or "tx"
  char     text[150];
};
const int RAWLOG_LEN = 80;
RawLogEntry rawLog[RAWLOG_LEN];
int  rawLogIdx    = 0;
bool rawLogFilled = false;

void pushRawLog(const char* type, const char* dir, const String &text) {
  RawLogEntry &e = rawLog[rawLogIdx];
  e.ms = millis();
  strncpy(e.type, type, sizeof(e.type) - 1); e.type[sizeof(e.type) - 1] = 0;
  strncpy(e.dir, dir, sizeof(e.dir) - 1);   e.dir[sizeof(e.dir) - 1] = 0;
  text.toCharArray(e.text, sizeof(e.text));
  rawLogIdx = (rawLogIdx + 1) % RAWLOG_LEN;
  if (rawLogIdx == 0) rawLogFilled = true;
}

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

float extractFloatField(const String &json, const char *key, float defaultVal = 0) {
  String pattern = String("\"") + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return defaultVal;
  int start = idx + pattern.length();
  int end = start;
  while (end < (int)json.length() && (isDigit(json[end]) || json[end] == '-' || json[end] == '.')) end++;
  if (end == start) return defaultVal;
  return json.substring(start, end).toFloat();
}

bool extractBoolField(const String &json, const char *key, bool defaultVal = false) {
  String pattern = String("\"") + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return defaultVal;
  int start = idx + pattern.length();
  if (json.substring(start, start + 4) == "true") return true;
  if (json.substring(start, start + 1) == "1") return true;
  return false;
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
// --- WIFI ---
// ============================================================================
void connectWifi() {
  WiFi.persistent(false);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(200);

  Serial.print(F("Connecting to: "));
  Serial.println(WIFI_SSID);

  unsigned long tBegin = millis();
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long attemptStart = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
    if (millis() - attemptStart > 20000) {
      Serial.println();
      Serial.println(F("Still not connected after 20s - check SSID/password and 2.4GHz."));
      attemptStart = millis();
    }
  }
  Serial.println();
  Serial.print(F("WiFi connected in "));
  Serial.print(millis() - tBegin);
  Serial.println(F(" ms"));
  Serial.print(F("IP address: "));
  Serial.println(WiFi.localIP());
  wasWifiConnected = true;
}

void maintainWifi() {
  bool nowConnected = (WiFi.status() == WL_CONNECTED);
  if (wasWifiConnected && !nowConnected) {
    wifiReconnectCount++;
    Serial.println(F("WiFi dropped - reconnecting"));
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  if (!wasWifiConnected && nowConnected) {
    Serial.print(F("WiFi reconnected. IP address: "));
    Serial.println(WiFi.localIP());
  }
  wasWifiConnected = nowConnected;
}

// ============================================================================
// --- READ FROM MEGA ---
// ============================================================================
void processMegaLine(String line) {
  line.trim();
  if (!line.startsWith("{")) return;

  lastMegaLineMs = millis();

  long seq = extractIntField(line, "seq", -1);
  if (seq >= 0) {
    if (lastSeq >= 0 && seq > lastSeq) {
      long gap = seq - lastSeq;
      if (gap > 1) seqGapsTotal += (uint32_t)(gap - 1);
    }
    if (seq > lastSeq) lastSeq = seq;
  }

  if (line.indexOf("\"t\":\"pong\"") != -1) {
    if (pingAwaitingReply) {
      lastRttMs = (int)(millis() - pingSentMs);
      lastRttMeasuredMs = millis();
      pingAwaitingReply = false;
    }
    return;
  }

  if (line.indexOf("\"t\":\"raw\"") != -1) {
    String dir = extractStrField(line, "dir");
    String hex = extractStrField(line, "hex");
    bool lrcOk = extractBoolField(line, "lrc", true);
    String disp = hex;
    if (!lrcOk) disp += "  [LRC FAIL]";
    pushRawLog("raw", dir.c_str(), disp);
    rawFrameCount++;
    return;
  }

  if (line.indexOf("\"t\":\"reg\"") != -1) {
    long addr   = extractIntField(line, "addr", -1);
    bool mapped = extractBoolField(line, "mapped", false);
    long raw    = extractIntField(line, "raw", 0);
    long i16    = extractIntField(line, "i16", 0);
    String name = mapped ? extractStrField(line, "name") : "";
    String unit = mapped ? extractStrField(line, "unit") : "";
    float val   = mapped ? extractFloatField(line, "val", 0) : (float)i16;

    String disp;
    if (addr >= 0) {
      disp = "0x" + String(addr, HEX);
      if (mapped) disp += " " + name + "=" + String(val, 2) + (unit.length() ? (" " + unit) : "");
      else disp += " raw=" + String(raw) + " i16=" + String(i16);
    } else {
      disp = "reg (address unresolved) raw=" + String(raw);
    }
    pushRawLog("reg", "rx", disp);
    regUpdateCount++;

    if (addr >= 0) {
      int idx = findRegIndex(addr);
      if (idx == -1 && regCount < MAX_REGS) {
        idx = regCount++;
        regTable[idx].addr = addr;
        regTable[idx].seenCount = 0;
      }
      if (idx != -1) {
        regTable[idx].raw = (uint16_t)raw;
        regTable[idx].i16 = (int16_t)i16;
        regTable[idx].val = val;
        regTable[idx].mapped = mapped;
        if (mapped) {
          name.toCharArray(regTable[idx].name, sizeof(regTable[idx].name));
          unit.toCharArray(regTable[idx].unit, sizeof(regTable[idx].unit));
        } else {
          regTable[idx].name[0] = 0;
          regTable[idx].unit[0] = 0;
        }
        regTable[idx].lastMs = millis();
        regTable[idx].seenCount++;
      }
    }
    return;
  }
}

void pollMegaSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      processMegaLine(rxLineBuffer);
      rxLineBuffer = "";
    } else if (c != '\r' && rxLineBuffer.length() < 400) {
      rxLineBuffer += c;
    }
  }
}

// ============================================================================
// --- HEARTBEAT PING / COMMAND RELAY TO MEGA ---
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

void printStatusIfDue() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint < 10000) return;
  lastPrint = millis();
  bool connected = (WiFi.status() == WL_CONNECTED);
  Serial.print(F("[status] WiFi: "));
  Serial.print(connected ? F("CONNECTED") : F("DISCONNECTED"));
  if (connected) {
    Serial.print(F("  IP: "));
    Serial.print(WiFi.localIP());
    Serial.print(F("  RSSI: "));
    Serial.print(WiFi.RSSI());
    Serial.print(F(" dBm"));
  }
  Serial.print(F("  Mega link: "));
  Serial.println((lastMegaLineMs != 0 && millis() - lastMegaLineMs < 2000) ? F("OK") : F("NO DATA"));
}

void sendExecToMega(const String &text) {
  String escaped = text;
  escaped.replace("\\", "\\\\");
  escaped.replace("\"", "\\\"");
  Serial.print(F("{\"cmd\":\"exec\",\"text\":\""));
  Serial.print(escaped);
  Serial.println(F("\"}"));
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
<title>WINDCON Dashboard</title>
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
.card h3{font-size:11px;text-transform:uppercase;letter-spacing:1px;color:var(--t2);margin-bottom:10px;padding-bottom:8px;border-bottom:1px solid var(--bd);display:flex;justify-content:space-between;align-items:center}
.row{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px solid rgba(255,255,255,.03);font-size:13px}
.row .lb{color:var(--t2)}
.row .vl{font-weight:600;font-family:monospace}
.vg{color:var(--gr)}.vr{color:var(--rd)}.vy{color:var(--yw)}.vb{color:var(--bl)}.vc{color:var(--cy)}
.btn{display:inline-block;padding:9px 16px;margin:3px 3px 3px 0;border:2px solid var(--bd);border-radius:7px;background:transparent;color:var(--t1);font-size:12px;font-weight:600;cursor:pointer;transition:all .2s;text-transform:uppercase;letter-spacing:1px}
.btn:hover{border-color:var(--bl);background:rgba(33,150,243,.1)}
.btn.gr{border-color:var(--gr);color:var(--gr)}
.btn.yw{border-color:var(--yw);color:var(--yw)}
.btn.cy{border-color:var(--cy);color:var(--cy)}
.btn.rd{border-color:var(--rd);color:var(--rd)}
.btn.sm{padding:5px 10px;font-size:10px}
input[type=text]{background:var(--bg3);border:1px solid var(--bd);border-radius:6px;color:var(--t1);padding:9px 10px;font-family:monospace;font-size:13px;width:100%}
table{width:100%;border-collapse:collapse;font-size:12px}
table th{text-align:left;color:var(--t2);text-transform:uppercase;font-size:10px;letter-spacing:1px;padding:6px;border-bottom:1px solid var(--bd);position:sticky;top:0;background:var(--bg2)}
table td{padding:6px;border-bottom:1px solid rgba(255,255,255,.04);font-family:monospace}
.tblwrap{max-height:520px;overflow-y:auto}
.console{max-height:520px;overflow-y:auto;font-family:monospace;font-size:11px;background:var(--bg3);border-radius:6px;padding:8px}
.console .ln{padding:3px 4px;border-bottom:1px solid rgba(255,255,255,.03);white-space:pre-wrap;word-break:break-all}
.console .ln .tag{display:inline-block;width:30px;font-weight:700}
.console .ln.rx .tag{color:var(--cy)}
.console .ln.tx .tag{color:var(--yw)}
.console .ln .ts{color:var(--t2);margin-right:6px}
.mapped{color:var(--gr)}
.unmapped{color:var(--t2)}
.ftr{text-align:center;padding:14px;color:var(--t2);font-size:10px;border-top:1px solid var(--bd);margin-top:16px}
@media(max-width:768px){.grid{grid-template-columns:1fr}.hdr h1{font-size:15px}}
</style>
</head>
<body>
<div class="hdr">
  <h1>WINDCON Dashboard</h1>
  <span id="conn" class="st err">DISCONNECTED</span>
</div>
<div class="nav">
  <button class="act" onclick="showPage('overview',this)">Overview</button>
  <button onclick="showPage('registers',this)">Registers</button>
  <button onclick="showPage('raw',this)">Raw Stream</button>
  <button onclick="showPage('commands',this)">Commands</button>
</div>

<!-- OVERVIEW -->
<div id="page-overview" class="page act">
  <div class="grid">
    <div class="card">
      <h3>Mega Link</h3>
      <div class="row"><span class="lb">Last Line Age</span><span id="mega_age" class="vl">-</span></div>
      <div class="row"><span class="lb">Round-Trip Time</span><span id="rtt" class="vl vc">-</span></div>
      <div class="row"><span class="lb">Sequence Gaps</span><span id="gaps" class="vl vy">0</span></div>
      <div class="row"><span class="lb">Last Seq</span><span id="last_seq" class="vl">-</span></div>
    </div>
    <div class="card">
      <h3>Stream Counters</h3>
      <div class="row"><span class="lb">Raw Frames Seen</span><span id="raw_count" class="vl">0</span></div>
      <div class="row"><span class="lb">Register Updates</span><span id="reg_updates" class="vl">0</span></div>
      <div class="row"><span class="lb">Known Registers</span><span id="reg_count" class="vl vg">0</span></div>
    </div>
    <div class="card">
      <h3>ESP Diagnostics</h3>
      <div class="row"><span class="lb">WiFi RSSI</span><span id="rssi" class="vl">-</span></div>
      <div class="row"><span class="lb">Free Heap</span><span id="heap" class="vl">-</span></div>
      <div class="row"><span class="lb">Uptime</span><span id="uptime" class="vl">-</span></div>
      <div class="row"><span class="lb">WiFi Reconnects</span><span id="wifi_re" class="vl">0</span></div>
      <div class="row"><span class="lb">ESP IP</span><span id="esp_ip" class="vl">-</span></div>
    </div>
    <div class="card">
      <h3>Quick Actions</h3>
      <button class="btn cy" onclick="sendExec('LIST')">List Learned Regs</button>
      <button class="btn gr" onclick="sendExec('SAVE')">Save To EEPROM</button>
      <button class="btn yw" onclick="pingNow()">Ping Link</button>
    </div>
  </div>
</div>

<!-- REGISTERS -->
<div id="page-registers" class="page">
  <div class="card">
    <h3>Decoded Registers <a class="btn sm cy" href="/csv/regs" download="windcon_registers.csv">Download CSV</a></h3>
    <div class="tblwrap">
      <table>
        <thead><tr><th>Addr</th><th>Name</th><th>Raw</th><th>i16</th><th>Value</th><th>Unit</th><th>Seen</th><th>Age</th></tr></thead>
        <tbody id="regsBody"><tr><td colspan="8">No data yet</td></tr></tbody>
      </table>
    </div>
  </div>
</div>

<!-- RAW STREAM -->
<div id="page-raw" class="page">
  <div class="card">
    <h3>Raw Stream <a class="btn sm cy" href="/csv/raw" download="windcon_raw_log.csv">Download CSV</a></h3>
    <div class="console" id="rawConsole"><div class="ln">Waiting for data...</div></div>
  </div>
</div>

<!-- COMMANDS -->
<div id="page-commands" class="page">
  <div class="grid">
    <div class="card">
      <h3>Send Command To Mega</h3>
      <input type="text" id="cmdInput" placeholder="e.g. HEX:01 03 10 05 00 01, ASCII:01 03 10 00 00 0A, LIST, SAVE">
      <button class="btn cy" style="margin-top:8px;width:100%" onclick="sendCustom()">Send</button>
    </div>
    <div class="card">
      <h3>Presets</h3>
      <button class="btn" onclick="sendExec('LIST')">LIST</button>
      <button class="btn gr" onclick="sendExec('SAVE')">SAVE</button>
      <button class="btn rd" onclick="sendExec('CLEAR CONFIRM')">CLEAR CONFIRM</button>
      <button class="btn yw" onclick="pingNow()">PING</button>
    </div>
  </div>
</div>

<div class="ftr">WINDCON System &bull; ESP8266 Dashboard</div>

<script>
let currentPage = 'overview';

function showPage(page, btn) {
  currentPage = page;
  document.querySelectorAll('.page').forEach(p => p.classList.remove('act'));
  document.getElementById('page-' + page).classList.add('act');
  document.querySelectorAll('.nav button').forEach(b => b.classList.remove('act'));
  btn.classList.add('act');
}

function postCmd(obj) {
  fetch('/api/command', {method:'POST', body: JSON.stringify(obj)}).catch(e => console.error(e));
}
function sendExec(text) { postCmd({cmd:'exec', text:text}); }
function pingNow() { postCmd({cmd:'ping'}); }
function sendCustom() {
  const v = document.getElementById('cmdInput').value;
  if (!v) return;
  sendExec(v);
  document.getElementById('cmdInput').value = '';
}

function update() {
  fetch('/data').then(r=>r.json()).then(d => {
    const connected = d.mega_age_ms < 2000;
    document.getElementById('conn').className = 'st ' + (connected ? 'ok' : 'err');
    document.getElementById('conn').textContent = connected ? 'CONNECTED' : 'DISCONNECTED';

    document.getElementById('mega_age').textContent = d.mega_age_ms + 'ms';
    document.getElementById('rtt').textContent = d.link_rtt_ms < 0 ? '-' : d.link_rtt_ms + 'ms';
    document.getElementById('gaps').textContent = d.seq_gaps_total || 0;
    document.getElementById('last_seq').textContent = d.last_seq >= 0 ? d.last_seq : '-';
    document.getElementById('raw_count').textContent = d.raw_frame_count || 0;
    document.getElementById('reg_updates').textContent = d.reg_update_count || 0;
    document.getElementById('reg_count').textContent = d.reg_count || 0;
    document.getElementById('rssi').textContent = d.esp_rssi + ' dBm';
    document.getElementById('heap').textContent = d.esp_heap + ' B';
    document.getElementById('uptime').textContent = (d.esp_uptime_s/60).toFixed(1) + ' min';
    document.getElementById('wifi_re').textContent = d.esp_wifi_reconnects || 0;
    document.getElementById('esp_ip').textContent = d.esp_ip || '-';
  }).catch(e=>console.error(e));
}

function updateRegs() {
  if (currentPage !== 'registers') return;
  fetch('/regs').then(r=>r.json()).then(list => {
    let html = '';
    list.forEach(r => {
      const cls = r.mapped ? 'mapped' : 'unmapped';
      html += '<tr class="' + cls + '">';
      html += '<td>0x' + r.addr.toString(16).toUpperCase() + '</td>';
      html += '<td>' + (r.name || '-') + '</td>';
      html += '<td>' + r.raw + '</td>';
      html += '<td>' + r.i16 + '</td>';
      html += '<td>' + (r.mapped ? r.val.toFixed(2) : '-') + '</td>';
      html += '<td>' + (r.unit || '') + '</td>';
      html += '<td>' + r.seen + '</td>';
      html += '<td>' + Math.floor(r.age_ms/1000) + 's</td>';
      html += '</tr>';
    });
    document.getElementById('regsBody').innerHTML = html || '<tr><td colspan="8">No data yet</td></tr>';
  }).catch(e=>console.error(e));
}

function updateRaw() {
  if (currentPage !== 'raw') return;
  fetch('/rawlog').then(r=>r.json()).then(list => {
    let html = '';
    list.forEach(e => {
      html += '<div class="ln ' + e.dir + '"><span class="ts">' + Math.floor(e.age_ms/1000) + 's ago</span>';
      html += '<span class="tag">' + e.dir.toUpperCase() + '</span>';
      html += '<span>[' + e.type + '] ' + e.text + '</span></div>';
    });
    document.getElementById('rawConsole').innerHTML = html || '<div class="ln">No data yet</div>';
  }).catch(e=>console.error(e));
}

setInterval(update, 500);
setInterval(updateRegs, 800);
setInterval(updateRaw, 800);
update();
updateRegs();
updateRaw();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", PAGE_HTML);
}

void handleData() {
  String out = "{";
  out += "\"mega_age_ms\":" + String(lastMegaLineMs == 0 ? 999999 : (millis() - lastMegaLineMs));
  out += ",\"link_rtt_ms\":" + String(lastRttMs);
  out += ",\"seq_gaps_total\":" + String(seqGapsTotal);
  out += ",\"last_seq\":" + String(lastSeq);
  out += ",\"raw_frame_count\":" + String(rawFrameCount);
  out += ",\"reg_update_count\":" + String(regUpdateCount);
  out += ",\"reg_count\":" + String(regCount);
  out += ",\"esp_rssi\":" + String(WiFi.RSSI());
  out += ",\"esp_heap\":" + String(ESP.getFreeHeap());
  out += ",\"esp_uptime_s\":" + String(millis() / 1000UL);
  out += ",\"esp_wifi_reconnects\":" + String(wifiReconnectCount);
  out += ",\"esp_ip\":\"" + WiFi.localIP().toString() + "\"";
  out += "}";
  server.send(200, "application/json", out);
}

void handleRegs() {
  String out = "[";
  for (int i = 0; i < regCount; i++) {
    if (i > 0) out += ",";
    RegEntry &r = regTable[i];
    out += "{\"addr\":" + String(r.addr);
    out += ",\"name\":\"" + String(r.name) + "\"";
    out += ",\"unit\":\"" + String(r.unit) + "\"";
    out += ",\"raw\":" + String(r.raw);
    out += ",\"i16\":" + String(r.i16);
    out += ",\"val\":" + String(r.val, 3);
    out += ",\"mapped\":" + String(r.mapped ? "true" : "false");
    out += ",\"seen\":" + String(r.seenCount);
    out += ",\"age_ms\":" + String(millis() - r.lastMs);
    out += "}";
  }
  out += "]";
  server.send(200, "application/json", out);
}

void handleRawlog() {
  int count = rawLogFilled ? RAWLOG_LEN : rawLogIdx;
  String out = "[";
  for (int i = 0; i < count; i++) {
    int idx = rawLogIdx - 1 - i;
    if (idx < 0) idx += RAWLOG_LEN;
    if (i > 0) out += ",";
    RawLogEntry &e = rawLog[idx];
    out += "{\"type\":\"" + String(e.type) + "\"";
    out += ",\"dir\":\"" + String(e.dir) + "\"";
    out += ",\"text\":\"" + String(e.text) + "\"";
    out += ",\"age_ms\":" + String(millis() - e.ms);
    out += "}";
  }
  out += "]";
  server.send(200, "application/json", out);
}

String csvEscape(const String &s) {
  if (s.indexOf(',') == -1 && s.indexOf('"') == -1) return s;
  String out = "\"";
  for (unsigned int i = 0; i < s.length(); i++) {
    if (s[i] == '"') out += "\"\"";
    else out += s[i];
  }
  out += "\"";
  return out;
}

void handleCsvRegs() {
  String out = "addr_hex,name,mapped,raw,i16,value,unit,seen_count,last_seen_ms_ago\n";
  for (int i = 0; i < regCount; i++) {
    RegEntry &r = regTable[i];
    out += "0x" + String(r.addr, HEX) + ",";
    out += csvEscape(String(r.name)) + ",";
    out += String(r.mapped ? 1 : 0) + ",";
    out += String(r.raw) + ",";
    out += String(r.i16) + ",";
    out += String(r.val, 3) + ",";
    out += csvEscape(String(r.unit)) + ",";
    out += String(r.seenCount) + ",";
    out += String(millis() - r.lastMs) + "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=windcon_registers.csv");
  server.send(200, "text/csv", out);
}

void handleCsvRaw() {
  int count = rawLogFilled ? RAWLOG_LEN : rawLogIdx;
  String out = "time_ms_ago,type,dir,text\n";
  for (int i = 0; i < count; i++) {
    int idx = rawLogIdx - 1 - i;
    if (idx < 0) idx += RAWLOG_LEN;
    RawLogEntry &e = rawLog[idx];
    out += String(millis() - e.ms) + ",";
    out += String(e.type) + ",";
    out += String(e.dir) + ",";
    out += csvEscape(String(e.text)) + "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=windcon_raw_log.csv");
  server.send(200, "text/csv", out);
}

void handleCommand() {
  String body = server.arg("plain");
  body.trim();
  if (!body.startsWith("{")) {
    server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  if (body.indexOf("\"ping\"") != -1) {
    Serial.print(F("{\"cmd\":\"ping\",\"nonce\":"));
    Serial.print(millis());
    Serial.println(F("}"));
    pingSentMs = millis();
    pingAwaitingReply = true;
  } else if (body.indexOf("\"exec\"") != -1) {
    String text = extractStrField(body, "text");
    if (text.length() > 0) sendExecToMega(text);
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

// ============================================================================
// --- SETUP / LOOP ---
// ============================================================================
void setup() {
  Serial.begin(115200);
  rxLineBuffer.reserve(400);

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" WINDCON Dashboard - ESP8266"));
  Serial.println(F("========================================="));
  Serial.println(F("(Note: once wired to the Mega, these lines share the"));
  Serial.println(F(" Mega link - the Mega ignores anything not starting with '{')"));

  bootMs = millis();
  connectWifi();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/regs", HTTP_GET, handleRegs);
  server.on("/rawlog", HTTP_GET, handleRawlog);
  server.on("/csv/regs", HTTP_GET, handleCsvRegs);
  server.on("/csv/raw", HTTP_GET, handleCsvRaw);
  server.on("/api/command", HTTP_POST, handleCommand);
  server.begin();

  Serial.print(F("Dashboard ready: http://"));
  Serial.println(WiFi.localIP());
}

void loop() {
  server.handleClient();
  maintainWifi();
  pollMegaSerial();
  sendHeartbeatPingIfDue();
  printStatusIfDue();
}
