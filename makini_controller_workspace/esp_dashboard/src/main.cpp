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
#include "dashboard_html.h"

void handleRoot() {
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "text/html", (PGM_P)PAGE_HTML_GZ, PAGE_HTML_GZ_LEN);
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
  Serial.setRxBufferSize(2048);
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