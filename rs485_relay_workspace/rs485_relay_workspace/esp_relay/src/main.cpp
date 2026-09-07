/*
 * ============================================================================
 * MAKINI RS485 -> ESP8266 Live Web Dashboard & Telemetry Stream
 * Board: RobotDyn MEGA+WiFi R3 (Onboard ESP8266)
 *
 * Features:
 *   1. Embedded Web Server on port 80 - No PC server required!
 *      Hosts a high-performance, dark-themed responsive dashboard.
 *   2. Non-blocking UART Ingestion with 2048-byte RX buffer.
 *   3. Real-time Modbus-ASCII decoder & LRC checksum validation.
 *   4. Sliding-window FPS & latency tracker.
 *   5. Continuous debug telemetry streaming to Arduino Mega via Serial:
 *      - {"debug":{"wifi":"connecting"}}
 *      - {"debug":{"wifi":"connected","ip":"...","url":"http://.../","rssi":...}}
 *      - Periodic heartbeat: {"debug":{"status":"ok","fps":...,"frames":...,"lrc_ok":...}}
 * ============================================================================
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

// ---------------------------------------------------------------------------
// CONFIGURATION
// ---------------------------------------------------------------------------
const char* WIFI_SSID = "Songa Mobility HQ";
const char* WIFI_PASS = "AmpItUp!";

ESP8266WebServer server(80);

// ---------------------------------------------------------------------------
// METRICS & TELEMETRY STATE
// ---------------------------------------------------------------------------
unsigned long totalFrames  = 0;
unsigned long totalBytes   = 0;
unsigned long lrcOkCount   = 0;
unsigned long lrcFailCount = 0;
unsigned long lastFrameMs  = 0;

// Sliding window for FPS calculation (last 30 frames)
#define FPS_WINDOW 30
unsigned long frameTimeHistory[FPS_WINDOW];
uint8_t fpsHead = 0;
uint8_t fpsCount = 0;
float currentFps = 0.0f;

#define RECENT_FRAMES_MAX 12
struct FrameRecord {
  unsigned long timeMs;
  char raw[64];
  uint8_t addr;
  uint8_t func;
  bool lrcOk;
  uint8_t claimedLrc;
  uint8_t computedLrc;
};
FrameRecord recentFrames[RECENT_FRAMES_MAX];
uint8_t recentFramesHead = 0;
uint8_t recentFramesCount = 0;

// Periodic reporting to Mega
unsigned long lastMegaReportMs = 0;
const unsigned long MEGA_REPORT_INTERVAL_MS = 2000;

// Line accumulation buffer from Mega
String megaLineBuf = "";

// ---------------------------------------------------------------------------
// HELPER FUNCTIONS
// ---------------------------------------------------------------------------
void sendDebugToMega(const String &jsonContent) {
  Serial.print("{\"debug\":");
  Serial.print(jsonContent);
  Serial.println("}");
}

static uint8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0xFF;
}

void recordFrameTime(unsigned long now) {
  frameTimeHistory[fpsHead] = now;
  fpsHead = (fpsHead + 1) % FPS_WINDOW;
  if (fpsCount < FPS_WINDOW) fpsCount++;

  if (fpsCount > 1) {
    uint8_t oldestIdx = (fpsHead - fpsCount + FPS_WINDOW) % FPS_WINDOW;
    unsigned long dt = now - frameTimeHistory[oldestIdx];
    if (dt > 0) {
      currentFps = ((float)(fpsCount - 1) * 1000.0f) / (float)dt;
    }
  }
}

void parseAndRecordModbusFrame(const String &line) {
  unsigned long now = millis();
  totalFrames++;
  totalBytes += line.length();
  lastFrameMs = now;
  recordFrameTime(now);

  if (!line.startsWith(":")) {
    lrcFailCount++;
    return;
  }

  size_t len = line.length();
  if (len < 7 || (len % 2 == 0)) { // Must be odd length (1 colon + even hex count)
    lrcFailCount++;
    return;
  }

  uint8_t bytes[64];
  size_t byteCount = 0;
  for (size_t i = 1; i + 1 < len; i += 2) {
    uint8_t hi = hexNibble(line[i]);
    uint8_t lo = hexNibble(line[i + 1]);
    if (hi == 0xFF || lo == 0xFF) {
      lrcFailCount++;
      return;
    }
    bytes[byteCount++] = (hi << 4) | lo;
  }

  if (byteCount < 3) {
    lrcFailCount++;
    return;
  }

  // LRC verification
  uint8_t sum = 0;
  for (size_t i = 0; i < byteCount - 1; i++) {
    sum += bytes[i];
  }
  uint8_t computedLrc = (uint8_t)((0x100 - (sum & 0xFF)) & 0xFF);
  uint8_t claimedLrc  = bytes[byteCount - 1];
  bool lrcOk = (computedLrc == claimedLrc);

  if (lrcOk) lrcOkCount++;
  else lrcFailCount++;

  // Save into circular frame buffer
  FrameRecord &r = recentFrames[recentFramesHead];
  r.timeMs = now;
  strncpy(r.raw, line.c_str(), sizeof(r.raw) - 1);
  r.raw[sizeof(r.raw) - 1] = '\0';
  r.addr = bytes[0];
  r.func = bytes[1];
  r.lrcOk = lrcOk;
  r.claimedLrc = claimedLrc;
  r.computedLrc = computedLrc;

  recentFramesHead = (recentFramesHead + 1) % RECENT_FRAMES_MAX;
  if (recentFramesCount < RECENT_FRAMES_MAX) recentFramesCount++;
}

// ---------------------------------------------------------------------------
// EMBEDDED DASHBOARD HTML (Gzipped in Flash PROGMEM via dashboard_html.h)
// ---------------------------------------------------------------------------
#include "dashboard_html.h"

// ---------------------------------------------------------------------------
// HTTP ROUTE HANDLERS
// ---------------------------------------------------------------------------
void handleRoot() {
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "text/html", (PGM_P)DASHBOARD_HTML_GZ, DASHBOARD_HTML_GZ_LEN);
}

void handleData() {
  String json = "{";
  json += "\"fps\":" + String(currentFps, 1) + ",";
  json += "\"total_frames\":" + String(totalFrames) + ",";
  json += "\"total_bytes\":" + String(totalBytes) + ",";
  json += "\"lrc_ok\":" + String(lrcOkCount) + ",";
  json += "\"lrc_fail\":" + String(lrcFailCount) + ",";
  float secSince = (lastFrameMs > 0) ? ((millis() - lastFrameMs) / 1000.0f) : -1.0f;
  json += "\"sec_since_last\":" + String(secSince, 2) + ",";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"rssi\":" + String(WiFi.RSSI()) + ",";
  json += "\"free_heap\":" + String(ESP.getFreeHeap()) + ",";
  json += "\"frames\":[";
  for (int i = 0; i < recentFramesCount; i++) {
    int idx = (recentFramesHead - 1 - i + RECENT_FRAMES_MAX) % RECENT_FRAMES_MAX;
    if (i > 0) json += ",";
    json += "{";
    json += "\"time_ms\":" + String(recentFrames[idx].timeMs) + ",";
    json += "\"addr\":" + String(recentFrames[idx].addr) + ",";
    json += "\"func\":" + String(recentFrames[idx].func) + ",";
    json += "\"lrc_ok\":" + String(recentFrames[idx].lrcOk ? "true" : "false") + ",";
    char cHex[4], kHex[4];
    sprintf(cHex, "%02X", recentFrames[idx].claimedLrc);
    sprintf(kHex, "%02X", recentFrames[idx].computedLrc);
    json += "\"lrc_c\":\"" + String(cHex) + "\",";
    json += "\"lrc_k\":\"" + String(kHex) + "\",";
    json += "\"raw\":\"" + String(recentFrames[idx].raw) + "\"";
    json += "}";
  }
  json += "]}";
  server.send(200, "application/json", json);
}

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
  // Expand UART RX buffer to 2048 bytes before begin() so HTTP handlers never starve serial
  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
  megaLineBuf.reserve(128);

  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP); // Disable power save to ensure live, non-bursty packets
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  sendDebugToMega("{\"wifi\":\"connecting\"}");

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start < 20000)) {
    delay(200);
  }

  if (WiFi.status() == WL_CONNECTED) {
    String ipStr = WiFi.localIP().toString();
    sendDebugToMega("{\"wifi\":\"connected\",\"ip\":\"" + ipStr + "\",\"url\":\"http://" + ipStr + "/\",\"rssi\":" + String(WiFi.RSSI()) + "}");
  } else {
    sendDebugToMega("{\"wifi\":\"failed\"}");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/ping", HTTP_GET, []() { server.send(200, "text/plain", "OK"); });
  server.begin();
}

// ---------------------------------------------------------------------------
// MAIN LOOP
// ---------------------------------------------------------------------------
void loop() {
  server.handleClient();

  // Non-blocking UART drain
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      megaLineBuf.trim();
      if (megaLineBuf.length() > 0) {
        parseAndRecordModbusFrame(megaLineBuf);
      }
      megaLineBuf = "";
    } else if (c != '\r') {
      if (megaLineBuf.length() < 120) {
        megaLineBuf += c;
      } else {
        megaLineBuf = ""; // guard against runaway noise
      }
    }
  }

  // Periodic debug telemetry back to Mega
  unsigned long now = millis();
  if (now - lastMegaReportMs >= MEGA_REPORT_INTERVAL_MS) {
    lastMegaReportMs = now;
    if (WiFi.status() == WL_CONNECTED) {
      sendDebugToMega("{\"status\":\"running\",\"ip\":\"" + WiFi.localIP().toString() + "\",\"fps\":" + String(currentFps, 1) + ",\"frames\":" + String(totalFrames) + ",\"lrc_ok\":" + String(lrcOkCount) + ",\"lrc_fail\":" + String(lrcFailCount) + ",\"rssi\":" + String(WiFi.RSSI()) + "}");
    } else {
      sendDebugToMega("{\"wifi\":\"disconnected\"}");
    }
  }

  yield();
}

