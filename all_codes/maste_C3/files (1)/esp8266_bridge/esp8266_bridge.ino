/*
 * ============================================================================
 * NEXA ROBOTICS — ESP8266 TCP BRIDGE  (esp8266_bridge.ino)
 * ============================================================================
 * [ARCHITECTURE CHANGE] Rebuilt around the TCP approach you already verified
 * working end-to-end (your test ESP TCP server + raw Python socket client),
 * replacing the earlier UDP bridge. The ESP is the TCP *server* — the Python
 * dashboard server is the TCP *client* that connects to it. That flips the
 * old config problem on its head in a good way: instead of the ESP needing to
 * know the PC's IP (which changes with DHCP), the PC just needs the ESP's IP
 * once, and the ESP always accepts whoever connects on port 9999.
 *
 * DATA PATH (unchanged on the Mega side — Serial3 doesn't care what the ESP
 * does with the bytes on the other end):
 *   Mega Serial3 (TX14/RX15, 115200) <--> ESP Serial/UART0 <--> TCP:9999 <--> Python server
 *
 * WHAT THIS ADDS ON TOP OF YOUR TEST CODE:
 *  - WiFi auto-reconnect (your test code only connects once at boot)
 *  - Line-length guard on both forwarding directions (your test code's
 *    Mega->TCP buffer had no cap — a stuck/noisy line could grow forever)
 *  - Stale-client replacement kept from your test code (good instinct — kept
 *    as-is) plus a last-activity timeout as a second line of defense, since
 *    client.connected() can lag behind an actual dead TCP connection
 *  - Telemetry throughput headroom: MAX_LINE_LEN sized for the Mega's full
 *    ~500-700 byte telemetry JSON line (test code assumed short debug lines)
 *
 * [FIX][DEBUG] Reverted to your test code's in-band debug approach
 * ({"debug":...} JSON lines sent over the same Serial/UART0 link used for
 * the Mega telemetry+commands) instead of a separate Serial1/GPIO2 line.
 * On this integrated Mega+ESP8266 combo board, GPIO2 isn't reliably broken
 * out to anything reachable, so a "separate debug UART" was actually
 * invisible — worse, it was the likely source of the gibberish seen on the
 * Mega's Serial Monitor (stray/undefined behaviour on an unconnected/
 * misrouted line). Debug lines now ride Serial3 to the Mega exactly like
 * your esp.ino.txt test did, and mega_controller.ino echoes them straight
 * to its own USB Serial — matching mega.ino.txt's
 * `cmdBuf.startsWith("{\"debug\"")` pattern. No second UART needed at all.
 * ============================================================================
 */

#include <ESP8266WiFi.h>

// ============================================================================
// --- CONFIGURATION — EDIT THESE FOR YOUR NETWORK ---
// ============================================================================
const char* WIFI_SSID = "Songa Mobility HQ";   // [EDIT] your WiFi network name
const char* WIFI_PASS = "AmpItUp!";            // [EDIT] your WiFi password

const uint16_t TCP_PORT = 9999;   // must match ESP_PORT in makini_server.py

const unsigned long WIFI_RETRY_INTERVAL_MS = 5000;   // how often to retry a dropped WiFi link
const unsigned long CLIENT_IDLE_TIMEOUT_MS = 15000;  // drop a client we haven't heard from in this long
const size_t         MAX_LINE_LEN          = 2048;   // guards against runaway buffer growth; current telemetry is ~700-900B

// ============================================================================
// --- GLOBAL STATE ---
// ============================================================================
WiFiServer server(TCP_PORT);
WiFiClient client;

String megaToTcpBuffer;   // bytes from Mega (Serial), being assembled into a line
String tcpToMegaBuffer;   // bytes from TCP client, being assembled into a line
unsigned long lastClientActivityMs = 0;
unsigned long megaLinesForwarded = 0;
unsigned long tcpLinesForwarded = 0;
unsigned long megaLinesDropped = 0;
unsigned long megaLinesTruncated = 0;
unsigned long lastStatsMs = 0;
bool megaLineOverflow = false;

// ============================================================================
// --- DEBUG OUTPUT (in-band, over the same Serial/UART0 link as the Mega) ---
// [FIX] Matches esp.ino.txt's proven pattern: wrap status messages as
// {"debug":"..."} and send them over the SAME Serial the Mega/TCP bridging
// already uses. This never collides with real telemetry/commands because
// it's ESP->Mega only traffic (writing Serial.println() here doesn't loop
// back into this device's own Serial.available()) — the Mega distinguishes
// it from a command by the "debug" key, exactly like mega.ino.txt does, and
// echoes it to its own USB Serial for visibility. Quotes are stripped from
// msg so a message can never accidentally break the JSON shape.
// ============================================================================
void dbg(const String &msg) {
  String safe = msg;
  safe.replace("\"", "'");
  Serial.println("{\"debug\":\"" + safe + "\"}");
}

// ============================================================================
// --- WIFI CONNECT / MAINTAIN ---
// ============================================================================
void connectWifi() {
  dbg("WiFi connecting to " + String(WIFI_SSID));
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    dbg("WiFi connected, IP " + WiFi.localIP().toString());
  } else {
    dbg("WiFi connect attempt timed out, will keep retrying");
  }
}

void maintainWifi() {
  static unsigned long lastRetry = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastRetry >= WIFI_RETRY_INTERVAL_MS) {
      lastRetry = millis();
      dbg("WiFi link down, retrying");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
}

// ============================================================================
// --- TCP CLIENT MANAGEMENT ---
// Accepts exactly one client at a time (the Python server). If a new
// connection comes in while one is already active, the old one is assumed
// stale and replaced — matches the behaviour you already verified working.
// ============================================================================
void acceptNewClientIfAny() {
  WiFiClient incoming = server.available();
  if (!incoming) return;

  if (client && client.connected()) {
    dbg("New connection arrived while one was active, replacing stale client");
    client.stop();
  }
  client = incoming;
  client.setTimeout(100); // short blocking-read timeout for readStringUntil()
  lastClientActivityMs = millis();
  megaToTcpBuffer = "";
  tcpToMegaBuffer = "";
  dbg("Client connected: " + client.remoteIP().toString());
}

// A belt-and-suspenders liveness check: client.connected() can be slow to
// notice a dead peer (e.g. PC slept, cable pulled, router dropped the NAT
// entry) since TCP has no built-in "are you still there" without traffic.
// If we haven't seen any bytes from the client in CLIENT_IDLE_TIMEOUT_MS,
// drop it so a fresh connection is free to take its place.
void checkClientTimeout() {
  if (!client) return;
  if (!client.connected()) {
    dbg("Client disconnected");
    client.stop();
    return;
  }
  if (millis() - lastClientActivityMs > CLIENT_IDLE_TIMEOUT_MS) {
    dbg("Client idle timeout, dropping connection");
    client.stop();
  }
}

// ============================================================================
// --- FORWARD: MEGA (Serial) -> TCP CLIENT ---
// Mega streams one JSON telemetry line every 100ms plus occasional debug
// text; we forward every line we see verbatim. Non-JSON lines are harmless —
// the Python server's parser already ignores anything not starting with '{'.
// ============================================================================
void pollMegaToTcp() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      megaToTcpBuffer.trim();
      if (megaToTcpBuffer.length() > 0) {
        if (client && client.connected()) {
          client.print(megaToTcpBuffer);
          client.print("\n");
          lastClientActivityMs = millis();
          megaLinesForwarded++;
        } else {
          megaLinesDropped++;
        }
        if (megaLineOverflow) {
          megaLinesTruncated++;
          dbg("Mega line truncated before forward");
        }
        // (dropped silently if no client — Mega doesn't need to know)
      }
      megaToTcpBuffer = "";
      megaLineOverflow = false;
    } else {
      if (megaToTcpBuffer.length() < MAX_LINE_LEN) {
        megaToTcpBuffer += c;
      } else {
        megaLineOverflow = true;
      }
    }
    yield();
  }
}

// ============================================================================
// --- FORWARD: TCP CLIENT -> MEGA (Serial) ---
// Commands are short single-line JSON (e.g. {"cmd":"estop"}), forwarded
// straight through to Serial3 on the Mega side.
// ============================================================================
void pollTcpToMega() {
  if (!(client && client.connected())) return;

  while (client.available()) {
    char c = (char)client.read();
    lastClientActivityMs = millis();
    if (c == '\n') {
      tcpToMegaBuffer.trim();
      if (tcpToMegaBuffer.length() > 0) {
        Serial.println(tcpToMegaBuffer);
        tcpLinesForwarded++;
        // NOTE: no dbg() echo here — the command line itself already went to
        // the Mega above; a second debug line right after it would just be
        // noise on top of noise. Debug is reserved for state changes (WiFi,
        // client connect/disconnect), not every routine command forward.
      }
      tcpToMegaBuffer = "";
    } else if (c != '\r') {
      if (tcpToMegaBuffer.length() < MAX_LINE_LEN) tcpToMegaBuffer += c;
    }
    yield();
  }
}

// ============================================================================
// --- SETUP / LOOP ---
// ============================================================================
void setup() {
  Serial.begin(115200);     // Mega link (Serial3 TX/RX on the Mega side) — also carries debug now
  megaToTcpBuffer.reserve(MAX_LINE_LEN + 8);
  tcpToMegaBuffer.reserve(MAX_LINE_LEN + 8);

  dbg("ESP8266 TCP bridge starting");
  connectWifi();

  server.begin();
  server.setNoDelay(true); // disable Nagle — telemetry is many small frequent lines, not bulk data
  dbg("TCP server listening on port " + String(TCP_PORT));
}

void loop() {
  maintainWifi();
  acceptNewClientIfAny();
  checkClientTimeout();
  pollMegaToTcp();
  pollTcpToMega();

  if (millis() - lastStatsMs >= 5000) {
    dbg("bridge stats mega_fwd=" + String(megaLinesForwarded) +
        " tcp_fwd=" + String(tcpLinesForwarded) +
        " mega_drop=" + String(megaLinesDropped) +
        " mega_trunc=" + String(megaLinesTruncated) +
        " client=" + String(client && client.connected() ? "up" : "down") +
        " wifi=" + String(WiFi.status() == WL_CONNECTED ? "up" : "down"));
    lastStatsMs = millis();
  }

  yield();
}
