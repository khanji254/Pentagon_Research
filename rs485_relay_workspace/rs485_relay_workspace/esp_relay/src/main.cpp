/*
 * RS485 -> ESP8266 -> TCP raw relay  (ESP8266 side)
 * Board: onboard ESP8266 of a RobotDyn MEGA+WiFi R3
 *
 * Receives raw bytes from the Mega on Serial (the internal link to the
 * Mega's Serial3), buffers them into complete lines, and forwards each
 * line to the connected TCP client as ONE write. Nothing beyond that one
 * line is parsed or stored - still a byte/line pipe, not a protocol
 * decoder.
 *
 * ---------------------------------------------------------------------
 * WHY WIFI SLEEP IS DISABLED (this is the fix for "stalls then sends a
 * big burst" - data arriving in chunks instead of live)
 * ---------------------------------------------------------------------
 * ESP8266 station mode enables WiFi modem sleep by default: the radio
 * powers down between periodic wake windows to save energy, and any
 * outgoing TCP data queued during a sleep window doesn't actually go over
 * the air until the radio wakes - so instead of each frame going out as
 * it's produced, they pile up and burst out together on each wake cycle.
 * That's exactly "stalls then sends a large stream, repeat".
 *
 * WiFi.setSleepMode(WIFI_NONE_SLEEP) keeps the radio continuously active,
 * trading a bit of power draw (irrelevant on a mains-powered board like
 * this one) for consistent, near-real-time delivery.
 *
 * ---------------------------------------------------------------------
 * WHY WRITES ARE NON-BLOCKING (separate fix, for stalls + truncated
 * frames in the dashboard log - see README for the full explanation)
 * ---------------------------------------------------------------------
 * client.print()/client.write() can block if the TCP send buffer is
 * full. Blocking stalls loop(), which stops draining the incoming Serial
 * buffer from the Mega, which overflows and drops bytes. Checking
 * client.availableForWrite() first and dropping the frame instead of
 * blocking keeps loop() responsive and the Serial link always drained.
 *
 * NOTE: this is a raw TCP socket, not a web server. Don't open the printed
 * address in a browser. Use dashboard_server.py, netcat, or telnet instead.
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>

const char* WIFI_SSID = "Songa Mobility HQ";
const char* WIFI_PASS = "AmpItUp!";
const unsigned int TCP_PORT = 9999;

WiFiServer server(TCP_PORT);
WiFiClient client;
bool clientWasConnected = false;

String megaLineBuf = "";

unsigned long txBytesSinceReport = 0;
unsigned long txLinesSinceReport = 0;
unsigned long droppedSlowClientSinceReport = 0;
unsigned long lastReportMs = 0;
const unsigned long REPORT_INTERVAL_MS = 2000;    // throttle periodic debug prints

unsigned long lastDropWarnMs = 0;
const unsigned long DROP_WARN_INTERVAL_MS = 3000; // throttle "no client" warnings

void debugMsg(const String &json) {
  Serial.print("{\"debug\":");
  Serial.print(json);
  Serial.println("}");
}

// Full "ip:port" endpoint string - this is what you actually connect a
// TCP client to (NOT a browser URL - there's no HTTP server here).
String tcpEndpoint() {
  return WiFi.localIP().toString() + ":" + String(TCP_PORT);
}

void setup() {
  Serial.begin(115200);                // link to Mega (Serial3 on the Mega side)
  megaLineBuf.reserve(160);

  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);  // keep the radio always-on for live delivery
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  debugMsg("{\"wifi\":\"connecting\"}");

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 30000) {
    delay(300);
  }

  if (WiFi.status() == WL_CONNECTED) {
    debugMsg("{\"wifi\":\"connected\",\"ip\":\"" + WiFi.localIP().toString() +
              "\",\"port\":" + String(TCP_PORT) +
              ",\"tcp_endpoint\":\"" + tcpEndpoint() + "\"}");
  } else {
    debugMsg("{\"wifi\":\"failed\"}");
  }

  server.begin();
  debugMsg("{\"tcp_server\":\"listening\",\"tcp_endpoint\":\"" + tcpEndpoint() + "\"}");
}

void loop() {
  // ---- WiFi watchdog ----
  static bool wasWifiConnected = true;
  bool isWifiConnected = (WiFi.status() == WL_CONNECTED);
  if (isWifiConnected != wasWifiConnected) {
    if (isWifiConnected) {
      debugMsg("{\"wifi\":\"reconnected\",\"ip\":\"" + WiFi.localIP().toString() +
                "\",\"port\":" + String(TCP_PORT) +
                ",\"tcp_endpoint\":\"" + tcpEndpoint() + "\"}");
    } else {
      debugMsg("{\"wifi\":\"disconnected\"}");
    }
    wasWifiConnected = isWifiConnected;
  }

  // ---- Accept / detect TCP client ----
  if (!client || !client.connected()) {
    if (clientWasConnected) {
      debugMsg("{\"client\":\"disconnected\"}");
      clientWasConnected = false;
    }
    WiFiClient newClient = server.available();
    if (newClient) {
      if (client) client.stop();
      client = newClient;
      client.setNoDelay(true);   // fine now that we send whole lines, not single bytes
      client.setTimeout(50);     // bound any accidental blocking read (see below) to 50ms
      clientWasConnected = true;
      debugMsg("{\"client\":\"connected\",\"ip\":\"" + client.remoteIP().toString() + "\"}");
    }
  }

  // ---- Mega -> TCP : buffer into complete lines, ONE non-blocking write per line ----
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (megaLineBuf.length() > 0) {
        size_t need = megaLineBuf.length() + 2;  // + "\r\n"
        if (client && client.connected()) {
          if ((size_t)client.availableForWrite() >= need) {
            client.print(megaLineBuf);
            client.print("\r\n");
            txBytesSinceReport += need;
            txLinesSinceReport++;
          } else {
            // TCP send buffer is full right now - drop this frame rather
            // than block loop() and let the incoming Serial buffer overflow.
            droppedSlowClientSinceReport++;
          }
        } else if (millis() - lastDropWarnMs > DROP_WARN_INTERVAL_MS) {
          debugMsg("{\"tx\":\"dropped_no_client\"}");
          lastDropWarnMs = millis();
        }
      }
      megaLineBuf = "";
    } else if (c != '\r') {
      megaLineBuf += c;
      if (megaLineBuf.length() > 200) megaLineBuf = "";  // guard against a runaway line
    }
  }

  // ---- periodic "bytes/lines sent + dropped" report (throttled) ----
  if (millis() - lastReportMs > REPORT_INTERVAL_MS) {
    if (txLinesSinceReport > 0 || droppedSlowClientSinceReport > 0) {
      debugMsg("{\"tx_bytes\":" + String(txBytesSinceReport) +
                ",\"tx_lines\":" + String(txLinesSinceReport) +
                ",\"dropped_slow_client\":" + String(droppedSlowClientSinceReport) + "}");
      txBytesSinceReport = 0;
      txLinesSinceReport = 0;
      droppedSlowClientSinceReport = 0;
    }
    lastReportMs = millis();
  }

  // ---- TCP -> Mega (optional: forward anything the server sends back) ----
  if (client && client.connected() && client.available()) {
    String line = client.readStringUntil('\n');  // bounded to 50ms by setTimeout() above
    line.trim();
    if (line.length() > 0) {
      Serial.println(line);   // Mega prints it as "[ESP<-TCP]"
    }
  }

  yield();
}
