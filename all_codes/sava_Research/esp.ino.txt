/*
 * ESP TCP Server – with disconnect detection
 * Reports "Client connected" / "Client disconnected" to Mega
 */

#include <ESP8266WiFi.h>

const char* ssid = "Songa Mobility HQ";
const char* password = "AmpItUp!";
const unsigned int tcpPort = 9999;

WiFiServer server(tcpPort);
WiFiClient client;
String serialBuf = "";
bool clientWasConnected = false;

void setup() {
  Serial.begin(115200);
  Serial.println("\nESP TCP server (with disconnect detect)");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi OK. IP: " + WiFi.localIP().toString());
  server.begin();
  Serial.println("TCP server on port " + String(tcpPort));
}

void loop() {
  // --- Accept new client if none ---
  if (!client || !client.connected()) {
    // Try to get a new client
    WiFiClient newClient = server.available();
    if (newClient) {
      if (client) client.stop();  // clean old one
      client = newClient;
      client.setTimeout(100);     // short timeout for reads
      Serial.println("{\"debug\":{\"client\":\"connected\"}}");
      clientWasConnected = true;
    }
  }

  // --- Check if still connected ---
  if (client && clientWasConnected) {
    // A real check: try to read one byte without blocking
    if (client.available()) {
      // Data available – still alive
    } else {
      // No data – test connection by reading with 0 timeout
      int test = client.peek();
      if (test < 0 && !client.connected()) {
        // Connection lost
        Serial.println("{\"debug\":{\"client\":\"disconnected\"}}");
        client.stop();
        clientWasConnected = false;
      }
    }
  }

  // --- Mega -> TCP ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      serialBuf.trim();
      if (serialBuf.length() > 0) {
        if (client && client.connected()) {
          client.println(serialBuf);
          Serial.println("TCP sent: " + serialBuf);
        } else {
          Serial.println("No client, dropped: " + serialBuf);
        }
      }
      serialBuf = "";
    } else {
      serialBuf += c;
    }
  }

  // --- TCP -> Mega ---
  if (client && client.connected()) {
    while (client.available()) {
      String line = client.readStringUntil('\n');
      line.trim();
      if (line.length() > 0) {
        Serial.println(line);          // forward to Mega
        Serial.println("TCP->Mega: " + line);
      }
    }
  }

  yield();
}