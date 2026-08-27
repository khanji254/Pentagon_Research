/*
 * Mega UDP pipe test – with ESP debug print
 * Sends {"n":counter} every second
 * Receives commands (led_on/led_off) and prints ESP debug info
 */

#include <Arduino.h>

unsigned long lastSend = 0;
int counter = 0;
String cmdBuf = "";

void setup() {
  Serial.begin(115200);       // USB debug
  Serial3.begin(115200);      // to ESP8266
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.println("Mega ready. Waiting for ESP debug...");
}

void loop() {
  // Receive from ESP
  while (Serial3.available()) {
    char c = Serial3.read();
    if (c == '\n') {
      cmdBuf.trim();
      if (cmdBuf.length() == 0) continue;

      // Check for debug info from ESP
      if (cmdBuf.startsWith("{\"debug\"")) {
        Serial.print("ESP Debug: ");
        Serial.println(cmdBuf);
      }
      // Handle commands
      else if (cmdBuf.indexOf("led_on") >= 0) {
        digitalWrite(LED_BUILTIN, HIGH);
        Serial.println("LED ON");
      } else if (cmdBuf.indexOf("led_off") >= 0) {
        digitalWrite(LED_BUILTIN, LOW);
        Serial.println("LED OFF");
      } else {
        // Print any other unexpected messages
        Serial.print("ESP raw: ");
        Serial.println(cmdBuf);
      }
      cmdBuf = "";
    } else {
      cmdBuf += c;
    }
  }

  // Send counter every second
  if (millis() - lastSend >= 1000) {
    String msg = "{\"n\":" + String(counter) + "}";
    Serial3.println(msg);
    Serial.println("Sent: " + msg);
    counter++;
    lastSend = millis();
  }
}