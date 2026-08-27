/*
 * RS485 -> ESP8266 -> TCP raw relay  (Mega side)
 * Board: RobotDyn MEGA+WiFi R3 (ATmega2560 + onboard ESP8266)
 *
 * Data flow (one-way, nothing buffered/parsed/stored on the Mega):
 *
 *   RS485 bus --(Serial1)--> Mega --(Serial3)--> ESP8266 --(TCP)--> dashboard
 *
 * A second, independent channel carries link-health info the OTHER way,
 * over the same physical wires:
 *
 *   ESP8266 --(TX3->RX3)--> Mega --(Serial/USB)--> your PC / Serial Monitor
 *
 * ---------------------------------------------------------------------
 * TEST MODE
 * ---------------------------------------------------------------------
 * Set SIMULATE_RS485 to 1 (default) to have the Mega generate a canned
 * stream of real-looking frames on its own, instead of reading the RS485
 * bus - useful for proving out the ESP link + TCP dashboard without a
 * physical RS485 device connected. Each frame is sent to the ESP with the
 * same CRLF line framing a real RS485 device would use, so the ESP and
 * dashboard code don't need to know the difference.
 *
 * Set SIMULATE_RS485 to 0 to go back to relaying the real RS485 bus.
 * ---------------------------------------------------------------------
 *
 * Wiring:
 *   MAX485 DE/RE -> pin 3, held LOW permanently (receive-only, we never
 *                   transmit on the RS485 bus in this relay)
 *   MAX485 RO    -> Mega RX1 (pin 19) / Serial1
 *   MAX485 DI    -> not used
 *   Mega <-> onboard ESP8266: fixed internal wiring on this board = Serial3
 *
 * Serial RX/TX buffer sizes are raised to 256 bytes via build_flags in
 * platformio.ini (can't be done with a #define here - see that file).
 */

#include <Arduino.h>
#include <avr/pgmspace.h>

#define SIMULATE_RS485 1   // 1 = send canned test frames, 0 = relay real RS485

#define RS485     Serial1     // RS485 bus (RO into Mega RX1)
#define ESP_LINK  Serial3     // internal link to the onboard ESP8266

const uint8_t DE_RE_PIN = 3;

const unsigned long RS485_BAUD = 115200;  // <-- set to match your RS485 device
const unsigned long ESP_BAUD   = 115200;  // must match Serial.begin() in the ESP sketch

String espLineBuf = "";

// ---------------------------------------------------------------------
// Simulated frame table (stored in flash, not RAM, via PROGMEM)
// ---------------------------------------------------------------------
#if SIMULATE_RS485
const char simFrame00[] PROGMEM = ":010314FCF7002CECA02710FCF20003FF35ECEC3F09ECF2E3";
const char simFrame01[] PROGMEM = ":010314FE1700AEEC9D2710FDC30003FF37ECD83F88ECC233";
const char simFrame02[] PROGMEM = ":010314FD77FF07EC992710FC8C0003FF35ECE141B7ED0140";
const char simFrame03[] PROGMEM = ":010314FDA2FF63EC952710FDA10003FF37ECD23FFAECC3B2";
const char simFrame04[] PROGMEM = ":010314FCE1001FEC922710FC7F0003FF36ECDA4034ECFD61";
const char simFrame05[] PROGMEM = ":010314FE24012CEC8E2710FE0C0003FF38ECC93F15ECA40B";
const char simFrame06[] PROGMEM = ":010314FDC4FFB4EC8B2710FCA70003FF37ECCB41EFECF126";
const char simFrame07[] PROGMEM = ":010314FDC7FF44EC872710FE4A0003FF37ECC73F0BEC903D";
const char simFrame08[] PROGMEM = ":010314FCF80024EC842710FD050003FF38ECBF3F92ECD2B3";
const char simFrame09[] PROGMEM = ":010314FD5C0035EC812710FDB00003FF36ECCB3E69ECAADD";
const char simFrame10[] PROGMEM = ":010314FDF30079EC7D2710FD6C0003FF3AECB94083ECB531";
const char simFrame11[] PROGMEM = ":010314FD65FE81EC7A2710FD520003FF39ECC94054ECB7F4";
const char simFrame12[] PROGMEM = ":010314FD35FFB4EC762710FD410003FF3CECB84066ECB800";
const char simFrame13[] PROGMEM = ":010314FCD00008EC732710FCF10003FF3DECC73F45ECC46B";
const char simFrame14[] PROGMEM = ":010314FE1200DCEC702710FD8D0003FF41ECAC4022ECA016";
const char simFrame15[] PROGMEM = ":010314FD5BFF5DEC6C2710FC730003FF40ECBC421CECD929";
const char simFrame16[] PROGMEM = ":010314FE05FF81EC692710FDC00003FF42ECA240D8EC8EB8";
const char simFrame17[] PROGMEM = ":010314FCB6FFB6EC662710FC800003FF41ECAB40C9ECCFDE";
const char simFrame18[] PROGMEM = ":010314FDAB00A1EC622710FDC00003FF40ECA13F57EC8884";
const char simFrame19[] PROGMEM = ":010314FDAF00C9EC5F2710FCD00003FF41EC9A4189ECB8EE";
const char simFrame20[] PROGMEM = ":010314FE52002EEC5C2710FDF60003FF3EEC9940B0EC77E0";
const char simFrame21[] PROGMEM = ":010314FD80FF30EC582710FCF70003FF3FEC9441F3ECA944";
const char simFrame22[] PROGMEM = ":010314FD5EFFBFEC552710FE380003FF3CEC943E55EC6183";
const char simFrame23[] PROGMEM = ":010314FD6A00E3EC522710FD540003FF3EEC833FDFEC8E91";
const char simFrame24[] PROGMEM = ":010314FDCB0065EC4F2710FE1F0003FF3BEC8F3EE8EC5C06";
const char simFrame25[] PROGMEM = ":010314FE270076EC4B2710FD8E0003FF37EC7A4176EC7C96";
const char simFrame26[] PROGMEM = ":010314FDDDFEB0EC482710FDA10003FF35EC854105EC700D";
const char simFrame27[] PROGMEM = ":010314FDE0FFC4EC452710FE1F0003FF33EC6C4063EC5651";
const char simFrame28[] PROGMEM = ":010314FD2AFFF1EC422710FD750003FF2EEC773F6EEC7856";
const char simFrame29[] PROGMEM = ":010314FE0E00F0EC3F2710FDFE0003FF2CEC603FE2EC57B1";
const char simFrame30[] PROGMEM = ":010314FE0C0056EC3B2710FD3C0003FF27EC6C4165EC7A64";
const char simFrame31[] PROGMEM = ":010314FED1006EEC382710FE450003FF25EC534156EC44E0";
const char simFrame32[] PROGMEM = ":010314FDA4FF18EC352710FCED0003FF1FEC614293EC8A36";
const char simFrame33[] PROGMEM = ":010314FE20FFC4EC322710FE540003FF20EC4F4090EC3A0D";
const char simFrame34[] PROGMEM = ":010314FD300010EC2F2710FCF60003FF1CEC5A4104EC8250";
const char simFrame35[] PROGMEM = ":010314FE1D00EFEC2C2710FE250003FF1FEC523FFAEC3CAC";

const char* const simFrames[] PROGMEM = {
  simFrame00, simFrame01, simFrame02, simFrame03, simFrame04, simFrame05,
  simFrame06, simFrame07, simFrame08, simFrame09, simFrame10, simFrame11,
  simFrame12, simFrame13, simFrame14, simFrame15, simFrame16, simFrame17,
  simFrame18, simFrame19, simFrame20, simFrame21, simFrame22, simFrame23,
  simFrame24, simFrame25, simFrame26, simFrame27, simFrame28, simFrame29,
  simFrame30, simFrame31, simFrame32, simFrame33, simFrame34, simFrame35
};
const uint8_t NUM_SIM_FRAMES = sizeof(simFrames) / sizeof(simFrames[0]);

uint8_t simIndex = 0;
unsigned long lastSimSend = 0;
const unsigned long SIM_INTERVAL_MS = 67;    // ~15 frames/sec (3x the original 200ms/5fps) - adjust to taste

void sendSimFrame() {
  char buf[64];
  strcpy_P(buf, (char*)pgm_read_word(&(simFrames[simIndex])));

  ESP_LINK.print(buf);
  ESP_LINK.print("\r\n");           // same line framing a real RS485 device would send

  Serial.print(F("[SIM] "));
  Serial.println(buf);

  simIndex = (simIndex + 1) % NUM_SIM_FRAMES;
}
#endif // SIMULATE_RS485

void handleEspLine(const String &line) {
  if (line.startsWith("{\"debug\"")) {
    Serial.print(F("[ESP] "));
    Serial.println(line);
  } else {
    // Anything the ESP forwards back that isn't a debug line - e.g. a
    // message the TCP server / dashboard side sent down to us.
    Serial.print(F("[ESP<-TCP] "));
    Serial.println(line);
  }
}

void setup() {
  Serial.begin(115200);                // USB serial monitor
  while (!Serial && millis() < 3000) {}

  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);        // permanent receive mode - we never TX on the bus

  RS485.begin(RS485_BAUD);
  ESP_LINK.begin(ESP_BAUD);

  espLineBuf.reserve(160);

  Serial.println();
#if SIMULATE_RS485
  Serial.println(F("Mega RS485 -> ESP relay ready (SIMULATE_RS485 = 1: sending test frames)."));
#else
  Serial.println(F("Mega RS485 -> ESP relay ready (relaying real RS485 bus)."));
#endif
  Serial.println(F("Waiting for ESP link status..."));
  Serial.println();
}

void loop() {
#if SIMULATE_RS485
  // ---- Simulated: send one canned frame every SIM_INTERVAL_MS ----
  if (millis() - lastSimSend >= SIM_INTERVAL_MS) {
    sendSimFrame();
    lastSimSend = millis();
  }
#else
  // ---- RS485 -> ESP : raw passthrough, byte by byte, nothing stored ----
  while (RS485.available()) {
    uint8_t b = RS485.read();
    ESP_LINK.write(b);
  }
#endif

  // ---- ESP -> Mega : link/debug status only, printed to USB serial ----
  while (ESP_LINK.available()) {
    char c = ESP_LINK.read();
    if (c == '\n') {
      espLineBuf.trim();
      if (espLineBuf.length() > 0) {
        handleEspLine(espLineBuf);
      }
      espLineBuf = "";
    } else if (c != '\r') {
      espLineBuf += c;
      if (espLineBuf.length() > 150) espLineBuf = "";  // guard against a runaway line
    }
  }
}
