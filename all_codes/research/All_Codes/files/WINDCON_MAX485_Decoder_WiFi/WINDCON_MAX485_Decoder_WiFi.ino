/*
  Arduino Mega + MAX485 — WINDCON Modbus ASCII Decoder + EEPROM Learning
  + ESP8266 WiFi Dashboard Link

  Hardware:
  - Arduino Mega (ATmega2560 — 4096 bytes EEPROM)
  - MAX485 module (RS485 bus to the WINDCON controller)
      DE/RE -> Mega pin 3
      DI    -> TX1 (pin 18)
      RO    -> RX1 (pin 19)
  - ESP8266 (NodeMCU / Wemos D1 mini / bare ESP-01, any of them)
      Mega TX2 (pin 16) -> ESP RX   *** THROUGH A LEVEL SHIFTER OR A SIMPLE
                                          VOLTAGE DIVIDER (e.g. 1k/2k) ***
                                          Mega is 5V logic, ESP8266 is 3.3V
                                          logic and its RX pin is NOT 5V
                                          tolerant on most boards.
      Mega RX2 (pin 17) <- ESP TX   (3.3V into a 5V input is read as HIGH
                                      fine, no shifting needed this way)
      ESP GND            -> Mega GND (common ground, required)
      ESP VCC             -> its own 3.3V supply (don't power an ESP-01 off
                              the Mega's 3.3V pin under WiFi TX load — use a
                              proper 3.3V regulator good for 400+mA)

  --------------------------------------------------------------------------
  WHAT THIS ADDS ON TOP OF THE PLAIN DECODER + LEARNING VERSION
  --------------------------------------------------------------------------
  Everything from the previous version is unchanged: live Modbus ASCII
  decode over RS485, LRC validation, function 03/04/06/10 decoding, and the
  EEPROM "learning" table that remembers every register address ever seen
  (last value, min/max, seen-count) across resets.

  New in this version — a second serial link (Serial2, the Mega's TX2/RX2
  pins) to an ESP8266 running the companion dashboard sketch
  (esp8266_windcon_dashboard.ino). Three kinds of one-line JSON messages
  go out over that link:

    {"t":"reg", ...}   one per decoded register (from a Read Response,
                        Write Single Register, or Write Multiple Registers)
    {"t":"raw", ...}   one per full Modbus ASCII frame, raw hex bytes,
                        tagged rx (sniffed off the bus) or tx (sent by us)
    {"t":"pong",...}   reply to the ESP's periodic link-health ping

  And the ESP can send commands back down the same link:

    {"cmd":"ping","nonce":N}        -> Mega replies with the pong above
    {"cmd":"exec","text":"LIST"}    -> Mega runs the given command exactly
                                        as if it were typed into the Serial
                                        Monitor (HEX:, ASCII:, LIST, SAVE,
                                        CLEAR CONFIRM, ...)

  This lets the ESP8266 dashboard show the raw hex stream, a live decoded
  register table, and a command box, all without the Mega needing to know
  anything about WiFi, HTTP, or JSON parsing beyond what's below.

  Everything you type into the Arduino Serial Monitor (USB) still works
  exactly as before — the ESP link is purely additive.

  Serial Monitor / ESP commands (unchanged):
    HEX:01 02 03 AA BB      - send raw bytes as-is
    ASCII:01 03 10 00 00 0A - build+send a proper Modbus ASCII read request
    LIST                    - print every learned register
    SAVE                    - force-save learned stats to EEPROM
    CLEAR / CLEAR CONFIRM   - wipe the learned table
*/

#include <EEPROM.h>

#define RS485 Serial1
#define ESP_SERIAL Serial2

// ---- DE/RE control pin ---------------------------------------------------
const uint8_t DE_RE_PIN = 3;

// Controller baud rate — adjust if yours differs.
const unsigned long RS485_BAUD = 115200;

// Link to the ESP8266 — must match Serial.begin() in the ESP sketch.
const unsigned long ESP_BAUD = 115200;

// ---------------------------------------------------------------------------
// WINDCON static register map (from WINDCON_Protocol_Map, 39 known regs)
// ---------------------------------------------------------------------------
struct RegInfo {
  uint16_t addr;
  char     name[20];
  char     unit[6];
  uint8_t  isSigned;   // 0 = u16, 1 = i16
  float    scale;      // raw * scale = engineering value
};

const RegInfo WINDCON_REG_MAP[] PROGMEM = {
  {0x0000, "ParamSelector",     "",    0, 1.0},
  {0x1000, "CompatStatus",      "",    0, 1.0},
  {0x1004, "TableReady",        "",    0, 1.0},
  {0x1005, "CurrentBase",       "A",   0, 0.1},
  {0x1006, "SpeedBase",         "RPM", 0, 1.0},
  {0x1007, "WorkMode",          "",    0, 1.0},
  {0x1008, "RunMode",           "",    0, 1.0},
  {0x1009, "SpeedFdbCompat",    "RPM", 1, 1.0},
  {0x100A, "CurrentFdbCompat",  "A",   1, 0.1},
  {0x100B, "SpeedRefCompat",    "RPM", 1, 1.0},
  {0x100C, "CurrentRefCompat",  "A",   1, 0.1},
  {0x100D, "BusVoltage_dV",     "V",   0, 0.1},
  {0x100E, "MotorTemp_C",       "C",   0, 1.0},
  {0x1010, "StatusWordCompat",  "",    0, 1.0},
  {0x1011, "FaultOrOnline",     "",    0, 1.0},
  {0x1013, "FaultCode1",        "",    0, 1.0},
  {0x1014, "FaultCode2",        "",    0, 1.0},
  {0x1015, "DriverTemp_C",      "C",   0, 1.0},
  {0x1016, "RunStateBits",      "",    0, 1.0},
  {0x1018, "TelemetryHi1",      "",    0, 1.0},
  {0x1019, "TelemetryLo1",      "",    0, 1.0},
  {0x101A, "TelemetryHi2",      "",    0, 1.0},
  {0x101B, "TelemetryLo2",      "",    0, 1.0},
  {0x101C, "FaultActive",       "",    0, 1.0},
  {0x101D, "FaultCode",         "",    0, 1.0},
  {0x11DE, "Controlword",       "",    0, 1.0},
  {0x11DF, "Statusword",        "",    0, 1.0},
  {0x11E6, "TargetVelocity",    "RPM", 1, 1.0},
  {0x11EC, "VelocityActual",    "RPM", 1, 1.0},
  {0x11F0, "TargetPosition",    "cnt", 1, 1.0},
  {0x1256, "PositionActual",    "cnt", 1, 1.0},
  {0x129E, "SpeedFeedback",     "RPM", 0, 1.0},
  {0x129F, "CurrentFeedback",   "A",   0, 0.1},
  {0x12B0, "SpeedReference",    "RPM", 0, 1.0},
  {0x12B1, "CurrentReference",  "A",   0, 0.1},
  {0x2002, "MotorTemp",         "C",   0, 1.0},
  {0x2003, "BusVoltage",        "V",   0, 0.1},
  {0x22A2, "DriverTemp",        "C",   0, 1.0},
  {0x603F, "ErrorCode",         "",    0, 1.0},
};
const uint8_t WINDCON_REG_MAP_COUNT = sizeof(WINDCON_REG_MAP) / sizeof(WINDCON_REG_MAP[0]);

bool findReg(uint16_t addr, RegInfo &out) {
  RegInfo r;
  for (uint8_t i = 0; i < WINDCON_REG_MAP_COUNT; i++) {
    memcpy_P(&r, &WINDCON_REG_MAP[i], sizeof(RegInfo));
    if (r.addr == addr) {
      out = r;
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// Learned register table (RAM, mirrored to EEPROM)
// ---------------------------------------------------------------------------
struct LearnedReg {
  uint16_t addr;
  uint16_t lastRaw;
  int16_t  minRaw;
  int16_t  maxRaw;
  uint16_t seenCount;
};
// sizeof(LearnedReg) == 10 bytes on AVR (no padding needed).

const uint16_t MAX_LEARNED_REGS = 200;      // 200 * 10B = 2000B, well under the Mega's 4096B EEPROM
LearnedReg learnedRegs[MAX_LEARNED_REGS];
uint16_t learnedCount = 0;

struct EepromHeader {
  uint16_t magic;
  uint8_t  version;
  uint8_t  count;
  uint16_t reserved1;
  uint16_t reserved2;
};
// sizeof(EepromHeader) == 8 bytes.

const uint16_t EEPROM_MAGIC   = 0x574C; // 'WL' - WINDCON Learn
const uint8_t  EEPROM_VERSION = 1;
const int EEPROM_HEADER_ADDR  = 0;
const int EEPROM_ENTRIES_ADDR = 8;

void saveHeaderToEeprom() {
  EepromHeader hdr;
  hdr.magic     = EEPROM_MAGIC;
  hdr.version   = EEPROM_VERSION;
  hdr.count     = (uint8_t)learnedCount;
  hdr.reserved1 = 0;
  hdr.reserved2 = 0;
  EEPROM.put(EEPROM_HEADER_ADDR, hdr); // put() only rewrites bytes that changed
}

void saveEntryToEeprom(uint16_t index) {
  EEPROM.put(EEPROM_ENTRIES_ADDR + index * (int)sizeof(LearnedReg), learnedRegs[index]);
}

void saveAllToEeprom() {
  saveHeaderToEeprom();
  for (uint16_t i = 0; i < learnedCount; i++) saveEntryToEeprom(i);
  Serial.print(F("EEPROM: saved "));
  Serial.print(learnedCount);
  Serial.println(F(" learned register(s)."));
}

void loadLearnedFromEeprom() {
  EepromHeader hdr;
  EEPROM.get(EEPROM_HEADER_ADDR, hdr);

  if (hdr.magic != EEPROM_MAGIC || hdr.version != EEPROM_VERSION || hdr.count > MAX_LEARNED_REGS) {
    learnedCount = 0;
    saveHeaderToEeprom();
    Serial.println(F("EEPROM: no valid learned table found - starting fresh."));
    return;
  }

  learnedCount = hdr.count;
  for (uint16_t i = 0; i < learnedCount; i++) {
    EEPROM.get(EEPROM_ENTRIES_ADDR + i * (int)sizeof(LearnedReg), learnedRegs[i]);
  }
  Serial.print(F("EEPROM: loaded "));
  Serial.print(learnedCount);
  Serial.println(F(" previously learned register(s)."));
}

int16_t findLearnedIndex(uint16_t addr) {
  for (uint16_t i = 0; i < learnedCount; i++) {
    if (learnedRegs[i].addr == addr) return (int16_t)i;
  }
  return -1;
}

// Record an observed (address, raw value) pair. Cheap RAM update for
// addresses already known; a rare, one-time EEPROM write the first time a
// new address is discovered.
void learnRegister(uint16_t addr, uint16_t raw) {
  int16_t idx = findLearnedIndex(addr);
  int16_t signedVal = (int16_t)raw;

  if (idx >= 0) {
    learnedRegs[idx].lastRaw = raw;
    if (signedVal < learnedRegs[idx].minRaw) learnedRegs[idx].minRaw = signedVal;
    if (signedVal > learnedRegs[idx].maxRaw) learnedRegs[idx].maxRaw = signedVal;
    if (learnedRegs[idx].seenCount < 0xFFFF) learnedRegs[idx].seenCount++;
    return; // RAM only - no EEPROM write
  }

  if (learnedCount >= MAX_LEARNED_REGS) {
    static bool warnedFull = false;
    if (!warnedFull) {
      Serial.println(F("Learned table full (MAX_LEARNED_REGS reached) - new addresses won't be tracked."));
      warnedFull = true;
    }
    return;
  }

  LearnedReg r;
  r.addr      = addr;
  r.lastRaw   = raw;
  r.minRaw    = signedVal;
  r.maxRaw    = signedVal;
  r.seenCount = 1;
  learnedRegs[learnedCount] = r;

  Serial.print(F("Learned NEW register 0x"));
  Serial.println(addr, HEX);

  saveEntryToEeprom(learnedCount); // persist this one entry now
  learnedCount++;
  saveHeaderToEeprom();            // update the count so it's found on reboot
}

void printLearnedTable() {
  Serial.println();
  Serial.print(F("=== Learned registers ("));
  Serial.print(learnedCount);
  Serial.println(F(") ==="));

  for (uint16_t i = 0; i < learnedCount; i++) {
    LearnedReg r = learnedRegs[i];
    RegInfo info;
    bool known = findReg(r.addr, info);

    Serial.print(F("0x"));
    Serial.print(r.addr, HEX);
    Serial.print(F("  last=0x"));
    printHexByte((byte)(r.lastRaw >> 8));
    printHexByte((byte)(r.lastRaw & 0xFF));
    Serial.print(F("  min="));
    Serial.print(r.minRaw);
    Serial.print(F("  max="));
    Serial.print(r.maxRaw);
    Serial.print(F("  seen="));
    Serial.print(r.seenCount);

    if (known) {
      Serial.print(F("  -> "));
      Serial.print(info.name);
      Serial.print(F(" = "));
      float scaled = (info.isSigned ? (float)(int16_t)r.lastRaw : (float)r.lastRaw) * info.scale;
      Serial.print(scaled, (info.scale < 1.0f ? 1 : 0));
      if (strlen(info.unit) > 0) {
        Serial.print(' ');
        Serial.print(info.unit);
      }
    } else {
      Serial.print(F("  -> not in static map ("));
      if (r.minRaw >= 0 && r.maxRaw <= 1) {
        Serial.print(F("looks like a boolean flag"));
      } else if (r.minRaw < 0) {
        Serial.print(F("looks signed"));
      } else {
        Serial.print(F("looks unsigned"));
      }
      Serial.print(')');
    }
    Serial.println();
  }
  Serial.println();
}

// ---------------------------------------------------------------------------
// Tracks the most recent Read Holding/Input Registers REQUEST seen on the
// bus, so the following RESPONSE can be labelled with real addresses.
// ---------------------------------------------------------------------------
uint16_t lastReadStart = 0;
uint16_t lastReadQty   = 0;
bool     haveLastRead  = false;

// ---------------------------------------------------------------------------
// ASCII frame receive state
// ---------------------------------------------------------------------------
char asciiBuf[520];
uint16_t asciiLen = 0;
bool inAsciiFrame = false;
unsigned long lastAsciiByteTime = 0;
const unsigned long ASCII_FRAME_TIMEOUT_MS = 200;

String serialInput = "";

// ---------------------------------------------------------------------------
// ESP8266 link state
// ---------------------------------------------------------------------------
uint32_t g_seq = 0;               // sequence number stamped on every message to the ESP
String   espLineBuffer;


// ------------------------------------------------------------
// RS485 transmit
// ------------------------------------------------------------
void rs485SendBytes(const byte *data, size_t len) {
  digitalWrite(DE_RE_PIN, HIGH);
  delayMicroseconds(25);
  RS485.write(data, len);
  RS485.flush();
  delayMicroseconds(100);
  digitalWrite(DE_RE_PIN, LOW);
}


// ------------------------------------------------------------
// Small helpers
// ------------------------------------------------------------
void printHexByte(byte b) {
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
}

bool isHexChar(char c) {
  return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
}

uint8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0;
}

String bytesToHexString(const uint8_t *data, uint16_t len) {
  String s;
  s.reserve(len * 3);
  char buf[4];
  for (uint16_t i = 0; i < len; i++) {
    sprintf(buf, "%02X ", data[i]);
    s += buf;
  }
  s.trim();
  return s;
}


// ------------------------------------------------------------
// Parse HEX text into bytes (used by HEX: / ASCII: serial commands)
// ------------------------------------------------------------
int parseHexBytes(String hexText, byte *out, int maxLen) {
  hexText.trim();
  hexText.replace(" ", "");
  hexText.replace(",", "");
  hexText.replace(":", "");
  hexText.replace("0x", "");
  hexText.replace("0X", "");

  if (hexText.length() == 0) return 0;
  if (hexText.length() % 2 != 0) return -1;

  int byteCount = hexText.length() / 2;
  if (byteCount > maxLen) return -1;

  for (int i = 0; i < byteCount; i++) {
    char c1 = hexText[i * 2];
    char c2 = hexText[i * 2 + 1];
    if (!isHexChar(c1) || !isHexChar(c2)) return -1;
    out[i] = (hexNibble(c1) << 4) | hexNibble(c2);
  }
  return byteCount;
}


// ------------------------------------------------------------
// ESP8266 link: outbound JSON senders
// ------------------------------------------------------------
void sendRegJson(long addr, uint16_t idx, uint16_t raw, bool haveAddr, bool mapped, const RegInfo &info) {
  g_seq++;
  String j = "{\"t\":\"reg\",\"seq\":" + String(g_seq);
  j += ",\"addr\":" + String(haveAddr ? addr : -1L);
  j += ",\"idx\":" + String(idx);
  j += ",\"raw\":" + String(raw);
  j += ",\"i16\":" + String((int16_t)raw);
  j += ",\"mapped\":" + String(mapped ? 1 : 0);
  if (mapped) {
    j += ",\"name\":\"" + String(info.name) + "\"";
    j += ",\"unit\":\"" + String(info.unit) + "\"";
    float scaled = (info.isSigned ? (float)(int16_t)raw : (float)raw) * info.scale;
    j += ",\"val\":" + String(scaled, 3);
  }
  j += "}";
  ESP_SERIAL.println(j);
}

void sendRawLineToEsp(const char *dir, const String &hex, bool lrcOk) {
  g_seq++;
  String j = "{\"t\":\"raw\",\"seq\":" + String(g_seq);
  j += ",\"dir\":\"" + String(dir) + "\"";
  j += ",\"lrc\":" + String(lrcOk ? 1 : 0);
  j += ",\"hex\":\"" + hex + "\"";
  j += "}";
  ESP_SERIAL.println(j);
}


// ------------------------------------------------------------
// ESP8266 link: inbound command parsing (manual field extraction,
// same lightweight approach the dashboard sketch uses)
// ------------------------------------------------------------
long extractLongField(const String &json, const char *key, long defaultVal = -1) {
  String pattern = String("\"") + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return defaultVal;
  int start = idx + pattern.length();
  int end = start;
  while (end < (int)json.length() && (isDigit(json[end]) || json[end] == '-')) end++;
  if (end == start) return defaultVal;
  return json.substring(start, end).toInt();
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

void handleEspLine(String line) {
  line.trim();
  if (!line.startsWith("{")) return;

  if (line.indexOf("\"ping\"") != -1) {
    long nonce = extractLongField(line, "nonce", 0);
    ESP_SERIAL.print(F("{\"t\":\"pong\",\"nonce\":"));
    ESP_SERIAL.print(nonce);
    ESP_SERIAL.println(F("}"));
    return;
  }

  if (line.indexOf("\"exec\"") != -1) {
    String text = extractStrField(line, "text");
    if (text.length() > 0) {
      Serial.print(F("[from ESP] "));
      Serial.println(text);
      processCommand(text);
    }
    return;
  }
}

void pollEspSerial() {
  while (ESP_SERIAL.available()) {
    char c = (char)ESP_SERIAL.read();
    if (c == '\n') {
      handleEspLine(espLineBuffer);
      espLineBuffer = "";
    } else if (c != '\r' && espLineBuffer.length() < 200) {
      espLineBuffer += c;
    }
  }
}


// ------------------------------------------------------------
// Print one decoded register value: raw hex / u16 / i16, plus the
// friendly name+scaled value when we know the real address. Also
// forwards the same info to the ESP8266 as a {"t":"reg",...} line.
// ------------------------------------------------------------
void printRegisterValue(uint16_t addr, uint16_t idx, uint16_t raw, bool addrUnknown) {
  RegInfo r;
  bool found = !addrUnknown && findReg(addr, r);

  Serial.print(F("  ["));
  Serial.print(idx);
  Serial.print(F("] "));

  if (addrUnknown) {
    Serial.print(F("reg#"));
    Serial.print(idx);
  } else {
    Serial.print(F("0x"));
    Serial.print(addr, HEX);
  }

  Serial.print(F(" raw=0x"));
  printHexByte((byte)(raw >> 8));
  printHexByte((byte)(raw & 0xFF));

  int16_t signedVal = (int16_t)raw;
  Serial.print(F("  u16="));
  Serial.print(raw);
  Serial.print(F("  i16="));
  Serial.print(signedVal);

  if (found) {
    Serial.print(F("  -> "));
    Serial.print(r.name);
    Serial.print(F(" = "));
    float scaled = (r.isSigned ? (float)signedVal : (float)raw) * r.scale;
    Serial.print(scaled, (r.scale < 1.0f ? 1 : 0));
    if (strlen(r.unit) > 0) {
      Serial.print(' ');
      Serial.print(r.unit);
    }
  }
  Serial.println();

  sendRegJson(addr, idx, raw, !addrUnknown, found, r);

  // Only learn addresses we're actually sure about.
  if (!addrUnknown) {
    learnRegister(addr, raw);
  }
}


// ------------------------------------------------------------
// Decode one complete, ':'-delimited Modbus ASCII frame.
// ------------------------------------------------------------
void decodeAsciiFrame(char *hexChars, uint16_t len) {
  if (len < 4 || (len % 2) != 0) {
    Serial.print(F("RX malformed ASCII frame ("));
    Serial.print(len);
    Serial.println(F(" hex chars) - discarded"));
    return;
  }

  uint16_t byteLen = len / 2;
  static uint8_t bytes[260];
  if (byteLen > sizeof(bytes)) {
    Serial.println(F("RX ASCII frame too large - discarded"));
    return;
  }

  for (uint16_t i = 0; i < byteLen; i++) {
    bytes[i] = (hexNibble(hexChars[i * 2]) << 4) | hexNibble(hexChars[i * 2 + 1]);
  }

  uint8_t receivedLRC = bytes[byteLen - 1];
  uint8_t sum = 0;
  for (uint16_t i = 0; i < byteLen - 1; i++) sum += bytes[i];
  uint8_t calcLRC = (uint8_t)(0x100 - sum);

  // Forward the raw frame to the ESP8266 dashboard regardless of whether
  // it decodes cleanly below — the raw stream view wants to see everything.
  sendRawLineToEsp("rx", bytesToHexString(bytes, byteLen), calcLRC == receivedLRC);

  Serial.println();
  Serial.print(F("---- RX Modbus ASCII frame ("));
  Serial.print(byteLen);
  Serial.println(F(" bytes) ----"));

  Serial.print(F("Raw: "));
  for (uint16_t i = 0; i < byteLen; i++) {
    printHexByte(bytes[i]);
    Serial.print(' ');
  }
  Serial.println();

  if (calcLRC != receivedLRC) {
    Serial.print(F("LRC check FAILED (calc 0x"));
    printHexByte(calcLRC);
    Serial.print(F(", frame said 0x"));
    printHexByte(receivedLRC);
    Serial.println(')');
    return;
  }
  Serial.println(F("LRC OK"));

  if (byteLen < 3) {
    Serial.println(F("Frame too short to decode further"));
    return;
  }

  uint8_t slaveAddr = bytes[0];
  uint8_t func = bytes[1];
  uint16_t dataLen = byteLen - 3;

  Serial.print(F("Slave: "));
  Serial.print(slaveAddr);
  Serial.print(F("   Function: 0x"));
  printHexByte(func);
  Serial.println();

  if (func & 0x80) {
    uint8_t origFunc = func & 0x7F;
    uint8_t excCode = (dataLen >= 1) ? bytes[2] : 0;
    Serial.print(F("EXCEPTION response to function 0x"));
    printHexByte(origFunc);
    Serial.print(F(", exception code "));
    Serial.println(excCode);
    return;
  }

  if (func == 0x03 || func == 0x04) {
    if (dataLen == 4) {
      uint16_t startAddr = ((uint16_t)bytes[2] << 8) | bytes[3];
      uint16_t qty       = ((uint16_t)bytes[4] << 8) | bytes[5];
      Serial.print(F("READ REQUEST: start=0x"));
      Serial.print(startAddr, HEX);
      Serial.print(F("  qty="));
      Serial.println(qty);

      lastReadStart = startAddr;
      lastReadQty   = qty;
      haveLastRead  = true;
    } else if (dataLen >= 1) {
      uint8_t byteCount = bytes[2];
      if (byteCount != dataLen - 1) {
        Serial.println(F("READ RESPONSE: byte count mismatch"));
        return;
      }
      uint16_t numRegs = byteCount / 2;
      Serial.print(F("READ RESPONSE: "));
      Serial.print(numRegs);
      Serial.println(F(" register(s)"));

      bool haveBase = (haveLastRead && lastReadQty == numRegs);

      for (uint16_t i = 0; i < numRegs; i++) {
        uint16_t raw = ((uint16_t)bytes[3 + i * 2] << 8) | bytes[3 + i * 2 + 1];
        uint16_t addr = haveBase ? (uint16_t)(lastReadStart + i) : 0;
        printRegisterValue(addr, i, raw, !haveBase);
      }

      if (!haveBase) {
        Serial.println(F("  (start address unknown - no matching READ REQUEST captured yet.)"));
      }
    }
  }

  else if (func == 0x06 && dataLen == 4) {
    uint16_t regAddr = ((uint16_t)bytes[2] << 8) | bytes[3];
    uint16_t val      = ((uint16_t)bytes[4] << 8) | bytes[5];
    Serial.println(F("WRITE SINGLE REGISTER:"));
    printRegisterValue(regAddr, 0, val, false);
  }

  else if (func == 0x10) {
    if (dataLen == 6) {
      uint16_t startAddr = ((uint16_t)bytes[2] << 8) | bytes[3];
      uint16_t qty       = ((uint16_t)bytes[4] << 8) | bytes[5];
      Serial.print(F("WRITE MULTIPLE RESPONSE: start=0x"));
      Serial.print(startAddr, HEX);
      Serial.print(F("  qty="));
      Serial.println(qty);
    } else if (dataLen >= 5) {
      uint16_t startAddr = ((uint16_t)bytes[2] << 8) | bytes[3];
      uint16_t qty       = ((uint16_t)bytes[4] << 8) | bytes[5];
      uint8_t byteCount  = bytes[6];
      Serial.print(F("WRITE MULTIPLE REQUEST: start=0x"));
      Serial.print(startAddr, HEX);
      Serial.print(F("  qty="));
      Serial.println(qty);

      uint16_t numRegs = byteCount / 2;
      for (uint16_t i = 0; i < numRegs && (7 + i * 2 + 1) < byteLen - 1; i++) {
        uint16_t raw = ((uint16_t)bytes[7 + i * 2] << 8) | bytes[7 + i * 2 + 1];
        printRegisterValue((uint16_t)(startAddr + i), i, raw, false);
      }
    }
  }

  else {
    Serial.println(F("(Function code not decoded here - raw bytes above are still valid.)"));
  }
}


// ------------------------------------------------------------
// Serial Monitor / ESP command handling
// ------------------------------------------------------------
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper.startsWith("HEX:")) {
    String hexPart = cmd.substring(4);
    byte txData[128];
    int txLen = parseHexBytes(hexPart, txData, 128);

    if (txLen > 0) {
      rs485SendBytes(txData, txLen);
      Serial.print(F("TX "));
      Serial.print(txLen);
      Serial.print(F(" raw bytes: "));
      for (int i = 0; i < txLen; i++) { printHexByte(txData[i]); Serial.print(' '); }
      Serial.println();
      sendRawLineToEsp("tx", bytesToHexString(txData, txLen), true);
    } else if (txLen == 0) {
      Serial.println(F("No HEX bytes entered. Example: HEX:01 02 03"));
    } else {
      Serial.println(F("HEX format error. Example: HEX:01 02 03 AA BB"));
    }
  }

  else if (upper.startsWith("ASCII:")) {
    String hexPart = cmd.substring(6);
    byte payload[128];
    int payLen = parseHexBytes(hexPart, payload, 128);

    if (payLen <= 0) {
      Serial.println(F("ASCII format error. Example: ASCII:01 03 10 00 00 0A"));
    } else {
      uint8_t sum = 0;
      for (int i = 0; i < payLen; i++) sum += payload[i];
      uint8_t lrc = (uint8_t)(0x100 - sum);

      String frame = ":";
      for (int i = 0; i < payLen; i++) {
        char b[3];
        sprintf(b, "%02X", payload[i]);
        frame += b;
      }
      char lrcStr[3];
      sprintf(lrcStr, "%02X", lrc);
      frame += lrcStr;

      String wireFrame = frame + "\r\n";
      rs485SendBytes((const byte *)wireFrame.c_str(), wireFrame.length());
      Serial.print(F("TX ASCII frame: "));
      Serial.println(wireFrame);
      sendRawLineToEsp("tx", frame, true); // frame (without the leading ':' or CRLF) is already hex text
    }
  }

  else if (upper == "LIST") {
    printLearnedTable();
  }

  else if (upper == "SAVE") {
    saveAllToEeprom();
  }

  else if (upper == "CLEAR CONFIRM") {
    learnedCount = 0;
    saveHeaderToEeprom();
    Serial.println(F("Learned table cleared."));
  }

  else if (upper == "CLEAR") {
    Serial.println(F("This erases the learned register table. Type: CLEAR CONFIRM"));
  }

  else {
    String text = cmd + "\n";
    rs485SendBytes((const byte *)text.c_str(), text.length());
    Serial.print(F("TX text: "));
    Serial.println(cmd);
  }
}


// ------------------------------------------------------------
// Setup
// ------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  serialInput.reserve(200);
  espLineBuffer.reserve(200);

  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);

  RS485.begin(RS485_BAUD);
  // RS485.begin(RS485_BAUD, SERIAL_8E1);  // even parity, if needed
  // RS485.begin(RS485_BAUD, SERIAL_8O1);  // odd parity, if needed

  ESP_SERIAL.begin(ESP_BAUD);

  while (!Serial && millis() < 3000) { /* wait for USB serial monitor */ }

  Serial.println();
  Serial.println(F("WINDCON Modbus ASCII decoder + EEPROM learning + ESP8266 link ready."));
  loadLearnedFromEeprom();
  Serial.println();
  Serial.println(F("Serial commands:"));
  Serial.println(F("  HEX:01 02 03 AA BB      - send raw bytes as-is"));
  Serial.println(F("  ASCII:01 03 10 00 00 0A - build+send a proper Modbus ASCII read request"));
  Serial.println(F("  LIST                    - show every learned register"));
  Serial.println(F("  SAVE                    - force-save learned stats to EEPROM"));
  Serial.println(F("  CLEAR / CLEAR CONFIRM   - wipe the learned table"));
  Serial.println(F("(The same commands can also be sent from the ESP8266 dashboard.)"));
  Serial.println();
}


// ------------------------------------------------------------
// Loop
// ------------------------------------------------------------
void loop() {

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      processCommand(serialInput);
      serialInput = "";
    } else if (c >= 32) {
      serialInput += c;
    }
  }

  pollEspSerial();

  while (RS485.available()) {
    char c = RS485.read();
    lastAsciiByteTime = millis();

    if (c == ':') {
      inAsciiFrame = true;
      asciiLen = 0;
      continue;
    }

    if (!inAsciiFrame) continue;

    if (c == '\r') {
      decodeAsciiFrame(asciiBuf, asciiLen);
      inAsciiFrame = false;
      asciiLen = 0;
      continue;
    }

    if (c == '\n') continue;

    if (isHexChar(c)) {
      if (asciiLen < sizeof(asciiBuf) - 1) {
        asciiBuf[asciiLen++] = c;
      } else {
        Serial.println(F("RX ASCII frame too long - discarded"));
        inAsciiFrame = false;
        asciiLen = 0;
      }
    } else {
      inAsciiFrame = false;
      asciiLen = 0;
    }
  }

  if (inAsciiFrame && (millis() - lastAsciiByteTime > ASCII_FRAME_TIMEOUT_MS)) {
    inAsciiFrame = false;
    asciiLen = 0;
  }
}
