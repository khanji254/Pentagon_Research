/*
 * ============================================================================
 * NEXA ROBOTICS — ARDUINO MEGA MASTER CONTROLLER
 * DASHBOARD + LCD EDITION
 *
 * CHANGES FROM BASE master_codes.ino (minimal, additive only):
 *  [+] Serial3 (Pins 14TX/15RX) initialised at 115200 for ESP8266 link
 *  [+] Telemetry JSON packet broadcast every 100ms over Serial3
 *  [+] Command receive from ESP8266 over Serial3 (preset speeds / e-stop)
 *  [+] globalTargetDac tracked so telemetry reports actual committed DAC value
 *  [+] sampleAttachmentAnalog() — 8-sample averaged ADC read on A0
 *  [+] attachConfirmCount — 5 consecutive in-window reads required before DETECTED
 *  [+] while(!Serial) guard removed — hangs forever if no USB host connected
 *  [+] 20x4 I2C LCD (addr 0x27) — 5 telemetry pages, rotating every 2 seconds
 *  No logic changes to safety interlocks, direction, latch, or throttle.
 *
 * [FIX] DIRECTION DETECTION CORRECTED (this revision):
 *  - Selector is a 3-way switch, not two independent forward/reverse inputs.
 *  - Pin 23 = REVERSE contact (Active Low), Pin 25 = NEUTRAL contact (Active Low).
 *  - FORWARD has no dedicated sense wire — it is INFERRED when neither contact
 *    is grounded (both HIGH).
 *  - Pin 27 is NOT an input. It drives a sink-driven FORWARD indicator LED
 *    (LOW = lit) and is set from the inferred forward state.
 *  - Direction is now computed exactly once per loop() and reused everywhere
 *    (diagnostics, LCD, ESP telemetry) instead of being re-derived (incorrectly,
 *    with inverted labels) in three separate places.
 *  - Both-contacts-grounded is treated as a wiring/selector fault state
 *    (ERR (BOTH GND)). Per current agreement this is INFORMATIONAL ONLY and
 *    does NOT gate drive permit / throttle — direction has never gated the
 *    interlock in this codebase, only tiller/attachment mode does. Revisit
 *    this assumption if the selector fault should force a safe stop.
 *
 * [BUILDFIX] Arduino IDE auto-generates function prototypes and inserts them
 *  immediately after the #include block, BEFORE any of the code below it —
 *  including the `struct DirectionState` definition. That means its own
 *  auto-generated prototype for resolveDirection() referenced DirectionState
 *  before the type existed, causing:
 *      error: 'DirectionState' does not name a type
 *  Fixed by manually forward-declaring the struct + function prototype right
 *  after the includes (see below). Once a matching declaration already
 *  exists there, Arduino does not generate its own broken one. This is a
 *  build-system fix only — no behavior changed.
 *
 * [DEADMAN UPDATE] Brake input is now a deadman switch in Attachment mode:
 *  - In Tiller mode: brake input is IGNORED (drive normally).
 *  - In Attachment mode: operator must HOLD the brake lever to drive;
 *    releasing it immediately forces safe stop (DAC idle + opto-kill).
 *  LCD and telemetry reflect the deadman state.
 *
 * [LED REDESIGN] Indicator outputs reorganized (this revision):
 *  - PIN_ATTACHMENT_LED (10, active-low, sink-driven): steady reflects
 *    attachmentDetected — lit whenever an attachment is physically detected.
 *    While the deadman is engaged (Attachment mode, brake lever released)
 *    it BLINKS instead (non-blocking millis() timer, no delay() added).
 *  - PIN_TILLER_MODE_LED (A14) / PIN_ATTACH_MODE_LED (A13):
 *    confirmed active-HIGH (opposite polarity from the other LEDs in this
 *    file). Mutually exclusive mode indicators — lit for whichever of
 *    Tiller/Attachment mode is currently active. Unaffected by deadman.
 *  - PIN_KEY_SWITCH_OUT (8): back to its original function — HIGH whenever
 *    systemDrivePermitted (Tiller mode always, or Attachment mode once the
 *    attachment is detected), regardless of deadman state. Deadman visual
 *    feedback now lives on the attachment LED blink above instead. Still
 *    drives the real ignition-wake optocoupler, unchanged from the base
 *    sketch.
 *  - PIN_OPTO_KILL and the throttle clamp (clearThrottleDemand) are
 *    unaffected by this revision — both still derive from motorActive
 *    (systemDrivePermitted && !deadmanStop), same as before.
 *
 * [ATTACHMENT PRESETS] Per-attachment auto-preset speeds, EEPROM-backed
 *  (this revision):
 *  - Each of the ATTACHMENT_TABLE_COUNT known attachments has its own
 *    preset speed (0-100%, stored in EEPROM as a DAC step count) that gets
 *    applied automatically the moment that attachment is identified and
 *    Attachment mode engages — the operator connects the implement and
 *    drives with the deadman only, no throttle input needed.
 *  - Priority in driveThrottleDac(): ESP dashboard override (espPreset-
 *    DacOverride) > attachment auto-preset > manual raw-throttle mapping.
 *    The manual-throttle fallback only applies in Tiller mode, or in
 *    Attachment mode if the detected resistance doesn't match a known
 *    attachment (identifyAttachment() returned ATTACH_NONE / "UNKNOWN").
 *  - New Serial3 protocol with the ESP: {"cmd":"get_presets"} requests the
 *    current table; {"cmd":"set_preset","type":N,"pct":0-100} writes one
 *    (N is the AttachmentType value, matching ATTACHMENT_TABLE order). Both
 *    get a {"presets":[...]} reply so the ESP always displays what's
 *    actually persisted in EEPROM, not just its last local guess.
 *  - A never-configured attachment defaults to 70% of throttle max (not
 *    idle) — see the EEPROM section comment for why that's safe without a
 *    separate "is this configured" flag, and note this means an operator
 *    who connects a never-before-set-up attachment and holds the deadman
 *    will drive at 70% immediately, with no throttle input. Adjust
 *    DEFAULT_PRESET_PCT if that's not the right default for your fleet.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>

// [BUILDFIX] Forward declaration — must appear before any other code so it
// occupies the same spot Arduino's auto-prototype generator would use.
struct DirectionState;
DirectionState resolveDirection(bool reverseSwitchActive, bool neutralSwitchActive);

// [BUILDFIX] Same issue, same fix, for the attachment-identification enum:
// Arduino's auto-generated prototype for identifyAttachment() gets inserted
// here too, and needs AttachmentType to already be known. An enum with an
// explicit underlying type can be forward-declared like this even though a
// plain "enum AttachmentType;" (no type) could not.
enum AttachmentType : uint8_t;
AttachmentType identifyAttachment(float ohms, const char* &outName);

// Same fix again — this one also takes AttachmentType as a parameter.
int resolveAutoPresetDac(bool isTillerModeArg, AttachmentType type);

// ============================================================================
// --- HARDWARE CONFIGURATION & PIN MAPPINGS ---
// ============================================================================
const int PIN_ATTACHMENT_ANALOG   = A0;      // Attachment voltage divider signature line
const int PIN_THROTTLE_IN         = A1;      // Stabilized analog throttle position input
const int PIN_OPTO_KILL           = 3;       // Output driving isolated brake optocoupler (A17)
const int PIN_KEY_SWITCH_OUT      = 8;       // Output driving ignition wake optocoupler (A10)
const int PIN_LATCH_SWITCH_IN     = 2;       // Physical cruise latch toggle switch
const int PIN_BRAKE_IN            = 11;      // Input from physical brake handle lever
const int PIN_ATTACHMENT_LED      = 13;      // Attachment-DETECTED indicator LED (active-low, sink-driven).
const int PIN_TILLER_MODE_LED     = A14;     // Lit while in Tiller mode (active-HIGH)
const int PIN_ATTACH_MODE_LED     = A13;     // Lit while in Attachment mode (active-HIGH)

// 3-way direction selector: REVERSE and NEUTRAL are sensed contacts (Active Low).
const int PIN_REVERSE_SWITCH_IN   = 23;      // 3-way selector, REVERSE contact (Active Low)
const int PIN_NEUTRAL_SWITCH_IN   = 25;      // 3-way selector, NEUTRAL contact (Active Low)
const int PIN_FORWARD_LED_OUT     = 27;      // Forward indicator LED (OUTPUT, sink-driven: LOW = lit)

const uint8_t DAC_I2C_ADDRESS     = 0x60;    // Hardware base address for MCP4725
const uint8_t LCD_I2C_ADDRESS     = 0x27;    // Standard PCF8574 default address

// ============================================================================
// --- HARDWARE SAFETY PARAMETERS ---
// ============================================================================
// ---- Attachment identification (resistor-coded implement, 5V divider) ----
// Fixed 330 ohm resistor on the 5V side of the divider; the attachment's ID
// resistor sits between the ADC pin and GND (bottom of the divider) and is
// swapped in per-implement via the connector. Ported from the bench/
// calibration sketch (master_C1 standalone resistance test) that confirmed
// this burst-sample + moving-average approach reads all four values cleanly.
const float ATTACH_SUPPLY_VOLTAGE      = 5.0;
const float ATTACH_ADC_MAX_COUNTS      = 1023.0;
const float ATTACH_KNOWN_RESISTOR_OHMS = 330.0;   // fixed top resistor (5V side)
const float ATTACH_TOLERANCE_FRAC      = 0.05;    // +/-5% on every attachment's nominal value
const uint8_t ATTACH_CONFIRM_READS     = 5;       // consecutive matching reads before DETECTED (unchanged debounce depth)

const int DAC_MIN_STEP             = 655;   // ~0.8V DC controller safe idle floor clamp
const int DAC_MAX_STEP             = 3440;  // ~4.2V DC controller safe max throttle ceiling

const unsigned long DEBOUNCE_DELAY = 15;    // 15ms debounce pacing window filter

#define RUN_LIVE_HARDWARE_SYSTEM 1

// ============================================================================
// --- COMPONENT STRUCTS & INTERFACES ---
// ============================================================================
struct TestResult {
  int passed = 0;
  int failed = 0;
};

// ============================================================================
// --- VEHICLE MODE STATE ---
// Mode is now automatic: ATTACHMENT whenever an attachment is physically
// detected, TILLER otherwise. There is no manual switch anymore.
//
// Values that are OUTPUT/COMMAND state (latched cruise speed, committed DAC
// target) do NOT carry across a mode change — e.g. a speed latched while in
// Attachment mode must not still be driving the motor once you're back in
// Tiller mode. These are explicitly reset on transition below.
//
// Values that are LIVE INPUT state (latch switch position, direction
// selector) are NOT touched here at all — they're read fresh from hardware
// every loop() regardless of mode, so there's nothing to "carry" or reset;
// whatever the operator currently has the switches set to just keeps
// reading through the transition, same as it always has.
// ============================================================================
enum VehicleMode : uint8_t {
  MODE_TILLER     = 0,
  MODE_ATTACHMENT = 1
};

class MCP4725_Interface {
public:
  virtual bool begin(uint8_t address)              = 0;
  virtual void setVoltage(int voltage, bool persist) = 0;
};

class MockMCP4725 : public MCP4725_Interface {
public:
  bool     initialized = false;
  uint8_t lastAddress = 0;
  int      lastVoltage = -1;
  bool     lastPersist = false;
  bool begin(uint8_t address) override            { initialized = true; lastAddress = address; return true; }
  void setVoltage(int voltage, bool persist) override { lastVoltage = voltage; lastPersist = persist; }
};

class RealMCP4725 : public MCP4725_Interface {
private:
  Adafruit_MCP4725 _dac;
public:
  bool begin(uint8_t address) override        { return _dac.begin(address); }
  void setVoltage(int voltage, bool persist) override { _dac.setVoltage(voltage, persist); }
};

// ============================================================================
// --- GLOBAL INSTANCES ---
// ============================================================================
RealMCP4725        liveDac;
LiquidCrystal_I2C  lcd(LCD_I2C_ADDRESS, 20, 4);

int  runtimeLatchedValue  = DAC_MIN_STEP;
bool runtimeIsLatched     = false;

int  globalTargetDac      = DAC_MIN_STEP;

int  espPresetDacOverride = 0;
bool espEStopActive       = false;

String serial3Buffer = "";

const uint8_t        LCD_PAGE_COUNT  = 5;
const unsigned long  LCD_PAGE_PERIOD = 2000;
uint8_t  lcdCurrentPage      = 0;
bool     lcdNeedsFullRedraw   = true;

// ============================================================================
// --- CORE SYSTEM LOGIC SUBROUTINES ---
// ============================================================================

// Resets only the per-mode OUTPUT state. Called once, exactly on the loop
// iteration where the mode actually changes.
void resetPerModeOutputState(MCP4725_Interface &dac) {
  runtimeIsLatched     = false;
  runtimeLatchedValue  = DAC_MIN_STEP;
  espPresetDacOverride = 0;
  globalTargetDac      = DAC_MIN_STEP;
  dac.setVoltage(DAC_MIN_STEP, false);   // force idle immediately, don't wait for the next scheduler tick
}

int sampleAttachmentAnalog() {
  const uint8_t N = 8;
  long sum = 0;
  for (uint8_t i = 0; i < N; i++) {
    sum += analogRead(PIN_ATTACHMENT_ANALOG);
    delayMicroseconds(50);
  }
  return sum / N;
}

// ---- Rolling moving-average filter on the burst-averaged ADC reading ----
// Same filter as the bench/calibration sketch - smooths out noise before
// converting to resistance, which matters most for the closely-spaced low
// values (330 / 680 ohm) where a few counts of jitter can otherwise nudge
// a reading across a tolerance boundary.
const uint8_t ATTACH_FILTER_WINDOW = 20;
int  attachFilterBuffer[ATTACH_FILTER_WINDOW];
uint8_t attachFilterIdx        = 0;
bool    attachFilterFilled     = false;
long    attachFilterRunningSum = 0;

float pushAttachmentFilter(int newSample) {
  if (attachFilterFilled) {
    attachFilterRunningSum -= attachFilterBuffer[attachFilterIdx];
  }
  attachFilterBuffer[attachFilterIdx] = newSample;
  attachFilterRunningSum += newSample;

  attachFilterIdx = (attachFilterIdx + 1) % ATTACH_FILTER_WINDOW;
  if (attachFilterIdx == 0) attachFilterFilled = true;

  uint8_t count = attachFilterFilled ? ATTACH_FILTER_WINDOW : attachFilterIdx;
  if (count == 0) count = 1;
  return (float)attachFilterRunningSum / count;
}

// ---- ADC counts -> resistance (ohms) ----
// 5V -> [ATTACH_KNOWN_RESISTOR_OHMS, fixed] -> ADC pin -> [attachment ID
// resistor, variable] -> GND. Returns -1.0 for an open circuit or a short
// to the rail (no attachment plugged in, or a wiring fault).
float adcToAttachmentResistance(float adcCounts) {
  if (adcCounts <= 0.5 || adcCounts >= (ATTACH_ADC_MAX_COUNTS - 0.5)) {
    return -1.0;
  }
  float vAdc = (adcCounts / ATTACH_ADC_MAX_COUNTS) * ATTACH_SUPPLY_VOLTAGE;
  return ATTACH_KNOWN_RESISTOR_OHMS * vAdc / (ATTACH_SUPPLY_VOLTAGE - vAdc);
}

// ---- Known attachments, identified by their ID resistor value ----
enum AttachmentType : uint8_t {
  ATTACH_NONE = 0,
  ATTACH_CHAFF_CUTTER,
  ATTACH_THRESHER,
  ATTACH_MILLING,
  ATTACH_PLOUGHING
};

struct AttachmentSpec {
  AttachmentType type;
  const char*    name;
  float          nominalOhms;
};

const AttachmentSpec ATTACHMENT_TABLE[] = {
  { ATTACH_CHAFF_CUTTER, "CHAFF CUTTER", 1000.0 },
  { ATTACH_THRESHER,     "THRESHER",     4700.0 },
  { ATTACH_MILLING,      "MILLING",       680.0 },
  { ATTACH_PLOUGHING,    "PLOUGHING",     330.0 },
};
const uint8_t ATTACHMENT_TABLE_COUNT = sizeof(ATTACHMENT_TABLE) / sizeof(ATTACHMENT_TABLE[0]);

// Matches a resistance reading against the table within +/-5% of each
// nominal value. outName is set to the matched attachment's name, "OPEN"
// if nothing is plugged in (open circuit), or "UNKNOWN" if a resistance is
// present but doesn't fall within tolerance of any known attachment.
AttachmentType identifyAttachment(float ohms, const char* &outName) {
  if (ohms < 0) {
    outName = "OPEN";
    return ATTACH_NONE;
  }
  for (uint8_t i = 0; i < ATTACHMENT_TABLE_COUNT; i++) {
    float nominal = ATTACHMENT_TABLE[i].nominalOhms;
    float tol     = nominal * ATTACH_TOLERANCE_FRAC;
    if (ohms >= (nominal - tol) && ohms <= (nominal + tol)) {
      outName = ATTACHMENT_TABLE[i].name;
      return ATTACHMENT_TABLE[i].type;
    }
  }
  outName = "UNKNOWN";
  return ATTACH_NONE;
}

// ============================================================================
// --- ATTACHMENT PRESET SPEEDS (EEPROM-backed) ---
// One preset DAC value per known attachment (ATTACHMENT_TABLE_COUNT of
// them), indexed by (AttachmentType - 1) since ATTACH_NONE has no preset.
// Stored as raw `int` DAC steps in EEPROM, but the ESP/dashboard sets and
// reads them as a 0-100% speed — Mega does the pct<->DAC conversion.
//
// A freshly-erased AVR EEPROM reads back as 0xFF per byte, which decodes as
// -1 for a signed int. That's already outside [DAC_MIN_STEP, DAC_MAX_STEP],
// so no separate "has this ever been configured" flag is needed: any
// out-of-range read on boot is just treated as unconfigured, defaulted to
// DEFAULT_PRESET_PCT (70% of throttle max), and written back so subsequent
// boots read a valid value directly.
// ============================================================================
const int EEPROM_PRESET_BASE_ADDR = 0;
const int DEFAULT_PRESET_PCT      = 70;   // unconfigured attachments default to 70% of throttle max, not idle

int attachmentPresetDac[ATTACHMENT_TABLE_COUNT];

void loadAttachmentPresetsFromEEPROM() {
  int defaultDac = map(DEFAULT_PRESET_PCT, 0, 100, DAC_MIN_STEP, DAC_MAX_STEP);
  for (uint8_t i = 0; i < ATTACHMENT_TABLE_COUNT; i++) {
    int val;
    EEPROM.get(EEPROM_PRESET_BASE_ADDR + i * (int)sizeof(int), val);
    if (val < DAC_MIN_STEP || val > DAC_MAX_STEP) {
      val = defaultDac; // unconfigured/corrupt -> default to 70% of throttle max, persist it
      EEPROM.put(EEPROM_PRESET_BASE_ADDR + i * (int)sizeof(int), val);
    }
    attachmentPresetDac[i] = val;
  }
}

void saveAttachmentPresetToEEPROM(uint8_t tableIndex, int dacValue) {
  if (tableIndex >= ATTACHMENT_TABLE_COUNT) return;
  dacValue = constrain(dacValue, DAC_MIN_STEP, DAC_MAX_STEP);
  attachmentPresetDac[tableIndex] = dacValue;
  EEPROM.put(EEPROM_PRESET_BASE_ADDR + tableIndex * (int)sizeof(int), dacValue);
}

// Returns the stored preset DAC value for the currently-identified
// attachment while in Attachment mode, or 0 ("not applicable") in Tiller
// mode or when the candidate type isn't one of the known attachments —
// callers fall through to manual throttle in that case.
int resolveAutoPresetDac(bool isTillerModeArg, AttachmentType type) {
  if (isTillerModeArg || type == ATTACH_NONE) return 0;
  int idx = (int)type - 1;
  if (idx < 0 || idx >= ATTACHMENT_TABLE_COUNT) return 0; // defensive
  return attachmentPresetDac[idx];
}

int mapThrottleToDac(int raw) {
  int dacOutput = map(raw, 170, 860, DAC_MIN_STEP, DAC_MAX_STEP);
  if (dacOutput < DAC_MIN_STEP) dacOutput = DAC_MIN_STEP;
  if (dacOutput > DAC_MAX_STEP) dacOutput = DAC_MAX_STEP;
  return dacOutput;
}

void applyLatch(bool latchActive, int currentDac, int &latchedDacValue, bool &isLatched, int &throttleOutDac) {
  if (latchActive) {
    if (!isLatched) { latchedDacValue = currentDac; isLatched = true; }
    throttleOutDac = latchedDacValue;
  } else {
    isLatched      = false;
    throttleOutDac = currentDac;
  }
}

void driveThrottleDac(MCP4725_Interface &dac, int rawThrottle, bool latchActive,
                      int &latchedDacValue, bool &isLatched, bool clearThrottleDemand,
                      int autoPresetDac) {
  if (clearThrottleDemand || espEStopActive) {
    dac.setVoltage(DAC_MIN_STEP, false);
    globalTargetDac = DAC_MIN_STEP;
    return;
  }

  // Priority: an explicit ESP/dashboard override wins (manual control /
  // testing); otherwise, if Attachment mode has identified a known
  // implement, drive its stored preset automatically — this is what lets
  // the operator just connect the attachment and run the deadman, with no
  // throttle input needed; otherwise (Tiller mode, or an unrecognized
  // attachment) fall back to the raw throttle lever/pedal as before.
  int currentDac;
  if (espPresetDacOverride > 0) {
    currentDac = espPresetDacOverride;
  } else if (autoPresetDac > 0) {
    currentDac = autoPresetDac;
  } else {
    currentDac = mapThrottleToDac(rawThrottle);
  }

  int throttleOutDac = 0;
  applyLatch(latchActive, currentDac, latchedDacValue, isLatched, throttleOutDac);
  dac.setVoltage(throttleOutDac, false);
  globalTargetDac = throttleOutDac;
}

// ============================================================================
// --- DIRECTION DETERMINATION ---
// ============================================================================
struct DirectionState {
  String dirStr;
  bool   forwardActive;
  bool   reverseSwitchActive;
  bool   neutralSwitchActive;
  bool   fault;
};

DirectionState resolveDirection(bool reverseSwitchActive, bool neutralSwitchActive) {
  DirectionState d;
  d.reverseSwitchActive = reverseSwitchActive;
  d.neutralSwitchActive = neutralSwitchActive;
  d.fault               = false;

  if (reverseSwitchActive && !neutralSwitchActive) {
    d.dirStr = "REVERSE";
    d.forwardActive = false;
  } else if (neutralSwitchActive && !reverseSwitchActive) {
    d.dirStr = "NEUTRAL";
    d.forwardActive = false;
  } else if (!reverseSwitchActive && !neutralSwitchActive) {
    d.dirStr = "FORWARD";
    d.forwardActive = true;
  } else {
    d.dirStr = "ERR (BOTH GND)";
    d.forwardActive = false;
    d.fault = true;
  }
  return d;
}

// ============================================================================
// --- ESP8266 COMMAND PARSER ---
// Supported: {"cmd":"estop"} | {"cmd":"clear"} | {"cmd":"preset","dac":NNNN}
//          | {"cmd":"get_presets"}
//          | {"cmd":"set_preset","type":N,"pct":0-100}  (N = AttachmentType,
//            e.g. 1=CHAFF CUTTER .. matches ATTACHMENT_TABLE order)
// ============================================================================

// Extracts an integer value for "key": from a single-line JSON string.
// Mirrors the ESP8266 dashboard's identical helper for consistency.
long extractJsonInt(const String &json, const char *key, long defaultVal) {
  String pattern = String("\"") + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return defaultVal;
  int start = idx + pattern.length();
  int end = start;
  while (end < (int)json.length() && (isDigit(json[end]) || json[end] == '-')) end++;
  if (end == start) return defaultVal;
  return json.substring(start, end).toInt();
}

// Sends the full current preset table back to the ESP as its own JSON line,
// so the dashboard can display what's actually persisted in EEPROM (not
// just whatever it last tried to set). Sent on request (get_presets) and
// after every successful set_preset, rather than folded into the fast
// 100ms telemetry stream since this data changes rarely.
void sendPresetsToEsp() {
  Serial3.print(F("{\"presets\":["));
  for (uint8_t i = 0; i < ATTACHMENT_TABLE_COUNT; i++) {
    if (i > 0) Serial3.print(F(","));
    int pct = constrain(map(attachmentPresetDac[i], DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);
    Serial3.print(F("{\"type\":"));   Serial3.print(ATTACHMENT_TABLE[i].type);
    Serial3.print(F(",\"name\":\"")); Serial3.print(ATTACHMENT_TABLE[i].name);
    Serial3.print(F("\",\"ohm\":"));  Serial3.print(ATTACHMENT_TABLE[i].nominalOhms, 0);
    Serial3.print(F(",\"pct\":"));    Serial3.print(pct);
    Serial3.print(F("}"));
  }
  Serial3.println(F("]}"));
}

void parseEspCommand(const String &line) {
  if (!line.startsWith("{") || !line.endsWith("}")) return;
  if (line.indexOf("\"cmd\"") == -1) return;

  if (line.indexOf("\"estop\"") != -1) {
    espEStopActive       = true;
    espPresetDacOverride = 0;
    runtimeIsLatched     = false;
    Serial.println(F("[ESP CMD] E-STOP ACTIVATED"));
    return;
  }

  if (line.indexOf("\"clear\"") != -1) {
    espEStopActive       = false;
    espPresetDacOverride = 0;
    Serial.println(F("[ESP CMD] CLEAR — resuming normal control"));
    return;
  }

  if (line.indexOf("\"preset\"") != -1) {
    int dacIdx = line.indexOf("\"dac\":");
    if (dacIdx != -1) {
      int val = line.substring(dacIdx + 6, line.indexOf("}", dacIdx)).toInt();
      if (val >= DAC_MIN_STEP && val <= DAC_MAX_STEP) {
        espPresetDacOverride = val;
        espEStopActive       = false;
        Serial.print(F("[ESP CMD] PRESET DAC = ")); Serial.println(val);
      }
    }
    return;
  }

  if (line.indexOf("\"get_presets\"") != -1) {
    sendPresetsToEsp();
    return;
  }

  if (line.indexOf("\"set_preset\"") != -1) {
    long typeVal = extractJsonInt(line, "type", -1);
    long pctVal  = extractJsonInt(line, "pct", -1);
    if (typeVal >= 1 && typeVal <= ATTACHMENT_TABLE_COUNT && pctVal >= 0 && pctVal <= 100) {
      int dacVal = map((int)pctVal, 0, 100, DAC_MIN_STEP, DAC_MAX_STEP);
      saveAttachmentPresetToEEPROM((uint8_t)(typeVal - 1), dacVal);
      Serial.print(F("[ESP CMD] SET PRESET type=")); Serial.print(typeVal);
      Serial.print(F(" pct=")); Serial.println(pctVal);
    } else {
      Serial.println(F("[ESP CMD] SET PRESET rejected — type/pct out of range"));
    }
    sendPresetsToEsp(); // echo current persisted state back either way
    return;
  }
}

// ============================================================================
// --- LCD PAGE RENDERER ---
// ============================================================================
String padTo20(String s) {
  while (s.length() < 20) s += ' ';
  if (s.length() > 20)    s  = s.substring(0, 20);
  return s;
}

void renderLcdPage(uint8_t page,
                   const String &dirStr,  bool isTillerMode,
                   const String &pwrStatus,
                   int rawThrottle,       int dacOut,       int throttlePct,
                   int attachAdc,         bool attachOk,
                   float attachOhms,      const char* attachName,
                   bool brakeEngaged,     bool eStop,       bool latched,
                   bool sysPermitted,     bool keyOut,      bool optoOut,
                   bool revRaw,           bool neutralRaw) {

  if (lcdNeedsFullRedraw) {
    lcd.clear();
    lcdNeedsFullRedraw = false;
  }

  switch (page) {
    case 0:
      lcd.setCursor(0, 0); lcd.print(padTo20("== DRIVE STATUS =="));
      lcd.setCursor(0, 1); lcd.print(padTo20("DIR : " + dirStr));
      lcd.setCursor(0, 2); lcd.print(padTo20("MODE: " + String(isTillerMode ? "TILLER" : "ATTACH")));
      lcd.setCursor(0, 3); lcd.print(padTo20("PWR : " + pwrStatus));
      break;

    case 1:
      lcd.setCursor(0, 0); lcd.print(padTo20("== THROTTLE ======"));
      lcd.setCursor(0, 1); lcd.print(padTo20("RAW ADC : " + String(rawThrottle)));
      lcd.setCursor(0, 2); lcd.print(padTo20("DAC OUT : " + String(dacOut)));
      lcd.setCursor(0, 3); lcd.print(padTo20("PERCENT : " + String(throttlePct) + "%"));
      break;

    case 2:
      lcd.setCursor(0, 0); lcd.print(padTo20("== ATTACHMENT ====="));
      lcd.setCursor(0, 1); lcd.print(padTo20("ADC:" + String(attachAdc)
                                            + " R:" + (attachOhms < 0 ? String("OPEN") : String(attachOhms, 0) + "ohm")));
      lcd.setCursor(0, 2); lcd.print(padTo20("TYPE: " + String(attachName)));
      lcd.setCursor(0, 3); lcd.print(padTo20(String("STATUS  : ") + (attachOk ? "DETECTED" : "NOT FOUND")));
      break;

    case 3:
      lcd.setCursor(0, 0); lcd.print(padTo20("== SAFETY ========="));
      {
        String brakeLabel;
        if (isTillerMode) {
          brakeLabel = "BRAKE: ignored";
        } else {
          brakeLabel = brakeEngaged ? "DEADMAN: HOLD" : "DEADMAN: STOP";
        }
        lcd.setCursor(0, 1); lcd.print(padTo20(brakeLabel));
      }
      lcd.setCursor(0, 2); lcd.print(padTo20(String("ESTOP: ") + (eStop    ? "ACTIVE!" : "clear")
                                            + "  LATCH:" + (latched ? "ON" : "off")));
      lcd.setCursor(0, 3); lcd.print(padTo20(String("DRIVE PERMIT: ") + (sysPermitted ? "YES" : "NO")));
      break;

    case 4:
      lcd.setCursor(0, 0); lcd.print(padTo20("== OUTPUTS ========"));
      lcd.setCursor(0, 1); lcd.print(padTo20(String("KEY SW : ") + (keyOut  ? "HIGH" : "low")));
      lcd.setCursor(0, 2); lcd.print(padTo20(String("OPTO   : ") + (optoOut ? "KILL" : "ok")));
      lcd.setCursor(0, 3); lcd.print(padTo20(String("REV:") + (revRaw ? "1" : "0")
                                            + " NEU:" + (neutralRaw ? "1" : "0")));
      break;
  }
}

// ============================================================================
// --- SETUP PIPELINE ---
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);
  serial3Buffer.reserve(128);

  for (uint8_t i = 0; i < ATTACH_FILTER_WINDOW; i++) attachFilterBuffer[i] = 0;

  loadAttachmentPresetsFromEEPROM();
  Serial.println(F("--- Attachment presets loaded from EEPROM ---"));
  for (uint8_t i = 0; i < ATTACHMENT_TABLE_COUNT; i++) {
    int pct = constrain(map(attachmentPresetDac[i], DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);
    Serial.print(F("  ")); Serial.print(ATTACHMENT_TABLE[i].name);
    Serial.print(F(": ")); Serial.print(pct); Serial.println(F("%"));
  }

  pinMode(PIN_ATTACHMENT_ANALOG,   INPUT);
  pinMode(PIN_THROTTLE_IN,         INPUT);
  pinMode(PIN_LATCH_SWITCH_IN,     INPUT_PULLUP);
  pinMode(PIN_BRAKE_IN,            INPUT_PULLUP);
  pinMode(PIN_REVERSE_SWITCH_IN,   INPUT_PULLUP);
  pinMode(PIN_NEUTRAL_SWITCH_IN,   INPUT_PULLUP);
  pinMode(PIN_OPTO_KILL,           OUTPUT);
  pinMode(PIN_KEY_SWITCH_OUT,      OUTPUT);
  pinMode(PIN_ATTACHMENT_LED,      OUTPUT);
  pinMode(PIN_TILLER_MODE_LED,     OUTPUT);
  pinMode(PIN_ATTACH_MODE_LED,     OUTPUT);
  pinMode(PIN_FORWARD_LED_OUT,     OUTPUT);

  digitalWrite(PIN_KEY_SWITCH_OUT, LOW);
  digitalWrite(PIN_OPTO_KILL,      LOW);
  digitalWrite(PIN_ATTACHMENT_LED, HIGH);     // OFF (active-low / sink-driven LED)
  digitalWrite(PIN_TILLER_MODE_LED, LOW);     // OFF (active-HIGH LED)
  digitalWrite(PIN_ATTACH_MODE_LED, LOW);     // OFF (active-HIGH LED)
  digitalWrite(PIN_FORWARD_LED_OUT, HIGH);    // OFF (active-low / sink-driven LED)

  Serial.println(F("--- Central Mechatronic Vehicle Architecture Boot Sequence ---"));

  #if RUN_LIVE_HARDWARE_SYSTEM
    Wire.begin();
    if (!liveDac.begin(DAC_I2C_ADDRESS)) {
      Serial.println(F("CRITICAL FAILURE: Physical MCP4725 missing on I2C address 0x60!"));
      while (1);
    }
    liveDac.setVoltage(DAC_MIN_STEP, false);
    Serial.println(F("DAC OK."));

    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("NEXA EV CONTROLLER  "));
    lcd.setCursor(0, 1); lcd.print(F("DAC OK @ 0x60       "));
    lcd.setCursor(0, 2); lcd.print(F("Interlocks armed    "));
    lcd.setCursor(0, 3); lcd.print(F("Booting...          "));
    delay(1200);
    lcd.clear();
    Serial.println(F("System Infrastructure Verified. Starting Safe Real-Time Executive."));
  #endif
}

// ============================================================================
// --- MAIN REAL-TIME SYSTEM LOOP ---
// ============================================================================
void loop() {
#if RUN_LIVE_HARDWARE_SYSTEM

  // --- RECEIVE COMMANDS FROM ESP8266 ---
  while (Serial3.available()) {
    char c = (char)Serial3.read();
    if (c == '\n') {
      serial3Buffer.trim();
      if (serial3Buffer.length() > 0) parseEspCommand(serial3Buffer);
      serial3Buffer = "";
    } else {
      if (serial3Buffer.length() < 127) serial3Buffer += c;
    }
  }

  // --- 1. HARNESS SENSOR LINE ACQUISITIONS ---
  int   rawAttachmentAnalog = sampleAttachmentAnalog();
  float attachFilteredAdc   = pushAttachmentFilter(rawAttachmentAnalog);
  float attachOhms          = adcToAttachmentResistance(attachFilteredAdc);
  const char* attachName    = "NONE";
  AttachmentType attachCandidateType = identifyAttachment(attachOhms, attachName);

  int  rawThrottleInput    = analogRead(PIN_THROTTLE_IN);
  bool latchRequested      = (digitalRead(PIN_LATCH_SWITCH_IN) == LOW);
  int  rawBrakeRead        = digitalRead(PIN_BRAKE_IN);

  bool reverseSwitchActive = (digitalRead(PIN_REVERSE_SWITCH_IN) == LOW);
  bool neutralSwitchActive = (digitalRead(PIN_NEUTRAL_SWITCH_IN) == LOW);
  DirectionState dirState  = resolveDirection(reverseSwitchActive, neutralSwitchActive);
  digitalWrite(PIN_FORWARD_LED_OUT, dirState.forwardActive ? LOW : HIGH);

  // --- 1b. AUTOMATIC MODE DETECTION (replaces the old manual mode switch) ---
  // attachConfirmCount below still runs the debounce; we just need it a
  // loop-iteration earlier than before so isTillerMode can be derived from
  // it instead of from a switch read.
  static AttachmentType lastAttachCandidateType = ATTACH_NONE;
  static uint8_t attachConfirmCountEarly = 0;
  if (attachCandidateType != ATTACH_NONE && attachCandidateType == lastAttachCandidateType) {
    if (attachConfirmCountEarly < ATTACH_CONFIRM_READS) attachConfirmCountEarly++;
  } else {
    // Reset to 1 (not 0) when a new valid candidate first appears, so a
    // genuinely stable attachment still only needs ATTACH_CONFIRM_READS
    // total loop iterations, same debounce depth as before.
    attachConfirmCountEarly = (attachCandidateType != ATTACH_NONE) ? 1 : 0;
  }
  lastAttachCandidateType = attachCandidateType;
  bool attachmentDetectedEarly = (attachConfirmCountEarly >= ATTACH_CONFIRM_READS);

  static VehicleMode currentMode = MODE_TILLER;
  VehicleMode newMode = attachmentDetectedEarly ? MODE_ATTACHMENT : MODE_TILLER;
  if (newMode != currentMode) {
    resetPerModeOutputState(liveDac);
    Serial.print(F("[MODE] "));
    Serial.print(currentMode == MODE_TILLER ? F("TILLER") : F("ATTACHMENT"));
    Serial.print(F(" -> "));
    Serial.println(newMode == MODE_TILLER ? F("TILLER") : F("ATTACHMENT"));
    currentMode = newMode;
  }
  bool isTillerMode = (currentMode == MODE_TILLER);

  // --- 2. DEBOUNCE PROCESSING LOOP (BRAKE HARDWARE LEVER) ---
  static int stableBrakeState       = HIGH;
  static int lastRawBrakeRead       = HIGH;
  static unsigned long lastBrakeDebounceTime = 0;

  if (rawBrakeRead != lastRawBrakeRead) lastBrakeDebounceTime = millis();
  lastRawBrakeRead = rawBrakeRead;
  if ((millis() - lastBrakeDebounceTime) > DEBOUNCE_DELAY) {
    if (rawBrakeRead != stableBrakeState) stableBrakeState = rawBrakeRead;
  }
  bool brakeEngaged = (stableBrakeState == LOW);

  // --- 3. DYNAMIC INTERLOCK ENGINE ---
  bool deadmanStop = (!isTillerMode && !brakeEngaged);

  // (attachment confirm/debounce is now computed once, up in step 1b, so
  // mode selection and drive-permit logic can never disagree on it within
  // the same loop iteration)
  bool attachmentDetected   = attachmentDetectedEarly;
  bool clearThrottleDemand  = false;
  bool systemDrivePermitted = (isTillerMode || attachmentDetected);

  // NOTE: with automatic mode switching, isTillerMode is just !attachmentDetected,
  // so this is always true by construction. Left explicit (rather than hard-coded
  // to true) in case a manual override/lockout is reintroduced later.
  bool motorActive     = systemDrivePermitted && !deadmanStop;

  // --- Session drive-time accumulator (for the dashboard's "active_s" field) ---
  static unsigned long lastActiveTickMs = millis();
  static unsigned long activeDriveMs    = 0;
  unsigned long nowMsForActive = millis();
  if (motorActive) activeDriveMs += (nowMsForActive - lastActiveTickMs);
  lastActiveTickMs = nowMsForActive;
  clearThrottleDemand  = !motorActive;
  bool optoOutNow       = !motorActive;

  // --- ATTACHMENT LED LOGIC (Active-Low / Sink-driven: LOW = ON, HIGH = OFF) ---
  const unsigned long ATTACH_LED_BLINK_PERIOD = 200;
  static unsigned long lastAttachLedToggle = 0;
  static bool attachLedBlinkPhase = false;

  if (millis() - lastAttachLedToggle >= ATTACH_LED_BLINK_PERIOD) {
    attachLedBlinkPhase = !attachLedBlinkPhase;
    lastAttachLedToggle = millis();
  }

  if (attachmentDetected) {
    if (deadmanStop) {
      // Attachment DETECTED & Deadman REMOVES BRAKE (engaged/brake released) -> BLINK
      digitalWrite(PIN_ATTACHMENT_LED, attachLedBlinkPhase ? LOW : HIGH);
    } else {
      // Attachment DETECTED & Deadman HELD (normal operation) -> STEADY ON (LOW)
      digitalWrite(PIN_ATTACHMENT_LED, LOW);
    }
  } else {
    // Attachment NOT DETECTED -> OFF (HIGH) regardless of deadman state
    digitalWrite(PIN_ATTACHMENT_LED, HIGH);
  }

  // --- Mode LEDs (A14/A13) ---
  digitalWrite(PIN_TILLER_MODE_LED, isTillerMode ? HIGH : LOW);
  digitalWrite(PIN_ATTACH_MODE_LED, isTillerMode ? LOW : HIGH);

  // --- KEY SWITCH & OPTO KILL OUTPUTS ---
  digitalWrite(PIN_KEY_SWITCH_OUT, systemDrivePermitted ? HIGH : LOW);
  digitalWrite(PIN_OPTO_KILL,      motorActive ? LOW  : HIGH);

  // --- 4. FLOATING THROTTLE VS SYSTEM POWER DIAGNOSTICS ---
  static int   sampleBuffer[5] = {655, 655, 655, 655, 655};
  static uint8_t sampleIdx       = 0;
  sampleBuffer[sampleIdx] = rawThrottleInput;
  sampleIdx = (sampleIdx + 1) % 5;

  long sum = 0;
  for (uint8_t i = 0; i < 5; i++) sum += sampleBuffer[i];
  float average     = sum / 5.0;
  float varianceSum = 0;
  for (uint8_t i = 0; i < 5; i++) varianceSum += pow(sampleBuffer[i] - average, 2);
  float stdDeviation = sqrt(varianceSum / 5.0);

  String throttlePowerStatus = "UNKNOWN";
  if (espEStopActive)                                      throttlePowerStatus = "E-STOP";
  else if (runtimeIsLatched)                               throttlePowerStatus = "CRUISE";
  else if (stdDeviation > 15.0 && rawThrottleInput > 100)  throttlePowerStatus = "FLOATING";
  else if (rawThrottleInput <= 180)                        throttlePowerStatus = "IDLE";
  else                                                     throttlePowerStatus = "ACTIVE";

  // --- 5. REAL-TIME THROTTLE SCHEDULER (10ms Execution Window) ---
  static unsigned long lastThrottleUpdate = 0;
  if (millis() - lastThrottleUpdate >= 10) {
    driveThrottleDac(liveDac, rawThrottleInput, latchRequested,
                     runtimeLatchedValue, runtimeIsLatched, clearThrottleDemand,
                     resolveAutoPresetDac(isTillerMode, attachCandidateType));
    lastThrottleUpdate = millis();
  }

  // --- 6. LOGICAL DIAGNOSTIC TELEMETRY REPORTING ---
  static unsigned long lastDiagnosticStream = 0;
  if (millis() - lastDiagnosticStream > 350) {
    Serial.println(F("\n=================================================="));
    Serial.print(F("DRIVE DIRECTION : ")); Serial.println(dirState.dirStr);
    Serial.print(F("VEHICLE MODE    : ")); Serial.println(isTillerMode ? F("TILLER (NO ATTCH)") : F("ATTACHMENT MODE"));
    Serial.print(F("THROTTLE POWER  : ")); Serial.println(throttlePowerStatus);
    Serial.print(F("RAW THROTTLE IN : ")); Serial.print(rawThrottleInput);
    Serial.print(F(" | DAC OUTPUT STEPS: "));
    if (clearThrottleDemand) {
      Serial.println(F("FORCED SAFE STOP (0.8V CLAMP)"));
    } else {
      Serial.println(globalTargetDac);
    }
    Serial.print(F("ATTACH ADC      : ")); Serial.print(rawAttachmentAnalog);
    Serial.print(F(" | R: "));
    if (attachOhms < 0) Serial.print(F("OPEN")); else Serial.print(attachOhms, 1);
    Serial.print(F(" ohm | TYPE: ")); Serial.print(attachName);
    Serial.print(F(" | ATTACH: ")); Serial.println(attachmentDetected ? F("DETECTED") : F("NOT FOUND"));
    Serial.print(F("PIN23 (REV) RAW : ")); Serial.print(digitalRead(PIN_REVERSE_SWITCH_IN));
    Serial.print(F(" | PIN25 (NEU) RAW : ")); Serial.println(digitalRead(PIN_NEUTRAL_SWITCH_IN));
    Serial.print(F("DEADMAN STOP    : ")); Serial.println(deadmanStop ? F("ACTIVE (lever released)") : F("OK"));
    Serial.print(F("MOTOR ACTIVE    : ")); Serial.println(motorActive ? F("YES") : F("NO"));
    Serial.println(F("=================================================="));

    lastDiagnosticStream = millis();
  }

  // --- 7. LOCAL 20x4 LCD PAGE ROTATION ---
  static unsigned long lastLcdPageChange = 0;
  if (millis() - lastLcdPageChange >= LCD_PAGE_PERIOD) {
    lcdCurrentPage     = (lcdCurrentPage + 1) % LCD_PAGE_COUNT;
    lcdNeedsFullRedraw = true;
    lastLcdPageChange  = millis();
  }
  {
    int throttlePctNow = constrain(map(globalTargetDac, DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);

    renderLcdPage(lcdCurrentPage, dirState.dirStr, isTillerMode, throttlePowerStatus,
                  rawThrottleInput, globalTargetDac, throttlePctNow,
                  rawAttachmentAnalog, attachmentDetected,
                  attachOhms, attachName,
                  brakeEngaged, espEStopActive, runtimeIsLatched,
                  systemDrivePermitted, systemDrivePermitted, optoOutNow,
                  reverseSwitchActive, neutralSwitchActive);
  }

  // --- 8. ESP8266 TELEMETRY BROADCAST (100ms) ---
  static unsigned long lastEspStream = 0;
  static uint32_t telemetrySeq = 0;
  if (millis() - lastEspStream > 100) {
    int throttlePct = constrain(map(globalTargetDac, DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);
    telemetrySeq++;

    Serial3.print(F("{\"seq\":"));   Serial3.print(telemetrySeq);
    Serial3.print(F(",\"dir\":\"")); Serial3.print(dirState.dirStr);
    Serial3.print(F("\",\"mode\":\"")); Serial3.print(isTillerMode ? F("TILLER") : F("ATTACH"));
    Serial3.print(F("\",\"pwr\":\"")); Serial3.print(throttlePowerStatus);
    Serial3.print(F("\",\"raw\":"));   Serial3.print(rawThrottleInput);
    Serial3.print(F(",\"dac\":"));     Serial3.print(globalTargetDac);
    Serial3.print(F(",\"pct\":"));     Serial3.print(throttlePct);
    Serial3.print(F(",\"brake\":"));   Serial3.print(brakeEngaged        ? 1 : 0);
    Serial3.print(F(",\"latch\":"));   Serial3.print(runtimeIsLatched    ? 1 : 0);
    Serial3.print(F(",\"attach_adc\":")); Serial3.print(rawAttachmentAnalog);
    Serial3.print(F(",\"attach_ohm\":"));
    if (attachOhms < 0) Serial3.print(-1); else Serial3.print(attachOhms, 1);
    Serial3.print(F(",\"attach_type\":\"")); Serial3.print(attachName); Serial3.print(F("\""));
    Serial3.print(F(",\"attach_ok\":")); Serial3.print(attachmentDetected ? 1 : 0);
    Serial3.print(F(",\"sys_ok\":"));  Serial3.print(systemDrivePermitted ? 1 : 0);
    Serial3.print(F(",\"estop\":"));   Serial3.print(espEStopActive      ? 1 : 0);
    Serial3.print(F(",\"key\":"));     Serial3.print(systemDrivePermitted ? 1 : 0);
    Serial3.print(F(",\"opto\":"));    Serial3.print(optoOutNow ? 1 : 0);
    Serial3.print(F(",\"rev\":"));     Serial3.print(reverseSwitchActive ? 1 : 0);
    Serial3.print(F(",\"neu\":"));     Serial3.print(neutralSwitchActive ? 1 : 0);
    Serial3.print(F(",\"fwd\":"));     Serial3.print(dirState.forwardActive ? 1 : 0);
    Serial3.print(F(",\"dir_fault\":")); Serial3.print(dirState.fault ? 1 : 0);
    Serial3.print(F(",\"deadman_stop\":")); Serial3.print(deadmanStop ? 1 : 0);
    Serial3.print(F(",\"active_s\":")); Serial3.print(activeDriveMs / 1000UL);
    Serial3.println(F("}"));
    lastEspStream = millis();
  }

  delay(1);
#endif
}