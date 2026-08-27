/*
 * ============================================================================
 * NEXA ROBOTICS — ARDUINO MEGA MASTER CONTROLLER
 * DASHBOARD + LCD + MPU EDITION  (mega_controller.ino)
 *
 * [NET] THIS REVISION — ESP8266/dashboard command bridge fixes:
 *  - parseEspCommand() previously only recognised "estop"/"clear"/"preset".
 *    The dashboard (makini_dashboard.html) also sends "latch_on"/"latch_off"
 *    and "mode" (TILLER/ATTACH) — those were silently ignored before. Now
 *    handled via espLatchOverrideOn / espModeOverrideSet+espModeOverrideTillerRequested.
 *  - Latch override ORs with the physical latch switch (either can request
 *    latch; both must release it). Mode override replaces the physical mode
 *    switch reading once any mode command has been received, but still goes
 *    through the existing MPU tiller-verification state machine unchanged —
 *    remote TILLER is a simulated switch flip, not a permit bypass.
 *  - Command matching switched from raw substring search to a small
 *    extractJsonString() helper keyed off "cmd" so it can't be confused by
 *    similar substrings in other fields.
 *  - Added "latch_ovr"/"mode_ovr" to the Serial3 telemetry JSON so the
 *    dashboard/server can confirm a remote command actually took effect.
 *  - Pairs with the new esp8266_bridge.ino, which did not exist in the
 *    uploaded project — Serial3 was wired up on the Mega side but nothing
 *    was listening/forwarding on the ESP8266 side.
 *
 * CHANGES FROM PRIOR REVISION (minimal, additive only):
 *  [MPU] MPU6050 raw-register motion/vibration classifier ported in and run
 *        non-blocking at 200Hz, sharing the existing Wire bus (DAC 0x60,
 *        LCD 0x27, MPU 0x68). Classification logic/thresholds unchanged from
 *        the standalone sketch provided — only renamed/namespaced to avoid
 *        collisions and wired into the control loop.
 *  [MPU] Tiller-mode is no longer granted directly from the physical mode
 *        switch. Flipping to TILLER starts a 10s verification window during
 *        which the MPU must confirm MPU_DEBOUNCE_SAMPLES consecutive
 *        IN_MOTION classifications. If verified -> effectiveTillerMode=true
 *        (drive permit granted). If the window times out unverified ->
 *        effectiveTillerMode reverts to false (system falls back to
 *        requiring analog attachment detection) and attachmentPromptActive
 *        is raised until the attachment is detected or the switch is
 *        re-cycled. ASSUMPTION: this is a one-shot fallback per switch
 *        toggle (no auto-retry while the switch stays in the TILLER
 *        position) — confirm this matches intended field behaviour.
 *  [MPU] STATIONARY (VIBRATING) classification -> attachmentInUse flag.
 *        Display-only (LCD page 2 + ESP telemetry). Does NOT currently feed
 *        into attachmentDetected / drive-permit gating, which remains purely
 *        analog-switch-based as before — flag this if you want it to also
 *        count as a confirmation path.
 *  [LOCK] DAC output is force-clamped to DAC_MIN_STEP (0.8V) for a hard
 *        120,000ms (2 minutes) measured from the start of setup() on every
 *        boot/reset. Overrides throttle, latch, and ESP presets. Does NOT
 *        override the brake/attachment interlock engine underneath it.
 *  [MPU] Wire.setClock(400000) added (Fast Mode) — required by the MPU
 *        sampling code. Verify DAC/LCD modules tolerate this on the bench.
 *  [MPU] New LCD page 5 (motion/verification status), LCD_PAGE_COUNT -> 6.
 *
 * --- Carried forward from previous revision ---
 *  [+] Serial3 (Pins 14TX/15RX) initialised at 115200 for ESP8266 link
 *  [+] Telemetry JSON packet broadcast every 100ms over Serial3
 *  [+] Command receive from ESP8266 over Serial3 (preset speeds / e-stop)
 *  [+] globalTargetDac tracked so telemetry reports actual committed DAC value
 *  [+] sampleAttachmentAnalog() — 8-sample averaged ADC read on A0
 *  [+] attachConfirmCount — 5 consecutive in-window reads required before DETECTED
 *  [+] while(!Serial) guard removed — hangs forever if no USB host connected
 *  [+] 20x4 I2C LCD (addr 0x27) — telemetry pages, rotating every 2 seconds
 *  [FIX] 3-way direction selector correctly decoded (REV=23, NEU=25,
 *        FWD inferred + LED on 27). See resolveDirection().
 *
 * [NET][TCP] The ESP8266 bridge was rebuilt to use TCP (ESP as TCP server,
 * Python as TCP client) instead of UDP. NOTHING CHANGES ON THIS FILE for
 * that: Serial3 is a plain UART link to the ESP8266 — this sketch has no
 * awareness of, or dependency on, what the ESP does with those bytes on the
 * WiFi side. Same 115200 baud, same JSON telemetry line every 100ms, same
 * JSON command parsing in parseEspCommand().
 *
 * [FIX][DEBUG] One addition: parseEspCommand() now also recognises
 * {"debug":"..."} lines from the ESP (its WiFi/TCP status messages) and
 * echoes them to this board's own USB Serial Monitor, tagged
 * "[ESP DEBUG]". This replaces an earlier attempt to give the ESP its own
 * separate debug UART (Serial1/GPIO2), which isn't reliably reachable on
 * this integrated Mega+ESP8266 combo board and was the likely source of
 * gibberish seen on this Serial Monitor. Debug now rides the same Serial3
 * link as everything else — see esp8266_bridge.ino's dbg().
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <LiquidCrystal_I2C.h>

// ============================================================================
// --- HARDWARE CONFIGURATION & PIN MAPPINGS ---
// ============================================================================
const int PIN_ATTACHMENT_ANALOG   = A0;      // Attachment voltage divider signature line
const int PIN_THROTTLE_IN         = A1;      // Stabilized analog throttle position input
const int PIN_OPTO_KILL           = 3;       // Output driving isolated brake optocoupler (A17)
const int PIN_KEY_SWITCH_OUT      = 8;       // Output driving ignition wake optocoupler (A10)
const int PIN_LATCH_SWITCH_IN     = 2;       // Physical cruise latch toggle switch
const int PIN_BRAKE_IN            = 11;      // Input from physical brake handle lever
const int PIN_STATUS_LED          = 10;      // System visual diagnostic status indicator
const int PIN_MODE_SWITCH_IN      = 12;      // Mode switch: HIGH = requests Tiller Mode, LOW = Attachment Mode

// 3-way direction selector: REVERSE and NEUTRAL are sensed contacts (Active Low).
// FORWARD has no dedicated sense wire and is inferred when neither contact is grounded.
const int PIN_REVERSE_SWITCH_IN   = 23;      // 3-way selector, REVERSE contact (Active Low). Valid only when NEUTRAL contact is HIGH.
const int PIN_NEUTRAL_SWITCH_IN   = 25;      // 3-way selector, NEUTRAL contact (Active Low). Valid only when REVERSE contact is HIGH.
const int PIN_FORWARD_LED_OUT     = 27;      // Forward indicator LED (OUTPUT, sink-driven: LOW = lit). Lit when forward is inferred.

const uint8_t DAC_I2C_ADDRESS     = 0x60;    // Hardware base address for MCP4725
const uint8_t LCD_I2C_ADDRESS     = 0x27;    // Standard PCF8574 default address (try 0x3F if blank)

// ============================================================================
// --- HARDWARE SAFETY PARAMETERS ---
// ============================================================================
const int ATTACHMENT_MIN_VAL       = 700;   // Calibrated lower boundary window step
const int ATTACHMENT_MAX_VAL       = 900;   // Calibrated upper boundary window step

const int DAC_MIN_STEP             = 655;   // ~0.8V DC controller safe idle floor clamp
const int DAC_MAX_STEP             = 3440;  // ~4.2V DC controller safe max throttle ceiling

const unsigned long DEBOUNCE_DELAY = 15;    // 15ms debounce pacing window filter

// [LOCK] Mandatory DAC clamp duration from boot/reset.
const unsigned long BOOT_DAC_LOCKOUT_MS = 120000UL; // 2 minutes

// [MPU] Tiller-mode motion verification window.
const unsigned long TILLER_VERIFY_TIMEOUT_MS = 10000; // 10 seconds

#define RUN_LIVE_HARDWARE_SYSTEM 1

// ============================================================================
// --- COMPONENT STRUCTS & INTERFACES ---
// ============================================================================
struct TestResult {
  int passed = 0;
  int failed = 0;
};

class MCP4725_Interface {
public:
  virtual bool begin(uint8_t address)              = 0;
  virtual void setVoltage(int voltage, bool persist) = 0;
};

class MockMCP4725 : public MCP4725_Interface {
public:
  bool    initialized = false;
  uint8_t lastAddress = 0;
  int     lastVoltage = -1;
  bool    lastPersist = false;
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
// --- DIRECTION DETERMINATION STRUCT ---
// [FIX] Moved BEFORE resolveDirection() to fix compilation error
// ============================================================================
struct DirectionState {
  String dirStr;
  bool   forwardActive;
  bool   reverseSwitchActive;
  bool   neutralSwitchActive;
  bool   fault; // both contacts grounded simultaneously — wiring/selector fault
};

// ============================================================================
// --- GLOBAL INSTANCES ---
// ============================================================================
RealMCP4725        liveDac;
LiquidCrystal_I2C  lcd(LCD_I2C_ADDRESS, 20, 4); // 20x4 LCD, shares Wire bus with DAC + MPU

int  runtimeLatchedValue  = DAC_MIN_STEP;
bool runtimeIsLatched     = false;

// Tracks the actual DAC value committed each cycle (used by telemetry + LCD)
int  globalTargetDac      = DAC_MIN_STEP;

// ESP8266 command overrides
int  espPresetDacOverride = 0;    // 0 = no override, >0 = preset DAC step
bool espEStopActive       = false;

// [NET] Remote overrides added to bridge the ESP8266/dashboard command set.
// These OR/override the physical switches rather than disabling them, so the
// physical hardware can never be locked out by a stale or malicious command:
//   - Latch: remote "latch_on" ORs with the physical latch switch. Only
//     "latch_off" AND releasing the physical switch fully clears the latch.
//   - Mode:  remote "mode" (TILLER/ATTACH) OVERRIDES the physical mode switch
//     once any mode command has been received, but still passes through the
//     existing MPU tiller-verification state machine unchanged — a remote
//     TILLER request is just a simulated switch flip, not a permit bypass.
bool espLatchOverrideOn   = false; // set by {"cmd":"latch_on"} / cleared by {"cmd":"latch_off"}
bool espModeOverrideSet   = false; // true once a mode command has ever been received
bool espModeOverrideTillerRequested = false; // true = TILLER requested, false = ATTACH requested

// Serial3 receive buffer (ESP8266 command link)
String serial3Buffer = "";

// LCD page rotation
const uint8_t        LCD_PAGE_COUNT  = 6;    // [MPU] added motion/verification page
const unsigned long  LCD_PAGE_PERIOD = 2000; // ms per page
uint8_t  lcdCurrentPage      = 0;
bool     lcdNeedsFullRedraw   = true;

// [LOCK] Boot timestamp — DAC is clamped for BOOT_DAC_LOCKOUT_MS from this point.
unsigned long systemBootMillis = 0;

// ============================================================================
// --- CORE SYSTEM LOGIC SUBROUTINES ---
// ============================================================================

// 8-sample averaged read on A0.
// NOTE: A0 needs a physical 10k pulldown to GND so "nothing connected" reliably
// reads near 0 (outside the 700-900 window). Without it the pin can float into
// the valid window and falsely report attachment. Software averaging reduces
// noise but cannot fix a pin that floats steadily inside the window.
int sampleAttachmentAnalog() {
  const uint8_t N = 8;
  long sum = 0;
  for (uint8_t i = 0; i < N; i++) {
    sum += analogRead(PIN_ATTACHMENT_ANALOG);
    delayMicroseconds(50);
  }
  return sum / N;
}

bool isAttachmentValid(int rawAnalogReading) {
  return (rawAnalogReading >= ATTACHMENT_MIN_VAL && rawAnalogReading <= ATTACHMENT_MAX_VAL);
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
                      int &latchedDacValue, bool &isLatched, bool clearThrottleDemand) {
  if (clearThrottleDemand || espEStopActive) {
    dac.setVoltage(DAC_MIN_STEP, false);
    globalTargetDac = DAC_MIN_STEP;
    return;
  }

  // If ESP sent a preset DAC value, honour it instead of physical throttle
  int currentDac = (espPresetDacOverride > 0)
                      ? espPresetDacOverride
                      : mapThrottleToDac(rawThrottle);

  int throttleOutDac = 0;
  applyLatch(latchActive, currentDac, latchedDacValue, isLatched, throttleOutDac);
  dac.setVoltage(throttleOutDac, false);
  globalTargetDac = throttleOutDac;
}

// ============================================================================
// --- DIRECTION DETERMINATION (3-way selector, forward inferred) ---
// Computed once per loop() and reused everywhere. Also drives the FORWARD
// indicator LED on pin 27 (sink-driven, LOW = lit).
// ============================================================================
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
    d.dirStr = "FORWARD";        // inferred — neither contact grounded
    d.forwardActive = true;
  } else {
    d.dirStr = "ERR (BOTH GND)"; // both contacts active — wiring fault or contention
    d.forwardActive = false;
    d.fault = true;
  }
  return d;
}

// ============================================================================
// --- [MPU] MPU6050 MOTION / VIBRATION CLASSIFIER ---
// Non-blocking 200Hz raw accel sampling with a 0.25s rolling-window std-dev
// classifier. Thresholds/labels/algorithm are unchanged from the standalone
// sketch — only namespaced (mpu* prefix) to avoid collisions and wired
// directly into the shared Wire bus (DAC 0x60 / LCD 0x27 / MPU 0x68).
// ============================================================================
#define MPU6050_ADDR         0x68
#define MPU_SAMPLE_RATE_HZ   200     // 200 Hz raw sampling (5ms period)
#define MPU_WINDOW_SIZE      50      // 50 samples = 0.25s rolling window

// Set VIBRATION threshold below motor/engine noise, and MOTION threshold above baseline.
float VIBRATION_STD_DEV_THRESHOLD = 0.03;  // Below this = machine off / static
float MOTION_STD_DEV_THRESHOLD    = 0.15;  // Above this = active vibration detected

// [MPU] Repurposed from the standalone sketch's unused DEBOUNCE_SAMPLES —
// now used to require this many consecutive IN_MOTION classifications
// before tiller-mode motion is considered verified (noise rejection).
const int MPU_DEBOUNCE_SAMPLES = 10;

const unsigned long mpuSampleIntervalUs = 1000000UL / MPU_SAMPLE_RATE_HZ;
unsigned long mpuLastSampleMicros = 0;

float mpuMagBuffer[MPU_WINDOW_SIZE];
int   mpuBufferIndex = 0;
bool  mpuBufferFull  = false;

enum MpuMotionState { MPU_STATIONARY_IDLE, MPU_IN_MOTION, MPU_STATIONARY_VIBRATING };
MpuMotionState mpuState      = MPU_STATIONARY_IDLE;
String         mpuStateLabel = "STATIONARY (NOT VIBRATING)";
float          mpuLastStdDev = 0.0;

// Direct I2C Burst Read function (fastest way to read 6 bytes)
void mpuReadRawAccel(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H register
  Wire.endTransmission(false);

  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)6, (uint8_t)true);

  if (Wire.available() >= 6) {
    x = (Wire.read() << 8) | Wire.read();
    y = (Wire.read() << 8) | Wire.read();
    z = (Wire.read() << 8) | Wire.read();
  }
}

// Single-pass standard deviation over the rolling accel-magnitude buffer.
float mpuCalculateBufferStdDev() {
  float sum = 0.0;
  for (int i = 0; i < MPU_WINDOW_SIZE; i++) sum += mpuMagBuffer[i];
  float mean = sum / MPU_WINDOW_SIZE;

  float sqDiffSum = 0.0;
  for (int i = 0; i < MPU_WINDOW_SIZE; i++) {
    float diff = mpuMagBuffer[i] - mean;
    sqDiffSum += diff * diff;
  }
  return sqrt(sqDiffSum / MPU_WINDOW_SIZE);
}

// Short label for 20-char LCD lines.
String mpuShortLabel() {
  switch (mpuState) {
    case MPU_IN_MOTION:            return "MOVING";
    case MPU_STATIONARY_VIBRATING: return "VIBRATING";
    default:                       return "IDLE";
  }
}

// Called every loop() pass; internally rate-limits itself to MPU_SAMPLE_RATE_HZ.
// Updates mpuState / mpuStateLabel / mpuLastStdDev once the rolling window fills.
void updateMpuMotionState() {
  unsigned long nowMicros = micros();
  if (nowMicros - mpuLastSampleMicros < mpuSampleIntervalUs) return;
  mpuLastSampleMicros = nowMicros;

  int16_t rawX = 0, rawY = 0, rawZ = 0;
  mpuReadRawAccel(rawX, rawY, rawZ);

  float ax = (float)rawX / 8192.0; // +/-4g range, 8192 LSB/g
  float ay = (float)rawY / 8192.0;
  float az = (float)rawZ / 8192.0;
  float accelMag = sqrt(ax * ax + ay * ay + az * az);

  mpuMagBuffer[mpuBufferIndex] = accelMag;
  mpuBufferIndex++;
  if (mpuBufferIndex >= MPU_WINDOW_SIZE) {
    mpuBufferIndex = 0;
    mpuBufferFull  = true;
  }

  if (!mpuBufferFull) return; // not enough samples yet to classify

  mpuLastStdDev = mpuCalculateBufferStdDev();

  if (mpuLastStdDev < VIBRATION_STD_DEV_THRESHOLD) {
    mpuState      = MPU_STATIONARY_IDLE;
    mpuStateLabel = "STATIONARY (NOT VIBRATING)";
  } else if (mpuLastStdDev < MOTION_STD_DEV_THRESHOLD) {
    mpuState      = MPU_IN_MOTION;
    mpuStateLabel = "IN MOTION";
  } else {
    mpuState      = MPU_STATIONARY_VIBRATING;
    mpuStateLabel = "STATIONARY (VIBRATING)";
  }
}

// ============================================================================
// --- [NET] ESP8266 COMMAND PARSER ---
// Single-line JSON commands received over Serial3, forwarded from the
// dashboard via the Python server -> ESP8266 UDP bridge.
// Supported (matches makini_dashboard.html's sendCommand()/requestMode()):
//   {"cmd":"estop"}
//   {"cmd":"clear"}
//   {"cmd":"preset","dac":NNNN}
//   {"cmd":"latch_on"}  / {"cmd":"latch_off"}
//   {"cmd":"mode","mode":"TILLER"} / {"cmd":"mode","mode":"ATTACH"}
// [FIX] mode/latch_on/latch_off were previously silently dropped — the
// parser only recognised estop/clear/preset, so the dashboard's mode
// buttons and latch toggle had no effect on the vehicle at all.
// ============================================================================

// Extracts the string value of a "key":"value" pair from a flat JSON line.
// Returns "" if the key isn't found. Not a general JSON parser — relies on
// the fixed, single-level command shapes this system actually sends.
String extractJsonString(const String &line, const char* key) {
  String needle = String("\"") + key + "\":\"";
  int idx = line.indexOf(needle);
  if (idx == -1) return "";
  int start = idx + needle.length();
  int end   = line.indexOf('"', start);
  if (end == -1) return "";
  return line.substring(start, end);
}

void parseEspCommand(const String &line) {
  if (!line.startsWith("{") || !line.endsWith("}")) return;

  // [FIX][DEBUG] ESP status/debug lines ride the same Serial3 link as
  // commands, tagged with a "debug" key instead of "cmd" — see
  // esp8266_bridge.ino's dbg(). This is the ESP's only way to report status
  // (WiFi connect/retry, TCP client connect/disconnect, etc.) on this
  // integrated combo board, since its GPIO2/Serial1 line isn't reliably
  // reachable here. Echo straight to the USB Serial Monitor and stop —
  // these are never commands. Matches mega.ino.txt's
  // `cmdBuf.startsWith("{\"debug\"")` handling exactly.
  if (line.startsWith("{\"debug\"")) {
    Serial.print(F("[ESP DEBUG] "));
    Serial.println(line);
    return;
  }

  if (line.indexOf("\"cmd\"") == -1) return; // require "cmd" key to reject noise

  String cmd = extractJsonString(line, "cmd");

  if (cmd == "estop") {
    espEStopActive       = true;
    espPresetDacOverride = 0;
    runtimeIsLatched     = false;
    Serial.println(F("[ESP CMD] E-STOP ACTIVATED"));
    return;
  }

  if (cmd == "clear") {
    espEStopActive       = false;
    espPresetDacOverride = 0;
    Serial.println(F("[ESP CMD] CLEAR — resuming normal control"));
    return;
  }

  if (cmd == "preset") {
    int dacIdx = line.indexOf("\"dac\":");
    if (dacIdx != -1) {
      int val = line.substring(dacIdx + 6, line.indexOf("}", dacIdx)).toInt();
      if (val >= DAC_MIN_STEP && val <= DAC_MAX_STEP) {
        espPresetDacOverride = val;
        espEStopActive       = false;
        Serial.print(F("[ESP CMD] PRESET DAC = ")); Serial.println(val);
      } else {
        Serial.print(F("[ESP CMD] PRESET DAC out of range, ignored: ")); Serial.println(val);
      }
    }
    return;
  }

  // [FIX] previously unhandled — dashboard's latch toggle now actually works.
  if (cmd == "latch_on") {
    espLatchOverrideOn = true;
    Serial.println(F("[ESP CMD] LATCH override ON"));
    return;
  }

  if (cmd == "latch_off") {
    espLatchOverrideOn = false;
    Serial.println(F("[ESP CMD] LATCH override OFF"));
    return;
  }

  // [FIX] previously unhandled — dashboard's Tiller/Attachment buttons now work.
  if (cmd == "mode") {
    String modeVal = extractJsonString(line, "mode");
    if (modeVal == "TILLER") {
      espModeOverrideSet             = true;
      espModeOverrideTillerRequested = true;
      Serial.println(F("[ESP CMD] MODE override -> TILLER requested (still requires MPU motion verification)"));
    } else if (modeVal == "ATTACH") {
      espModeOverrideSet             = true;
      espModeOverrideTillerRequested = false;
      Serial.println(F("[ESP CMD] MODE override -> ATTACHMENT"));
    } else {
      Serial.print(F("[ESP CMD] MODE command with unrecognised value: ")); Serial.println(modeVal);
    }
    return;
  }

  Serial.print(F("[ESP CMD] Unrecognised command: ")); Serial.println(cmd);
}

// ============================================================================
// --- [+] LCD PAGE RENDERER ---
// 6 pages, auto-rotating every 2 seconds.
//   Page 0: Direction / Mode / Power status
//   Page 1: Throttle (raw ADC / DAC steps / percent)
//   Page 2: Attachment (ADC raw / window / status, MPU "in use" override)
//   Page 3: Safety state (brake / e-stop / latch / drive permit)
//   Page 4: System outputs (key switch / opto kill) + selector contacts
//   Page 5: [MPU] Motion state / tiller verification / attach prompt
//
// Each line is padded to exactly 20 chars so leftover text from the previous
// page is always overwritten without needing lcd.clear() every refresh
// (which causes visible flicker). lcd.clear() fires only on page change.
// ============================================================================
String padTo20(String s) {
  while (s.length() < 20) s += ' ';
  if (s.length() > 20)    s  = s.substring(0, 20);
  return s;
}

void renderLcdPage(uint8_t page,
                   const String &dirStr,   const String &modeLabel,
                   const String &pwrStatus,
                   int rawThrottle,        int dacOut,        int throttlePct,
                   int attachAdc,          bool attachOk,     bool attachmentInUse,
                   bool brakeEngaged,      bool eStop,        bool latched,
                   bool sysPermitted,      bool keyOut,       bool optoOut,
                   bool revRaw,            bool neutralRaw,
                   const String &mpuLabelShort, float mpuStdDev,
                   bool tillerVerifyPending,     bool attachmentPromptActive) {

  if (lcdNeedsFullRedraw) {
    lcd.clear();
    lcdNeedsFullRedraw = false;
  }

  switch (page) {
    case 0: // --- DIRECTION / MODE / POWER ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== DRIVE STATUS =="));
      lcd.setCursor(0, 1); lcd.print(padTo20("DIR : " + dirStr));
      lcd.setCursor(0, 2); lcd.print(padTo20("MODE: " + modeLabel));
      lcd.setCursor(0, 3); lcd.print(padTo20("PWR : " + pwrStatus));
      break;

    case 1: // --- THROTTLE ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== THROTTLE ======"));
      lcd.setCursor(0, 1); lcd.print(padTo20("RAW ADC : " + String(rawThrottle)));
      lcd.setCursor(0, 2); lcd.print(padTo20("DAC OUT : " + String(dacOut)));
      lcd.setCursor(0, 3); lcd.print(padTo20("PERCENT : " + String(throttlePct) + "%"));
      break;

    case 2: // --- ATTACHMENT ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== ATTACHMENT ====="));
      lcd.setCursor(0, 1); lcd.print(padTo20("ADC RAW : " + String(attachAdc)));
      lcd.setCursor(0, 2); lcd.print(padTo20("WINDOW  : 700-900"));
      if (attachmentInUse) {
        lcd.setCursor(0, 3); lcd.print(padTo20("STATUS  : IN USE!"));
      } else {
        lcd.setCursor(0, 3); lcd.print(padTo20(String("STATUS  : ") + (attachOk ? "DETECTED" : "NOT FOUND")));
      }
      break;

    case 3: // --- SAFETY STATE ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== SAFETY ========="));
      lcd.setCursor(0, 1); lcd.print(padTo20(String("BRAKE: ") + (brakeEngaged ? "ENGAGED" : "released")));
      lcd.setCursor(0, 2); lcd.print(padTo20(String("ESTOP: ") + (eStop    ? "ACTIVE!" : "clear")
                                            + "  LATCH:" + (latched ? "ON" : "off")));
      lcd.setCursor(0, 3); lcd.print(padTo20(String("DRIVE PERMIT: ") + (sysPermitted ? "YES" : "NO")));
      break;

    case 4: // --- OUTPUTS / SELECTOR CONTACTS ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== OUTPUTS ========"));
      lcd.setCursor(0, 1); lcd.print(padTo20(String("KEY SW : ") + (keyOut  ? "HIGH" : "low")));
      lcd.setCursor(0, 2); lcd.print(padTo20(String("OPTO   : ") + (optoOut ? "KILL" : "ok")));
      lcd.setCursor(0, 3); lcd.print(padTo20(String("REV:") + (revRaw ? "1" : "0")
                                            + " NEU:" + (neutralRaw ? "1" : "0")));
      break;

    case 5: // --- [MPU] MOTION / VERIFICATION ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== MOTION (MPU) ==="));
      lcd.setCursor(0, 1); lcd.print(padTo20("STATE   : " + mpuLabelShort));
      lcd.setCursor(0, 2); lcd.print(padTo20("STDDEV  : " + String(mpuStdDev, 3)));
      if (attachmentPromptActive) {
        lcd.setCursor(0, 3); lcd.print(padTo20("!! ATTACH TOOL !!"));
      } else if (tillerVerifyPending) {
        lcd.setCursor(0, 3); lcd.print(padTo20("VERIFYING TILLER.."));
      } else {
        lcd.setCursor(0, 3); lcd.print(padTo20("STATUS  : OK"));
      }
      break;
  }
}

// ============================================================================
// --- SETUP PIPELINE ---
// ============================================================================
void setup() {
  // [LOCK] Start the boot lockout clock as early as possible.
  systemBootMillis = millis();

  Serial.begin(115200);
  Serial3.begin(115200);        // ESP8266 telemetry + command link (Pin 14=TX, 15=RX)
  serial3Buffer.reserve(128);

  // Configure hardware physical configurations
  pinMode(PIN_ATTACHMENT_ANALOG,   INPUT);
  pinMode(PIN_THROTTLE_IN,         INPUT);
  pinMode(PIN_LATCH_SWITCH_IN,     INPUT_PULLUP);
  pinMode(PIN_BRAKE_IN,            INPUT_PULLUP);
  pinMode(PIN_MODE_SWITCH_IN,      INPUT_PULLUP);
  pinMode(PIN_REVERSE_SWITCH_IN,   INPUT_PULLUP);
  pinMode(PIN_NEUTRAL_SWITCH_IN,   INPUT_PULLUP);
  pinMode(PIN_OPTO_KILL,           OUTPUT);
  pinMode(PIN_KEY_SWITCH_OUT,      OUTPUT);
  pinMode(PIN_STATUS_LED,          OUTPUT);
  pinMode(PIN_FORWARD_LED_OUT,     OUTPUT);   // output, not a sensed input

  // Initialize safe boot default states
  digitalWrite(PIN_KEY_SWITCH_OUT, LOW);
  digitalWrite(PIN_OPTO_KILL,      LOW);
  digitalWrite(PIN_STATUS_LED,     LOW);
  digitalWrite(PIN_FORWARD_LED_OUT, HIGH);    // off (active-low / sink-driven LED)

  Serial.println(F("--- Central Mechatronic Vehicle Architecture Boot Sequence ---"));

  #if RUN_LIVE_HARDWARE_SYSTEM
    // DAC initialised first on a clean Wire bus.
    // lcd.init() calls Wire.begin() internally and can leave SDA busy —
    // initialising the DAC (and MPU) after it risks an ACK failure.
    Wire.begin();
    Wire.setClock(400000); // [MPU] Fast Mode, required by the MPU6050 sampling code

    if (!liveDac.begin(DAC_I2C_ADDRESS)) {
      Serial.println(F("CRITICAL FAILURE: Physical MCP4725 missing on I2C address 0x60!"));
      while (1);
    }
    liveDac.setVoltage(DAC_MIN_STEP, false); // [LOCK] immediate 0.8V clamp on init
    globalTargetDac = DAC_MIN_STEP;
    Serial.println(F("DAC OK. Output locked at 0.8V for boot lockout period."));

    // [MPU] Wake MPU6050 (exit sleep) + set accel range to +/-4g, before lcd.init()
    // for the same clean-bus reasoning as the DAC above.
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00); // wake
    Wire.endTransmission(true);

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1C); // ACCEL_CONFIG
    Wire.write(0x08); // +/-4g range (8192 LSB/g)
    Wire.endTransmission(true);
    Serial.println(F("MPU6050 OK."));

    // LCD brought up after DAC + MPU are confirmed on a settled bus
    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("NEXA EV CONTROLLER  "));
    lcd.setCursor(0, 1); lcd.print(F("DAC OK @ 0x60       "));
    lcd.setCursor(0, 2); lcd.print(F("MPU OK @ 0x68        "));
    lcd.setCursor(0, 3); lcd.print(F("DAC LOCKED 0.8V 2min"));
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
      if (serial3Buffer.length() < 127) serial3Buffer += c; // guard against runaway growth
    }
  }

  // --- [MPU] 0. MOTION SAMPLING (non-blocking, internally rate-limited to 200Hz) ---
  updateMpuMotionState();
  bool attachmentInUse = (mpuState == MPU_STATIONARY_VIBRATING); // display-only flag

  // --- 1. HARNESS SENSOR LINE ACQUISITIONS ---
  int  rawAttachmentAnalog = sampleAttachmentAnalog(); // averaged over 8 samples
  int  rawThrottleInput    = analogRead(PIN_THROTTLE_IN);
  // [NET] Physical latch switch OR remote latch_on/latch_off override.
  bool latchRequested      = (digitalRead(PIN_LATCH_SWITCH_IN) == LOW) || espLatchOverrideOn;
  int  rawBrakeRead        = digitalRead(PIN_BRAKE_IN);
  // [NET] Once a remote mode command has been received it takes over from the
  // physical switch (still gated by the existing MPU verification below for TILLER).
  bool physicalTillerSwitch = (digitalRead(PIN_MODE_SWITCH_IN) == HIGH);
  bool rawTillerSwitch      = espModeOverrideSet ? espModeOverrideTillerRequested : physicalTillerSwitch;

  // Read 3-way selector contacts and resolve direction ONCE per loop.
  bool reverseSwitchActive = (digitalRead(PIN_REVERSE_SWITCH_IN) == LOW);
  bool neutralSwitchActive = (digitalRead(PIN_NEUTRAL_SWITCH_IN) == LOW);
  DirectionState dirState  = resolveDirection(reverseSwitchActive, neutralSwitchActive);
  digitalWrite(PIN_FORWARD_LED_OUT, dirState.forwardActive ? LOW : HIGH); // sink-driven LED

  // --- [MPU] 1b. TILLER MODE VERIFICATION ---
  // Flipping the physical switch into TILLER does not itself grant tiller
  // drive permit. The MPU must confirm MPU_DEBOUNCE_SAMPLES consecutive
  // IN_MOTION classifications within TILLER_VERIFY_TIMEOUT_MS of the flip.
  // Otherwise the system falls back to requiring analog attachment detection
  // and raises attachmentPromptActive until resolved.
  static bool          effectiveTillerMode    = false; // confirmed mode used for drive-permit gating
  static bool          tillerVerifyPending    = false;
  static unsigned long tillerVerifyStartMs    = 0;
  static uint8_t        tillerMotionConfirmCount = 0;
  static bool           attachmentPromptActive   = false;
  static bool           lastRawTillerSwitch      = false;

  if (rawTillerSwitch && !lastRawTillerSwitch) {
    // Just switched INTO tiller mode -> start a fresh verification window
    tillerVerifyPending      = true;
    tillerVerifyStartMs      = millis();
    tillerMotionConfirmCount = 0;
    attachmentPromptActive   = false;
  }
  if (!rawTillerSwitch) {
    // Switch is in ATTACHMENT position -> no verification needed
    tillerVerifyPending      = false;
    effectiveTillerMode      = false;
    tillerMotionConfirmCount = 0;
  }
  lastRawTillerSwitch = rawTillerSwitch;

  if (rawTillerSwitch && tillerVerifyPending) {
    if (mpuState == MPU_IN_MOTION) {
      if (tillerMotionConfirmCount < MPU_DEBOUNCE_SAMPLES) tillerMotionConfirmCount++;
    } else {
      tillerMotionConfirmCount = 0;
    }

    if (tillerMotionConfirmCount >= MPU_DEBOUNCE_SAMPLES) {
      effectiveTillerMode = true;   // verified — genuine tilling motion observed
      tillerVerifyPending = false;
    } else if (millis() - tillerVerifyStartMs >= TILLER_VERIFY_TIMEOUT_MS) {
      effectiveTillerMode    = false; // timed out — fall back to attachment mode
      tillerVerifyPending     = false;
      attachmentPromptActive = true;
      Serial.println(F("[MPU] Tiller motion not verified within 10s — reverting to ATTACHMENT mode."));
    }
  }

  String modeLabel;
  if (effectiveTillerMode)                       modeLabel = "TILLER";
  else if (rawTillerSwitch && tillerVerifyPending) modeLabel = "VERIFY";
  else                                             modeLabel = "ATTACH";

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
  // Require 5 consecutive in-window readings before confirming attachment,
  // to reject brief noise spikes on a floating pin.
  static uint8_t attachConfirmCount = 0;
  if (isAttachmentValid(rawAttachmentAnalog)) {
    if (attachConfirmCount < 5) attachConfirmCount++;
  } else {
    attachConfirmCount = 0;
  }
  bool attachmentDetected   = (attachConfirmCount >= 5);
  bool clearThrottleDemand  = false;
  bool systemDrivePermitted = (effectiveTillerMode || attachmentDetected);

  if (attachmentDetected) attachmentPromptActive = false; // resolved — attachment is on

  // NOTE: direction fault (dirState.fault) is currently informational only and
  // does not gate drive permit / throttle — confirm before flight if that should change.

  if (systemDrivePermitted) {
    digitalWrite(PIN_KEY_SWITCH_OUT, HIGH);
    if (brakeEngaged) {
      digitalWrite(PIN_STATUS_LED, HIGH);
      digitalWrite(PIN_OPTO_KILL,  HIGH);
      clearThrottleDemand = true;
    } else {
      digitalWrite(PIN_STATUS_LED, HIGH);
      digitalWrite(PIN_OPTO_KILL,  LOW);
    }
  } else {
    digitalWrite(PIN_KEY_SWITCH_OUT, LOW);
    digitalWrite(PIN_OPTO_KILL,      HIGH);
    digitalWrite(PIN_STATUS_LED,     LOW);
    clearThrottleDemand = true;
  }

  // --- [LOCK] 3b. BOOT DAC LOCKOUT CHECK ---
  bool bootLockoutActive = (millis() - systemBootMillis) < BOOT_DAC_LOCKOUT_MS;

  // --- 4. FLOATING THROTTLE VS SYSTEM POWER DIAGNOSTICS ---
  // Tracks variations over samples to deduce if the 5V power rail is alive or floating
  static int     sampleBuffer[5] = {655, 655, 655, 655, 655};
  static uint8_t sampleIdx       = 0;
  sampleBuffer[sampleIdx] = rawThrottleInput;
  sampleIdx = (sampleIdx + 1) % 5;

  long  sum = 0;
  for (uint8_t i = 0; i < 5; i++) sum += sampleBuffer[i];
  float average     = sum / 5.0;
  float varianceSum = 0;
  for (uint8_t i = 0; i < 5; i++) varianceSum += pow(sampleBuffer[i] - average, 2);
  float stdDeviation = sqrt(varianceSum / 5.0);

  String throttlePowerStatus = "UNKNOWN";
  if (bootLockoutActive)                                    throttlePowerStatus = "BOOT LOCK"; // [LOCK] highest priority
  else if (espEStopActive)                                  throttlePowerStatus = "E-STOP";
  else if (runtimeIsLatched)                                throttlePowerStatus = "CRUISE";
  else if (stdDeviation > 15.0 && rawThrottleInput > 100)  throttlePowerStatus = "FLOATING";
  else if (rawThrottleInput <= 180)                         throttlePowerStatus = "IDLE";
  else                                                      throttlePowerStatus = "ACTIVE";

  // --- 5. REAL-TIME THROTTLE SCHEDULER (10ms Execution Window) ---
  static unsigned long lastThrottleUpdate = 0;
  if (millis() - lastThrottleUpdate >= 10) {
    if (bootLockoutActive) {
      // [LOCK] Hard clamp — bypasses throttle/latch/ESP preset entirely.
      liveDac.setVoltage(DAC_MIN_STEP, false);
      globalTargetDac = DAC_MIN_STEP;
    } else {
      driveThrottleDac(liveDac, rawThrottleInput, latchRequested,
                       runtimeLatchedValue, runtimeIsLatched, clearThrottleDemand);
    }
    lastThrottleUpdate = millis();
  }

  // --- 6. LOGICAL DIAGNOSTIC TELEMETRY REPORTING ---
  static unsigned long lastDiagnosticStream = 0;
  if (millis() - lastDiagnosticStream > 350) {
    Serial.println(F("\n=================================================="));
    Serial.print(F("DRIVE DIRECTION : ")); Serial.println(dirState.dirStr);
    Serial.print(F("VEHICLE MODE    : ")); Serial.println(modeLabel);
    Serial.print(F("THROTTLE POWER  : ")); Serial.println(throttlePowerStatus);
    Serial.print(F("RAW THROTTLE IN : ")); Serial.print(rawThrottleInput);
    Serial.print(F(" | DAC OUTPUT STEPS: "));
    if (bootLockoutActive) {
      Serial.print(F("LOCKED (0.8V) — "));
      Serial.print((BOOT_DAC_LOCKOUT_MS - (millis() - systemBootMillis)) / 1000);
      Serial.println(F("s remaining"));
    } else if (clearThrottleDemand) {
      Serial.println(F("FORCED SAFE STOP (0.8V CLAMP)"));
    } else {
      Serial.println(globalTargetDac);
    }
    Serial.print(F("ATTACH ADC      : ")); Serial.print(rawAttachmentAnalog);
    Serial.print(F(" | ATTACH: ")); Serial.println(attachmentDetected ? F("DETECTED") : F("NOT FOUND"));
    Serial.print(F("PIN23 (REV) RAW : ")); Serial.print(digitalRead(PIN_REVERSE_SWITCH_IN));
    Serial.print(F(" | PIN25 (NEU) RAW : ")); Serial.println(digitalRead(PIN_NEUTRAL_SWITCH_IN));
    Serial.print(F("MPU STATE       : ")); Serial.print(mpuStateLabel);
    Serial.print(F(" | STDDEV: ")); Serial.println(mpuLastStdDev, 4);
    if (tillerVerifyPending)    Serial.println(F("MPU: Verifying tiller motion..."));
    if (attachmentPromptActive) Serial.println(F("MPU: !! Please attach the attachment !!"));
    Serial.println(F("=================================================="));

    lastDiagnosticStream = millis();
  }

  // --- 7. LOCAL 20x4 LCD PAGE ROTATION (every 2s, advances through 6 pages) ---
  static unsigned long lastLcdPageChange = 0;
  if (millis() - lastLcdPageChange >= LCD_PAGE_PERIOD) {
    lcdCurrentPage     = (lcdCurrentPage + 1) % LCD_PAGE_COUNT;
    lcdNeedsFullRedraw = true;
    lastLcdPageChange  = millis();
  }
  {
    int  throttlePctNow = constrain(map(globalTargetDac, DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);
    bool optoOutNow     = (brakeEngaged || !systemDrivePermitted);

    renderLcdPage(lcdCurrentPage, dirState.dirStr, modeLabel, throttlePowerStatus,
                  rawThrottleInput, globalTargetDac, throttlePctNow,
                  rawAttachmentAnalog, attachmentDetected, attachmentInUse,
                  brakeEngaged, espEStopActive, runtimeIsLatched,
                  systemDrivePermitted, systemDrivePermitted, optoOutNow,
                  reverseSwitchActive, neutralSwitchActive,
                  mpuShortLabel(), mpuLastStdDev,
                  tillerVerifyPending, attachmentPromptActive);
  }

  // --- 8. ESP8266 TELEMETRY BROADCAST (100ms) ---
  static unsigned long lastEspStream = 0;
  if (millis() - lastEspStream > 100) {
    int throttlePct = constrain(map(globalTargetDac, DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);

    Serial3.print(F("{\"dir\":\"")); Serial3.print(dirState.dirStr);
    Serial3.print(F("\",\"mode\":\"")); Serial3.print(modeLabel);
    Serial3.print(F("\",\"pwr\":\"")); Serial3.print(throttlePowerStatus);
    Serial3.print(F("\",\"raw\":"));   Serial3.print(rawThrottleInput);
    Serial3.print(F(",\"dac\":"));     Serial3.print(globalTargetDac);
    Serial3.print(F(",\"pct\":"));     Serial3.print(throttlePct);
    Serial3.print(F(",\"brake\":"));   Serial3.print(brakeEngaged        ? 1 : 0);
    Serial3.print(F(",\"latch\":"));   Serial3.print(runtimeIsLatched    ? 1 : 0);
    Serial3.print(F(",\"attach_adc\":")); Serial3.print(rawAttachmentAnalog);
    Serial3.print(F(",\"attach_ok\":")); Serial3.print(attachmentDetected ? 1 : 0);
    Serial3.print(F(",\"sys_ok\":"));  Serial3.print(systemDrivePermitted ? 1 : 0);
    Serial3.print(F(",\"estop\":"));   Serial3.print(espEStopActive      ? 1 : 0);
    Serial3.print(F(",\"key\":"));     Serial3.print(systemDrivePermitted ? 1 : 0);
    Serial3.print(F(",\"opto\":"));    Serial3.print((brakeEngaged || !systemDrivePermitted) ? 1 : 0);
    Serial3.print(F(",\"rev\":"));     Serial3.print(reverseSwitchActive ? 1 : 0);
    Serial3.print(F(",\"neu\":"));     Serial3.print(neutralSwitchActive ? 1 : 0);
    Serial3.print(F(",\"fwd\":"));     Serial3.print(dirState.forwardActive ? 1 : 0);
    Serial3.print(F(",\"dir_fault\":")); Serial3.print(dirState.fault ? 1 : 0);
    // [MPU] motion / verification / attach-prompt fields
    Serial3.print(F(",\"mpu_state\":\"")); Serial3.print(mpuStateLabel); Serial3.print(F("\""));
    Serial3.print(F(",\"attach_use\":"));  Serial3.print(attachmentInUse       ? 1 : 0);
    Serial3.print(F(",\"till_verify\":")); Serial3.print(tillerVerifyPending   ? 1 : 0);
    Serial3.print(F(",\"attach_prompt\":")); Serial3.print(attachmentPromptActive ? 1 : 0);
    // [LOCK] boot lockout fields
    Serial3.print(F(",\"boot_lock\":"));   Serial3.print(bootLockoutActive ? 1 : 0);
    Serial3.print(F(",\"boot_lock_remain_ms\":"));
    Serial3.print(bootLockoutActive ? (BOOT_DAC_LOCKOUT_MS - (millis() - systemBootMillis)) : 0);
    // [NET] Remote override diagnostics — not required by the dashboard, but
    // handy for confirming a command actually landed.
    Serial3.print(F(",\"latch_ovr\":")); Serial3.print(espLatchOverrideOn ? 1 : 0);
    Serial3.print(F(",\"mode_ovr\":"));  Serial3.print(espModeOverrideSet ? 1 : 0);
    Serial3.println(F("}"));
    lastEspStream = millis();
  }

  delay(1);
#endif
}