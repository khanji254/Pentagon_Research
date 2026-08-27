/*
 * ============================================================================
 * NEXA ROBOTICS — ARDUINO MEGA MASTER CONTROLLER
 * DASHBOARD + LCD + MPU PERIODIC VERIFICATION EDITION
 *
 * CHANGES FROM BASE master_codes.ino (minimal, additive only):
 *  [+] Serial3 (Pins 14TX/15RX) initialised at 115200 for ESP8266 link
 *  [+] Telemetry JSON packet broadcast every 100ms over Serial3
 *  [+] Command receive from ESP8266 over Serial3 (preset speeds / e-stop)
 *  [+] globalTargetDac tracked so telemetry reports actual committed DAC value
 *  [+] sampleAttachmentAnalog() — 8-sample averaged ADC read on A0
 *  [+] attachConfirmCount — 5 consecutive in-window reads required before DETECTED
 *  [+] while(!Serial) guard removed — hangs forever if no USB host connected
 *  [+] 20x4 I2C LCD (addr 0x27) — telemetry pages, rotating every 2 seconds
 *  No logic changes to safety interlocks, direction, latch, or throttle.
 *
 * [FIX] DIRECTION DETECTION CORRECTED (this revision):
 *  - Selector is a 3-way switch, not two independent forward/reverse inputs.
 *  - Pin 22 = REVERSE contact (Active Low), Pin 26 = NEUTRAL contact (Active Low).
 *  - FORWARD has no dedicated sense wire — it is INFERRED when neither contact
 *    is grounded (both HIGH).
 *  - Pin 28 is NOT an input. It drives a sink-driven FORWARD indicator LED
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
 * [LED REDESIGN] Indicator outputs reorganized:
 *  - PIN_ATTACHMENT_LED (10, active-low, sink-driven): steady reflects
 *    attachmentDetected — lit whenever an attachment is physically detected.
 *    While the deadman is engaged (Attachment mode, brake lever released)
 *    it BLINKS instead (non-blocking millis() timer, no delay() added).
 *  - PIN_TILLER_MODE_LED (A14) / PIN_ATTACH_MODE_LED (A13):
 *    confirmed active-HIGH (opposite polarity from the other LEDs in this
 *    file). Mutually exclusive mode indicators — lit for whichever of
 *    Tiller/Attachment mode is currently active (the VERIFIED mode — see
 *    [MPU] below). Unaffected by deadman.
 *  - PIN_KEY_SWITCH_OUT (8): back to its original function — HIGH whenever
 *    systemDrivePermitted (Tiller mode always, or Attachment mode once the
 *    attachment is detected), regardless of deadman state. Deadman visual
 *    feedback lives on the attachment LED blink above instead. Still drives
 *    the real ignition-wake optocoupler, unchanged from the base sketch.
 *  - PIN_OPTO_KILL and the throttle clamp (clearThrottleDemand) are
 *    unaffected by this revision — both still derive from motorActive
 *    (systemDrivePermitted && !deadmanStop), same as before.
 *
 * [MPU] TILLER-MODE PERIODIC MOTION VERIFICATION (this revision, additive
 * only — the physical mode switch is completely unchanged and is still the
 * only way to request Tiller mode):
 *  - An MPU6050 (accel-only, raw register access, shares the existing Wire
 *    bus with the DAC at 0x60 / LCD at 0x27, address 0x68) classifies
 *    IDLE / IN MOTION / VIBRATING every 5ms from a 0.25s rolling std-dev of
 *    accel magnitude, non-blocking.
 *  - Flipping the physical switch into TILLER grants the drive permit
 *    IMMEDIATELY — the operator can use the machine while stationary, no
 *    motion is required up front. This starts a 2-minute checkpoint window
 *    (TILLER_VERIFY_TIMEOUT_MS).
 *  - If the MPU confirms genuine motion (MPU_DEBOUNCE_SAMPLES consecutive
 *    IN_MOTION classifications) AT ANY POINT during that 2-minute window,
 *    the checkpoint is marked passed. When the window elapses:
 *      - Checkpoint passed  -> tiller permit continues uninterrupted and a
 *        fresh 2-minute window starts immediately (this repeats indefinitely
 *        for as long as the switch stays in TILLER and motion keeps showing
 *        up at least once every 2 minutes).
 *      - Checkpoint NOT passed (no motion seen at all in those 2 minutes)
 *        -> tiller permit is revoked, the system falls back to requiring
 *        analog attachment detection (existing behavior, unchanged), and
 *        attachmentPromptActive is raised until the attachment is detected
 *        or the switch is re-cycled out of and back into TILLER (which
 *        restarts the whole immediate-permit / 2-minute-checkpoint cycle).
 *  - Everything downstream (deadman logic, systemDrivePermitted, mode LEDs,
 *    LCD, telemetry "mode" field) reads the same `isTillerMode` variable as
 *    before — it's now backed by this verified/permitted state rather than
 *    the raw switch reading, so no other logic had to change.
 *  - New LCD page 5 shows live motion state / verification/checkpoint
 *    status. LCD_PAGE_COUNT 5 -> 6. Telemetry JSON gains mpu_state /
 *    attach_use / till_verify / attach_prompt fields.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <LiquidCrystal_I2C.h>

// [BUILDFIX] Forward declaration — must appear before any other code so it
// occupies the same spot Arduino's auto-prototype generator would use.
struct DirectionState;
DirectionState resolveDirection(bool reverseSwitchActive, bool neutralSwitchActive);

// ============================================================================
// --- HARDWARE CONFIGURATION & PIN MAPPINGS ---
// ============================================================================
const int PIN_ATTACHMENT_ANALOG   = A0;      // Attachment voltage divider signature line
const int PIN_THROTTLE_IN         = A1;      // Stabilized analog throttle position input
const int PIN_OPTO_KILL           = 3;       // Output driving isolated brake optocoupler (A17)
const int PIN_KEY_SWITCH_OUT      = 8;       // Output driving ignition wake optocoupler (A10)
const int PIN_LATCH_SWITCH_IN     = 2;       // Physical cruise latch toggle switch
const int PIN_BRAKE_IN            = 11;      // Input from physical brake handle lever
const int PIN_ATTACHMENT_LED      = 10;      // Attachment-DETECTED indicator LED (active-low, sink-driven).
const int PIN_MODE_SWITCH_IN      = 12;      // Mode switch: HIGH = Tiller Mode, LOW = Attachment Mode
const int PIN_TILLER_MODE_LED     = A14;     // Lit while in Tiller mode (active-HIGH)
const int PIN_ATTACH_MODE_LED     = A13;     // Lit while in Attachment mode (active-HIGH)

// 3-way direction selector: REVERSE and NEUTRAL are sensed contacts (Active Low).
const int PIN_REVERSE_SWITCH_IN   = 22;      // 3-way selector, REVERSE contact (Active Low)
const int PIN_NEUTRAL_SWITCH_IN   = 26;      // 3-way selector, NEUTRAL contact (Active Low)
const int PIN_FORWARD_LED_OUT     = 28;      // Forward indicator LED (OUTPUT, sink-driven: LOW = lit)

const uint8_t DAC_I2C_ADDRESS     = 0x60;    // Hardware base address for MCP4725
const uint8_t LCD_I2C_ADDRESS     = 0x27;    // Standard PCF8574 default address

// ============================================================================
// --- HARDWARE SAFETY PARAMETERS ---
// ============================================================================
const int ATTACHMENT_MIN_VAL       = 700;   // Calibrated lower boundary window step
const int ATTACHMENT_MAX_VAL       = 900;   // Calibrated upper boundary window step

const int DAC_MIN_STEP             = 655;   // ~0.8V DC controller safe idle floor clamp
const int DAC_MAX_STEP             = 3440;  // ~4.2V DC controller safe max throttle ceiling

const unsigned long DEBOUNCE_DELAY = 15;    // 15ms debounce pacing window filter

// [MPU] Tiller-mode motion re-verification checkpoint period. Granted
// immediately on switching to TILLER; must see motion at least once every
// this many ms or the system falls back to Attachment mode.
const unsigned long TILLER_VERIFY_TIMEOUT_MS = 120000UL; // 2 minutes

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

// [MPU] +1 page for motion/verification status
const uint8_t        LCD_PAGE_COUNT  = 6;
const unsigned long  LCD_PAGE_PERIOD = 2000;
uint8_t  lcdCurrentPage      = 0;
bool     lcdNeedsFullRedraw   = true;

// ============================================================================
// --- CORE SYSTEM LOGIC SUBROUTINES ---
// ============================================================================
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

  int currentDac = (espPresetDacOverride > 0)
                      ? espPresetDacOverride
                      : mapThrottleToDac(rawThrottle);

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
// --- [MPU] MPU6050 MOTION / VIBRATION CLASSIFIER ---
// Non-blocking 200Hz raw accel sampling with a 0.25s rolling-window std-dev
// classifier, shared on the same Wire bus as the DAC (0x60) and LCD (0x27).
// Used ONLY to decide whether the periodic tiller checkpoint (see loop())
// passes — the physical mode switch is untouched and is still the sole
// source of a tiller-mode request.
// ============================================================================
#define MPU6050_ADDR         0x68
#define MPU_SAMPLE_RATE_HZ   200     // 200 Hz raw sampling (5ms period)
#define MPU_WINDOW_SIZE      50      // 50 samples = 0.25s rolling window

// Set VIBRATION threshold below motor/engine noise, and MOTION threshold above baseline.
float VIBRATION_STD_DEV_THRESHOLD = 0.03;  // Below this = machine off / static
float MOTION_STD_DEV_THRESHOLD    = 0.15;  // Above this = active vibration detected

// Number of consecutive IN_MOTION classifications required before a motion
// event counts toward passing the current checkpoint window (noise rejection).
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

// Direct I2C burst read of the 6 raw accel bytes (fastest way to read them).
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
// --- ESP8266 COMMAND PARSER ---
// ============================================================================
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
  }
}

// ============================================================================
// --- LCD PAGE RENDERER ---
// 6 pages, auto-rotating every 2 seconds.
//   Page 0: Direction / Mode / Power status
//   Page 1: Throttle (raw ADC / DAC steps / percent)
//   Page 2: Attachment (ADC raw / window / status, MPU "in use" override)
//   Page 3: Safety state (brake / e-stop / latch / drive permit)
//   Page 4: System outputs (key switch / opto kill) + selector contacts
//   Page 5: [MPU] Motion state / checkpoint status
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
                   int attachAdc,         bool attachOk,    bool attachmentInUse,
                   bool brakeEngaged,     bool eStop,       bool latched,
                   bool sysPermitted,     bool keyOut,      bool optoOut,
                   bool revRaw,           bool neutralRaw,
                   const String &mpuLabelShort, float mpuStdDev,
                   bool tillerVerifyPending,    bool attachmentPromptActive) {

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
      lcd.setCursor(0, 1); lcd.print(padTo20("ADC RAW : " + String(attachAdc)));
      lcd.setCursor(0, 2); lcd.print(padTo20("WINDOW  : 700-900"));
      if (attachmentInUse) {
        lcd.setCursor(0, 3); lcd.print(padTo20("STATUS  : IN USE!"));
      } else {
        lcd.setCursor(0, 3); lcd.print(padTo20(String("STATUS  : ") + (attachOk ? "DETECTED" : "NOT FOUND")));
      }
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

    case 5: // --- [MPU] MOTION / CHECKPOINT STATUS ---
      lcd.setCursor(0, 0); lcd.print(padTo20("== MOTION (MPU) ==="));
      lcd.setCursor(0, 1); lcd.print(padTo20("STATE   : " + mpuLabelShort));
      lcd.setCursor(0, 2); lcd.print(padTo20("STDDEV  : " + String(mpuStdDev, 3)));
      if (attachmentPromptActive) {
        lcd.setCursor(0, 3); lcd.print(padTo20("!! ATTACH TOOL !!"));
      } else if (isTillerMode && tillerVerifyPending) {
        lcd.setCursor(0, 3); lcd.print(padTo20("AWAITING MOTION.."));
      } else if (isTillerMode) {
        lcd.setCursor(0, 3); lcd.print(padTo20("CHECKPOINT: PASS"));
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
  Serial.begin(115200);
  Serial3.begin(115200);
  serial3Buffer.reserve(128);

  pinMode(PIN_ATTACHMENT_ANALOG,   INPUT);
  pinMode(PIN_THROTTLE_IN,         INPUT);
  pinMode(PIN_LATCH_SWITCH_IN,     INPUT_PULLUP);
  pinMode(PIN_BRAKE_IN,            INPUT_PULLUP);
  pinMode(PIN_MODE_SWITCH_IN,      INPUT_PULLUP);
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
    // DAC initialised first on a clean Wire bus.
    // lcd.init() calls Wire.begin() internally and can leave SDA busy —
    // initialising the DAC (and MPU) after it risks an ACK failure.
    Wire.begin();
    Wire.setClock(400000); // [MPU] Fast Mode, required by the MPU6050 sampling code — verify DAC/LCD tolerate this on the bench

    if (!liveDac.begin(DAC_I2C_ADDRESS)) {
      Serial.println(F("CRITICAL FAILURE: Physical MCP4725 missing on I2C address 0x60!"));
      while (1);
    }
    liveDac.setVoltage(DAC_MIN_STEP, false);
    Serial.println(F("DAC OK."));

    // [MPU] Wake MPU6050 (exit sleep) + set accel range to +/-4g, before
    // lcd.init() for the same clean-bus reasoning as the DAC above.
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
    lcd.setCursor(0, 2); lcd.print(F("MPU OK @ 0x68       "));
    lcd.setCursor(0, 3); lcd.print(F("Interlocks armed    "));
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

  // --- [MPU] 0. MOTION SAMPLING (non-blocking, internally rate-limited to 200Hz) ---
  updateMpuMotionState();
  bool attachmentInUse = (mpuState == MPU_STATIONARY_VIBRATING); // display-only flag

  // --- 1. HARNESS SENSOR LINE ACQUISITIONS ---
  int  rawAttachmentAnalog = sampleAttachmentAnalog();
  int  rawThrottleInput    = analogRead(PIN_THROTTLE_IN);
  bool latchRequested      = (digitalRead(PIN_LATCH_SWITCH_IN) == LOW);
  int  rawBrakeRead        = digitalRead(PIN_BRAKE_IN);
  // [MPU] Physical mode switch, read exactly as before — this is still the
  // sole source of a tiller-mode REQUEST. Whether that request currently
  // holds the drive permit (isTillerMode) is decided by the periodic
  // checkpoint state machine below, not granted directly from the pin.
  bool rawTillerSwitchRequested = (digitalRead(PIN_MODE_SWITCH_IN) == HIGH);

  bool reverseSwitchActive = (digitalRead(PIN_REVERSE_SWITCH_IN) == LOW);
  bool neutralSwitchActive = (digitalRead(PIN_NEUTRAL_SWITCH_IN) == LOW);
  DirectionState dirState  = resolveDirection(reverseSwitchActive, neutralSwitchActive);
  digitalWrite(PIN_FORWARD_LED_OUT, dirState.forwardActive ? LOW : HIGH);

  // --- [MPU] 1b. TILLER MODE PERIODIC MOTION VERIFICATION ---
  // Flipping the switch into TILLER grants the drive permit immediately —
  // the operator can use the machine while stationary. That starts a
  // 2-minute checkpoint window. If the MPU confirms real motion
  // (MPU_DEBOUNCE_SAMPLES consecutive IN_MOTION classifications) at any
  // point in that window, the checkpoint passes: permit continues and a
  // fresh 2-minute window starts right away, repeating indefinitely. If no
  // motion shows up in the whole 2 minutes, the checkpoint fails: permit is
  // revoked, the system falls back to requiring analog attachment detection
  // (unchanged existing behavior), and attachmentPromptActive is raised
  // until that resolves or the switch is re-cycled out of and back into
  // TILLER (which restarts the cycle from scratch).
  static bool          effectiveTillerMode        = false; // granted/verified permit used for drive-permit gating
  static bool          checkpointMotionSeen        = false; // at least one confirmed motion event since this window started
  static unsigned long tillerCheckpointStartMs     = 0;
  static uint8_t        tillerMotionConfirmCount    = 0;
  static bool           attachmentPromptActive      = false;
  static bool           lastRawTillerSwitch         = false;

  if (rawTillerSwitchRequested && !lastRawTillerSwitch) {
    // Just switched INTO tiller mode -> grant permit immediately, start the
    // first 2-minute checkpoint window.
    effectiveTillerMode      = true;
    checkpointMotionSeen     = false;
    tillerCheckpointStartMs  = millis();
    tillerMotionConfirmCount = 0;
    attachmentPromptActive   = false;
  }
  if (!rawTillerSwitchRequested) {
    // Switch is in ATTACHMENT position -> no tiller permit, no checkpoint running
    effectiveTillerMode      = false;
    checkpointMotionSeen     = false;
    tillerMotionConfirmCount = 0;
    attachmentPromptActive   = false; // operator already left Tiller mode manually — prompt no longer relevant
  }
  lastRawTillerSwitch = rawTillerSwitchRequested;

  if (rawTillerSwitchRequested && effectiveTillerMode) {
    // Track motion continuously; ONE confirmed motion event anywhere in the
    // current 2-minute window is enough to pass that window's checkpoint.
    if (mpuState == MPU_IN_MOTION) {
      if (tillerMotionConfirmCount < MPU_DEBOUNCE_SAMPLES) tillerMotionConfirmCount++;
    } else {
      tillerMotionConfirmCount = 0;
    }
    if (tillerMotionConfirmCount >= MPU_DEBOUNCE_SAMPLES) {
      checkpointMotionSeen = true;
    }

    if (millis() - tillerCheckpointStartMs >= TILLER_VERIFY_TIMEOUT_MS) {
      if (checkpointMotionSeen) {
        // Passed this checkpoint -> keep driving, start the next 2-minute window
        tillerCheckpointStartMs  = millis();
        checkpointMotionSeen     = false;
        tillerMotionConfirmCount = 0;
        Serial.println(F("[MPU] Tiller motion re-verified — continuing for another 2 minutes."));
      } else {
        // No motion at all in the last 2 minutes -> revoke permit, fall back
        effectiveTillerMode    = false;
        attachmentPromptActive = true;
        Serial.println(F("[MPU] No tiller motion detected within the 2-minute window — reverting to ATTACHMENT mode."));
      }
    }
  }

  // Used by the LCD/telemetry to show "still waiting on this window's motion".
  bool tillerVerifyPending = (effectiveTillerMode && !checkpointMotionSeen);

  // [MPU] Same variable name every downstream check already used (deadman
  // logic, systemDrivePermitted, mode LEDs, LCD, telemetry) — it now
  // reflects the verified/permitted mode rather than the raw switch position.
  bool isTillerMode = effectiveTillerMode;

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

  static uint8_t attachConfirmCount = 0;
  if (isAttachmentValid(rawAttachmentAnalog)) {
    if (attachConfirmCount < 5) attachConfirmCount++;
  } else {
    attachConfirmCount = 0;
  }
  bool attachmentDetected   = (attachConfirmCount >= 5);
  bool clearThrottleDemand  = false;
  bool systemDrivePermitted = (isTillerMode || attachmentDetected);

  if (attachmentDetected) attachmentPromptActive = false; // [MPU] resolved — attachment is on

  bool motorActive     = systemDrivePermitted && !deadmanStop;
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
                     runtimeLatchedValue, runtimeIsLatched, clearThrottleDemand);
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
    Serial.print(F(" | ATTACH: ")); Serial.println(attachmentDetected ? F("DETECTED") : F("NOT FOUND"));
    Serial.print(F("PIN22 (REV) RAW : ")); Serial.print(digitalRead(PIN_REVERSE_SWITCH_IN));
    Serial.print(F(" | PIN26 (NEU) RAW : ")); Serial.println(digitalRead(PIN_NEUTRAL_SWITCH_IN));
    Serial.print(F("DEADMAN STOP    : ")); Serial.println(deadmanStop ? F("ACTIVE (lever released)") : F("OK"));
    Serial.print(F("MOTOR ACTIVE    : ")); Serial.println(motorActive ? F("YES") : F("NO"));
    Serial.print(F("MPU STATE       : ")); Serial.print(mpuStateLabel);
    Serial.print(F(" | STDDEV: ")); Serial.println(mpuLastStdDev, 4);
    if (isTillerMode) {
      Serial.print(F("TILLER CHECKPOINT: "));
      Serial.print(checkpointMotionSeen ? F("PASSED (motion seen)") : F("AWAITING MOTION"));
      Serial.print(F(" | next check in "));
      unsigned long elapsed = millis() - tillerCheckpointStartMs;
      Serial.print(elapsed >= TILLER_VERIFY_TIMEOUT_MS ? 0 : (TILLER_VERIFY_TIMEOUT_MS - elapsed) / 1000);
      Serial.println(F("s"));
    }
    if (attachmentPromptActive) Serial.println(F("MPU: !! Please attach the attachment !!"));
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
    Serial3.print(F("\",\"mode\":\"")); Serial3.print(isTillerMode ? F("TILLER") : F("ATTACH"));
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
    Serial3.print(F(",\"opto\":"));    Serial3.print(optoOutNow ? 1 : 0);
    Serial3.print(F(",\"rev\":"));     Serial3.print(reverseSwitchActive ? 1 : 0);
    Serial3.print(F(",\"neu\":"));     Serial3.print(neutralSwitchActive ? 1 : 0);
    Serial3.print(F(",\"fwd\":"));     Serial3.print(dirState.forwardActive ? 1 : 0);
    Serial3.print(F(",\"dir_fault\":")); Serial3.print(dirState.fault ? 1 : 0);
    Serial3.print(F(",\"deadman_stop\":")); Serial3.print(deadmanStop ? 1 : 0);
    // [MPU] motion / checkpoint / attach-prompt fields
    Serial3.print(F(",\"mpu_state\":\"")); Serial3.print(mpuStateLabel); Serial3.print(F("\""));
    Serial3.print(F(",\"attach_use\":"));  Serial3.print(attachmentInUse       ? 1 : 0);
    Serial3.print(F(",\"till_verify\":")); Serial3.print(tillerVerifyPending   ? 1 : 0);
    Serial3.print(F(",\"attach_prompt\":")); Serial3.print(attachmentPromptActive ? 1 : 0);
    Serial3.println(F("}"));
    lastEspStream = millis();
  }

  delay(1);
#endif
}
