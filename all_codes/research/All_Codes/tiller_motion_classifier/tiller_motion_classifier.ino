/*
  MPU6050 Motion / Vibration / Shock Classifier — Arduino Mega
  ==============================================================
  Target: electric tilling farm tool (also drives other attachments via
  same motor/PTO). Classifies mechanical state into:

      STATE_STATIONARY_NO_VIBRATION   tool off / at rest
      STATE_STATIONARY_LOW_VIBRATION  motor/PTO running, tool not moving
                                       (idling, or powering an attachment
                                       while planted in one spot)
      STATE_MOVING_HIGH_VIBRATION     actively tilling/moving — INCLUDES
                                       turns (yaw-rate spikes are folded
                                       into "moving", not treated as a
                                       separate condition)
      STATE_SHOCK                     sudden transient (rock strike, drop,
                                       impact) — pulled out BEFORE it can
                                       contaminate the vibration/motion
                                       averages above

  --------------------------------------------------------------
  BUILD THE PROFILE FIRST — READ THIS BEFORE TRUSTING THRESHOLDS
  --------------------------------------------------------------
  The four thresholds under "TUNABLE THRESHOLDS" below are starting
  guesses, not measurements of your machine. Set CALIBRATION_MODE to 1,
  upload, open Serial Monitor at 115200 baud, and run the tool through
  each real condition for ~30s while it prints:

      t_ms, rms_g, jerk_g_per_s, dir_linear_g, dir_yaw_dps

  Do this for, at minimum:
    1. Powered off / fully at rest           -> sets your "none" floor
    2. Powered on, PTO/motor running, planted -> sets your "low" ceiling
    3. Actively tilling forward, straight     -> sets "high" + linear dir
    4. Actively tilling through a turn        -> confirms yaw picks it up
    5. Deliberately strike the frame (rock sim)-> sets your jerk threshold

  Copy the observed value clusters into the threshold constants, set
  CALIBRATION_MODE back to 0, re-upload. That's your profile.

  --------------------------------------------------------------
  WHY SHOCK vs. VIBRATION ISN'T AN AMPLITUDE DISTINCTION
  --------------------------------------------------------------
  A shock and a burst of tilling vibration can hit similar peak g. They're
  told apart by RATE OF CHANGE (jerk) plus DURATION: a shock rises and
  falls fast (< shockMaxDurationMs); sustained vibration holds elevated
  for the full analysis window regardless of how jagged it looks inside
  that window (RMS absorbs the "varying amplitude" naturally). If a jerk
  spike persists past shockMaxDurationMs, it's re-classified as vibration
  instead — a real impact decays quickly; something that doesn't decay
  isn't an impact.

  --------------------------------------------------------------
  WIRING
  --------------------------------------------------------------
  MPU6050    Arduino Mega
  VCC    ->  5V (module has onboard 3.3V regulator) or 3.3V if bare chip
  GND    ->  GND
  SCL    ->  SCL (pin 21)
  SDA    ->  SDA (pin 20)
  AD0    ->  GND (address 0x68) — tie high for 0x69 if you have 2 sensors
*/

#include <Wire.h>

// ==========================================================================
// COMPILE-TIME MODE
// ==========================================================================
#define CALIBRATION_MODE 0   // 1 = stream raw features for profiling, 0 = classify

// ==========================================================================
// MOUNTING ASSUMPTIONS — ADJUST TO YOUR ACTUAL ORIENTATION
// ==========================================================================
// Which accelerometer axis points along the direction of travel (forward
// push/drag when tilling). 0=X, 1=Y, 2=Z.
const uint8_t FORWARD_AXIS = 0;
// Which gyro axis is yaw (rotation about the vertical, i.e. what spikes
// during a turn). 0=X, 1=Y, 2=Z. On a flat-mounted board this is usually Z.
const uint8_t YAW_AXIS = 2;

// ==========================================================================
// TUNABLE THRESHOLDS — fill these in from CALIBRATION_MODE data
// ==========================================================================
const float NO_VIBRATION_G       = 0.02f;  // RMS below this = "none"
const float LOW_VIBRATION_G      = 0.08f;  // RMS below this (and above above) = "low"
                                             // RMS >= this = "high"

const float DIRECTION_LINEAR_G   = 0.05f;  // sustained mean forward-axis accel bias
const float DIRECTION_YAW_DPS    = 10.0f;  // sustained mean yaw rate (catches turns)

const float SHOCK_JERK_G_PER_S   = 25.0f;  // rate-of-change of |linear accel|
const float SHOCK_MIN_PEAK_G     = 0.5f;   // also require an absolute peak
const uint16_t SHOCK_MAX_DURATION_MS = 250; // longer than this -> not a shock
const uint16_t SHOCK_LATCH_MS        = 300; // how long STATE_SHOCK is held/reported

const float GRAVITY_FILTER_ALPHA = 0.98f;  // gravity low-pass smoothing (0-1, higher = slower)

// ==========================================================================
// TIMING
// ==========================================================================
const uint16_t SAMPLE_RATE_HZ   = 100;
const uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ;

const float WINDOW_SECONDS   = 0.5f;   // RMS analysis window
const float SUSTAIN_SECONDS  = 1.5f;   // how long a class must hold before we commit

const uint16_t WINDOW_SAMPLES  = (uint16_t)(WINDOW_SECONDS * SAMPLE_RATE_HZ);        // 50
const uint8_t  SUSTAIN_WINDOWS = (uint8_t)max(1.0f, round(SUSTAIN_SECONDS / WINDOW_SECONDS)); // 3

// ==========================================================================
// MPU6050 REGISTERS / SCALE
// ==========================================================================
const uint8_t MPU_ADDR = 0x68;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_GYRO_XOUT_H  = 0x43;

const float ACCEL_SCALE = 8192.0f;  // LSB/g at +/-4g
const float GYRO_SCALE  = 65.5f;    // LSB/(deg/s) at +/-500 dps

// ==========================================================================
// STATE
// ==========================================================================
enum MotionState : uint8_t {
  STATE_STATIONARY_NO_VIBRATION,
  STATE_STATIONARY_LOW_VIBRATION,
  STATE_MOVING_HIGH_VIBRATION,
  STATE_SHOCK,
  STATE_UNSETTLED
};

const char* stateName(MotionState s) {
  switch (s) {
    case STATE_STATIONARY_NO_VIBRATION:  return "STATIONARY_NO_VIBRATION";
    case STATE_STATIONARY_LOW_VIBRATION: return "STATIONARY_LOW_VIBRATION";
    case STATE_MOVING_HIGH_VIBRATION:    return "MOVING_HIGH_VIBRATION";
    case STATE_SHOCK:                    return "SHOCK";
    default:                             return "UNSETTLED";
  }
}

MotionState currentState = STATE_UNSETTLED;

// ---- calibration (gyro bias, initial gravity estimate) ----
float gyroBias[3]  = {0, 0, 0};
float gravityEst[3] = {0, 0, 0};

// ---- rolling window buffers (fixed-size ring buffers, no dynamic alloc) ----
float magWindow[WINDOW_SAMPLES];
float dirLinWindow[WINDOW_SAMPLES];
float dirYawWindow[WINDOW_SAMPLES];
uint16_t windowIndex = 0;
uint16_t windowFill = 0;   // counts up to WINDOW_SAMPLES once, then stays full

// ---- sustain (debounce) history: 0=none/low/high magnitude class, bool directional ----
uint8_t classHistory[SUSTAIN_WINDOWS];
bool dirHistory[SUSTAIN_WINDOWS];
uint8_t historyFill = 0;
uint8_t historyIndex = 0;

// ---- shock tracking ----
float prevMag = 0.0f;
unsigned long prevSampleMicros = 0;
unsigned long shockEpisodeStartMs = 0;
bool inShockEpisode = false;
unsigned long shockLatchUntilMs = 0;

// ==========================================================================
// LOW-LEVEL I2C
// ==========================================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t mpuReadWord(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU_ADDR, 2, true);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val;
}

void mpuInit() {
  mpuWrite(REG_PWR_MGMT_1, 0x00);   // wake up
  delay(50);
  mpuWrite(REG_CONFIG, 0x03);        // DLPF ~44Hz accel / 42Hz gyro
  uint16_t gyroInternalRateHz = 1000; // when DLPF enabled
  uint8_t divider = (uint8_t)max(0, (int)round((float)gyroInternalRateHz / SAMPLE_RATE_HZ) - 1);
  mpuWrite(REG_SMPLRT_DIV, divider);
  mpuWrite(REG_GYRO_CONFIG, 0x08);   // +/-500 dps
  mpuWrite(REG_ACCEL_CONFIG, 0x08);  // +/-4g
}

void mpuReadRaw(float accelG[3], float gyroDps[3]) {
  accelG[0] = mpuReadWord(REG_ACCEL_XOUT_H)     / ACCEL_SCALE;
  accelG[1] = mpuReadWord(REG_ACCEL_XOUT_H + 2) / ACCEL_SCALE;
  accelG[2] = mpuReadWord(REG_ACCEL_XOUT_H + 4) / ACCEL_SCALE;
  gyroDps[0] = mpuReadWord(REG_GYRO_XOUT_H)     / GYRO_SCALE;
  gyroDps[1] = mpuReadWord(REG_GYRO_XOUT_H + 2) / GYRO_SCALE;
  gyroDps[2] = mpuReadWord(REG_GYRO_XOUT_H + 4) / GYRO_SCALE;
}

// ==========================================================================
// CALIBRATION — sensor must be still and powered-off/idle at boot
// ==========================================================================
void calibrate() {
  Serial.println(F("Calibrating... keep tool still and OFF for ~4 seconds."));
  const uint16_t samples = 400;
  double sums[6] = {0, 0, 0, 0, 0, 0};
  for (uint16_t i = 0; i < samples; i++) {
    float a[3], g[3];
    mpuReadRaw(a, g);
    for (uint8_t k = 0; k < 3; k++) { sums[k] += a[k]; sums[k + 3] += g[k]; }
    delay(1000 / SAMPLE_RATE_HZ);
  }
  for (uint8_t k = 0; k < 3; k++) {
    gravityEst[k] = sums[k] / samples;      // starting gravity vector estimate
    gyroBias[k]   = sums[k + 3] / samples;  // gyro should read ~0 dps at rest
  }
  Serial.println(F("Calibration done."));
}

// ==========================================================================
// CLASSIFICATION HELPERS
// ==========================================================================
float rmsOf(float* buf, uint16_t n) {
  if (n == 0) return 0.0f;
  double sumSq = 0;
  for (uint16_t i = 0; i < n; i++) sumSq += (double)buf[i] * buf[i];
  return sqrt(sumSq / n);
}

float meanOf(float* buf, uint16_t n) {
  if (n == 0) return 0.0f;
  double s = 0;
  for (uint16_t i = 0; i < n; i++) s += buf[i];
  return s / n;
}

uint8_t magnitudeClass(float rmsG) {
  if (rmsG < NO_VIBRATION_G) return 0;   // none
  if (rmsG < LOW_VIBRATION_G) return 1;  // low
  return 2;                               // high
}

bool allHistorySame(uint8_t* hist, uint8_t n, uint8_t value) {
  if (n < SUSTAIN_WINDOWS) return false;
  for (uint8_t i = 0; i < SUSTAIN_WINDOWS; i++) if (hist[i] != value) return false;
  return true;
}

bool allHistoryTrue(bool* hist, uint8_t n, bool expect) {
  if (n < SUSTAIN_WINDOWS) return false;
  for (uint8_t i = 0; i < SUSTAIN_WINDOWS; i++) if (hist[i] != expect) return false;
  return true;
}

void setState(MotionState s) {
  if (s != currentState) {
    currentState = s;
    Serial.print(F("STATE -> "));
    Serial.println(stateName(s));
  }
}

// ==========================================================================
// SETUP / LOOP
// ==========================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
  Wire.setClock(400000);
  mpuInit();
  calibrate();

#if CALIBRATION_MODE
  Serial.println(F("t_ms,rms_g,jerk_g_per_s,dir_linear_g,dir_yaw_dps"));
#else
  Serial.println(F("Classifier running."));
#endif

  prevSampleMicros = micros();
}

void loop() {
  unsigned long now = micros();
  if (now - prevSampleMicros < SAMPLE_PERIOD_US) return;  // simple fixed-rate scheduler
  prevSampleMicros += SAMPLE_PERIOD_US;

  float accelG[3], gyroDps[3];
  mpuReadRaw(accelG, gyroDps);
  for (uint8_t k = 0; k < 3; k++) gyroDps[k] -= gyroBias[k];

  // ---- gravity removal (per-axis low-pass) ----
  float linear[3];
  for (uint8_t k = 0; k < 3; k++) {
    gravityEst[k] = GRAVITY_FILTER_ALPHA * gravityEst[k] + (1 - GRAVITY_FILTER_ALPHA) * accelG[k];
    linear[k] = accelG[k] - gravityEst[k];
  }
  float mag = sqrt(linear[0] * linear[0] + linear[1] * linear[1] + linear[2] * linear[2]);

  // ---- shock check: every sample, via jerk on the magnitude ----
  unsigned long nowMs = millis();
  float dtSec = SAMPLE_PERIOD_US / 1000000.0f;
  float jerk = fabs(mag - prevMag) / dtSec;
  bool elevated = (jerk >= SHOCK_JERK_G_PER_S) && (mag >= SHOCK_MIN_PEAK_G);

#if CALIBRATION_MODE
  // In calibration mode we still want jerk visibility even though we're
  // not acting on the shock/classification logic below.
  Serial.print(nowMs); Serial.print(',');
#endif

  if (elevated) {
    if (!inShockEpisode) { inShockEpisode = true; shockEpisodeStartMs = nowMs; }
    unsigned long episodeDurationMs = nowMs - shockEpisodeStartMs;
    if (episodeDurationMs <= SHOCK_MAX_DURATION_MS) {
      shockLatchUntilMs = nowMs + SHOCK_LATCH_MS;
#if !CALIBRATION_MODE
      setState(STATE_SHOCK);
#endif
    }
    // else: elevated too long to be a shock -> falls through to normal
    // classification below instead (handled naturally since we don't
    // 'continue' here).
  } else {
    inShockEpisode = false;
  }
  prevMag = mag;

  bool inShockLatch = (nowMs < shockLatchUntilMs);

#if CALIBRATION_MODE
  // Stream raw features for profiling and skip classification entirely.
  Serial.print(mag, 4); Serial.print(',');
  Serial.print(jerk, 2); Serial.print(',');
  Serial.print(linear[FORWARD_AXIS], 4); Serial.print(',');
  Serial.println(gyroDps[YAW_AXIS], 2);
  return;
#endif

  if (inShockLatch) {
    // Skip feeding this noisy transient into the sustained-vibration /
    // direction window buffers so a shock doesn't get smeared into the
    // "high vibration" baseline afterward.
    return;
  }

  // ---- feed windows ----
  magWindow[windowIndex] = mag;
  dirLinWindow[windowIndex] = linear[FORWARD_AXIS];
  dirYawWindow[windowIndex] = gyroDps[YAW_AXIS];
  windowIndex = (windowIndex + 1) % WINDOW_SAMPLES;
  if (windowFill < WINDOW_SAMPLES) windowFill++;

  if (windowFill < WINDOW_SAMPLES) return;  // window not full yet

  // Window just completed a full cycle back to index 0 -> evaluate once
  // per window, not once per sample.
  if (windowIndex != 0) return;

  float rmsG = rmsOf(magWindow, WINDOW_SAMPLES);
  float dirLinMean = meanOf(dirLinWindow, WINDOW_SAMPLES);
  float dirYawMean = meanOf(dirYawWindow, WINDOW_SAMPLES);

  // "Moving" fires on EITHER a sustained forward-axis accel bias OR a
  // sustained yaw rate -- this is what folds turns into "moving" instead
  // of treating them as a separate/anomalous condition.
  bool directional = (fabs(dirLinMean) >= DIRECTION_LINEAR_G) ||
                      (fabs(dirYawMean) >= DIRECTION_YAW_DPS);

  uint8_t mclass = magnitudeClass(rmsG);

  classHistory[historyIndex] = mclass;
  dirHistory[historyIndex] = directional;
  historyIndex = (historyIndex + 1) % SUSTAIN_WINDOWS;
  if (historyFill < SUSTAIN_WINDOWS) historyFill++;

  if (allHistorySame(classHistory, historyFill, 0) && allHistoryTrue(dirHistory, historyFill, false)) {
    setState(STATE_STATIONARY_NO_VIBRATION);
  } else if (allHistorySame(classHistory, historyFill, 1) && allHistoryTrue(dirHistory, historyFill, false)) {
    setState(STATE_STATIONARY_LOW_VIBRATION);
  } else if (mclass == 2 && directional) {
    setState(STATE_MOVING_HIGH_VIBRATION);
  } else {
    setState(STATE_UNSETTLED);
  }
}
