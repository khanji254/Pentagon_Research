#include <Arduino.h>

// ---------------------------------------------------------------------------
// SIMULATION CONFIG
// ---------------------------------------------------------------------------
const unsigned long TELEMETRY_PERIOD_MS = 100;
const unsigned long BOOT_LOCK_MS = 10000UL;

const int DAC_MIN_STEP = 655;
const int DAC_MAX_STEP = 3440;

bool estopActive = false;

unsigned long bootStartedMs = 0;
unsigned long lastTelemetryMs = 0;
unsigned long telemetrySeq = 0;

struct DirectionState {
  const char* dirStr;
  bool forwardActive;
  bool reverseSwitchActive;
  bool neutralSwitchActive;
  bool fault;
};

static int clampInt(int value, int lo, int hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

static int mapThrottleToDac(int raw) {
  long mapped = map(raw, 170, 860, DAC_MIN_STEP, DAC_MAX_STEP);
  return clampInt((int)mapped, DAC_MIN_STEP, DAC_MAX_STEP);
}

static DirectionState resolveDirection(bool reverseSwitchActive, bool neutralSwitchActive) {
  DirectionState d;
  d.reverseSwitchActive = reverseSwitchActive;
  d.neutralSwitchActive = neutralSwitchActive;
  d.fault = false;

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

static int simulatedRawThrottle(unsigned long nowMs) {
  unsigned long phase = nowMs % 14000UL;
  if (phase < 7000UL) {
    return 170 + (int)((phase * 690UL) / 7000UL);
  }
  return 860 - (int)(((phase - 7000UL) * 690UL) / 7000UL);
}

static int simulatedAttachmentAnalog(unsigned long nowMs, bool attachmentDetected) {
  unsigned long phase = nowMs % 16000UL;
  if (attachmentDetected) {
    return 760 + (int)(30 * sin(nowMs / 500.0));
  }
  if (phase < 4000UL) return 120;
  if (phase < 8000UL) return 820;
  return 90;
}

static bool simulatedBrakeEngaged(unsigned long nowMs, bool isTillerMode) {
  if (isTillerMode) return false;
  return ((nowMs / 2500UL) % 2UL) == 0;
}

static void simulateSelector(unsigned long nowMs, bool &reverseSwitchActive, bool &neutralSwitchActive) {
  unsigned long phase = (nowMs / 4000UL) % 4UL;
  reverseSwitchActive = false;
  neutralSwitchActive = false;

  if (phase == 1) {
    reverseSwitchActive = true;
  } else if (phase == 2) {
    neutralSwitchActive = true;
  } else if (phase == 3) {
    reverseSwitchActive = true;
    neutralSwitchActive = true;
  }
}

static const char* simulatedMpuState(unsigned long nowMs) {
  unsigned long phase = (nowMs / 3000UL) % 3UL;
  switch (phase) {
    case 0: return "STATIONARY";
    case 1: return "MOVING";
    default: return "VIBRATING";
  }
}

static void parseCommand(const String &line) {
  if (!line.startsWith("{") || !line.endsWith("}")) return;

  if (line.indexOf("\"debug\"") != -1) {
    Serial.print(F("[ESP DBG] "));
    Serial.println(line);
    return;
  }

  if (line.indexOf("\"cmd\"") == -1) return;

  if (line.indexOf("\"estop\"") != -1) {
    estopActive = true;
    Serial.println(F("[SIM CMD] E-STOP ACTIVATED"));
    return;
  }

  if (line.indexOf("\"clear\"") != -1) {
    estopActive = false;
    Serial.println(F("[SIM CMD] CLEAR / RESUME"));
    return;
  }
}

void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);

  bootStartedMs = millis();
  Serial.println(F("MAKINI Mega simulator ready (serial-only)"));
}

void loop() {
  static String serial3Buffer;
  while (Serial3.available()) {
    char c = (char)Serial3.read();
    if (c == '\n') {
      serial3Buffer.trim();
      if (serial3Buffer.length() > 0) parseCommand(serial3Buffer);
      serial3Buffer = "";
    } else if (serial3Buffer.length() < 200) {
      serial3Buffer += c;
    }
  }

  unsigned long nowMs = millis();
  bool bootLock = (nowMs - bootStartedMs) < BOOT_LOCK_MS;
  unsigned long bootRemainMs = bootLock ? (BOOT_LOCK_MS - (nowMs - bootStartedMs)) : 0;

  bool isTillerMode = ((nowMs / 12000UL) % 2UL) == 1UL;
  bool tillerVerifyPending = isTillerMode && (((nowMs / 1000UL) % 8UL) < 5UL);
  bool attachmentPromptActive = isTillerMode && !tillerVerifyPending;

  bool reverseSwitchActive = false;
  bool neutralSwitchActive = false;
  simulateSelector(nowMs, reverseSwitchActive, neutralSwitchActive);
  DirectionState dirState = resolveDirection(reverseSwitchActive, neutralSwitchActive);

  bool attachmentDetected = ((nowMs / 9000UL) % 2UL) == 0UL;
  bool attachmentInUse = ((nowMs / 5000UL) % 3UL) == 1UL;

  int rawThrottle = simulatedRawThrottle(nowMs);
  int attachAdc = simulatedAttachmentAnalog(nowMs, attachmentDetected);
  bool brakeEngaged = simulatedBrakeEngaged(nowMs, isTillerMode);
  bool deadmanStop = (!isTillerMode && !brakeEngaged);
  bool sysOk = isTillerMode || attachmentDetected;
  bool motorActive = sysOk && !deadmanStop && !estopActive;

  int currentDac = mapThrottleToDac(rawThrottle);
  int dacOut = motorActive ? currentDac : DAC_MIN_STEP;
  int pct = constrain(map(dacOut, DAC_MIN_STEP, DAC_MAX_STEP, 0, 100), 0, 100);
  int rpm = motorActive ? (900 + (pct * 24)) : 0;

  const char* mpuState = simulatedMpuState(nowMs);
  const bool attachConfirm = attachmentDetected;
  const char* pwrStatus = estopActive ? "E-STOP" : (motorActive ? "ACTIVE" : (isTillerMode ? "CRUISE" : "IDLE"));

  if (nowMs - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    telemetrySeq++;
    Serial3.print(F("{\"dir\":\"")); Serial3.print(dirState.dirStr);
    Serial3.print(F("\",\"mode\":\"")); Serial3.print(isTillerMode ? F("TILLER") : F("ATTACH"));
    Serial3.print(F("\",\"pwr\":\"")); Serial3.print(pwrStatus); Serial3.print(F("\""));
    Serial3.print(F(",\"seq\":")); Serial3.print(telemetrySeq);
    Serial3.print(F(",\"uptime_ms\":")); Serial3.print(nowMs);
    Serial3.print(F(",\"raw\":")); Serial3.print(rawThrottle);
    Serial3.print(F(",\"rpm\":")); Serial3.print(rpm);
    Serial3.print(F(",\"dac\":")); Serial3.print(dacOut);
    Serial3.print(F(",\"pct\":")); Serial3.print(pct);
    Serial3.print(F(",\"brake\":")); Serial3.print(brakeEngaged ? 1 : 0);
    Serial3.print(F(",\"attach_adc\":")); Serial3.print(attachAdc);
    Serial3.print(F(",\"attach_ok\":")); Serial3.print(attachConfirm ? 1 : 0);
    Serial3.print(F(",\"sys_ok\":")); Serial3.print(sysOk ? 1 : 0);
    Serial3.print(F(",\"estop\":")); Serial3.print(estopActive ? 1 : 0);
    Serial3.print(F(",\"key\":")); Serial3.print(sysOk ? 1 : 0);
    Serial3.print(F(",\"opto\":")); Serial3.print(motorActive ? 0 : 1);
    Serial3.print(F(",\"rev\":")); Serial3.print(reverseSwitchActive ? 1 : 0);
    Serial3.print(F(",\"neu\":")); Serial3.print(neutralSwitchActive ? 1 : 0);
    Serial3.print(F(",\"fwd\":")); Serial3.print(dirState.forwardActive ? 1 : 0);
    Serial3.print(F(",\"dir_fault\":")); Serial3.print(dirState.fault ? 1 : 0);
    Serial3.print(F(",\"mpu_state\":\"")); Serial3.print(mpuState);
    Serial3.print(F("\",\"attach_use\":")); Serial3.print(attachmentInUse ? 1 : 0);
    Serial3.print(F(",\"till_verify\":")); Serial3.print(tillerVerifyPending ? 1 : 0);
    Serial3.print(F(",\"attach_prompt\":")); Serial3.print(attachmentPromptActive ? 1 : 0);
    Serial3.print(F(",\"boot_lock\":")); Serial3.print(bootLock ? 1 : 0);
    Serial3.print(F(",\"boot_lock_remain_ms\":")); Serial3.print(bootRemainMs);
    Serial3.print(F(",\"timestamp\":")); Serial3.print(nowMs / 1000.0, 3);
    Serial3.println(F("}"));

    Serial.print(F("[SIM] RPM=")); Serial.print(rpm);
    Serial.print(F(" RAW=")); Serial.print(rawThrottle);
    Serial.print(F(" DAC=")); Serial.print(dacOut);
    Serial.print(F(" MODE=")); Serial.print(isTillerMode ? F("TILLER") : F("ATTACH"));
    Serial.print(F(" ATT=")); Serial.print(attachmentDetected ? F("OK") : F("NO"));
    Serial.print(F(" VER=")); Serial.print(tillerVerifyPending ? F("ON") : F("OFF"));
    Serial.print(F(" ESTOP=")); Serial.println(estopActive ? F("ACTIVE") : F("CLEAR"));

    lastTelemetryMs = nowMs;
  }

  delay(1);
}
