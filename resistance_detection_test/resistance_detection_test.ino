/*
  ============================================================================
  ATTACHMENT SIGNATURE LINE - RESISTANCE DETECTION UNIT TEST
  Standalone bench/calibration sketch for a 5V voltage divider.
  
  Configured for:
    - Fixed R_TOP: 4700 Ohms (connected to 5V rail)
    - Variable R_BOTTOM: ~1000 Ohms (connected between ADC pin and GND)
  ============================================================================
*/

// ------------------- CONFIGURATION -------------------
const int   ANALOG_PIN            = A0;      // ADC reading pin
const float SUPPLY_VOLTAGE        = 5.0;     // Supply rail voltage (Volts)
const float ADC_MAX_COUNTS        = 1023.0;  // 10-bit ADC resolution (0 - 1023)

// Fixed top resistor: 4700 Ohms (330)
const float KNOWN_RESISTOR_OHMS   = 330.0;  

// Variable resistor is on the bottom (ADC pin to GND)
enum DividerTopology { TOPOLOGY_UNKNOWN_ON_TOP, TOPOLOGY_UNKNOWN_ON_BOTTOM };
const DividerTopology DIVIDER_TOPOLOGY = TOPOLOGY_UNKNOWN_ON_BOTTOM; 
// -----------------------------------------------------

// ---- burst sampling (mirrors sampleAttachmentAnalog() in master_C1.ino) ----
const uint8_t BURST_SAMPLES        = 8;
const uint16_t BURST_SAMPLE_GAP_US = 50;

// ---- rolling moving-average filter ----
const uint8_t FILTER_WINDOW = 20;
int   filterBuffer[FILTER_WINDOW];
uint8_t filterIdx      = 0;
bool  filterFilled     = false;
long  filterRunningSum = 0;

// ---- rolling min/max/stddev window (raw burst-average ADC values) ----
const uint8_t STATS_WINDOW = 20;
int statsBuffer[STATS_WINDOW];
uint8_t statsIdx    = 0;
bool  statsFilled   = false;

const unsigned long PRINT_PERIOD_MS = 250;
unsigned long lastPrintMs = 0;


// ------------------------------------------------------------
// Burst-average raw ADC read
// ------------------------------------------------------------
int sampleAttachmentAnalog() {
  long sum = 0;
  for (uint8_t i = 0; i < BURST_SAMPLES; i++) {
    sum += analogRead(ANALOG_PIN);
    delayMicroseconds(BURST_SAMPLE_GAP_US);
  }
  return sum / BURST_SAMPLES;
}


// ------------------------------------------------------------
// Moving-average filter
// ------------------------------------------------------------
float pushFilter(int newSample) {
  if (filterFilled) {
    filterRunningSum -= filterBuffer[filterIdx];
  }
  filterBuffer[filterIdx] = newSample;
  filterRunningSum += newSample;

  filterIdx = (filterIdx + 1) % FILTER_WINDOW;
  if (filterIdx == 0) filterFilled = true;

  uint8_t count = filterFilled ? FILTER_WINDOW : filterIdx;
  if (count == 0) count = 1;
  return (float)filterRunningSum / count;
}


// ------------------------------------------------------------
// Statistics computation (Min, Max, Standard Deviation)
// ------------------------------------------------------------
void pushStatsAndCompute(int newSample, int &outMin, int &outMax, float &outStdDev) {
  statsBuffer[statsIdx] = newSample;
  statsIdx = (statsIdx + 1) % STATS_WINDOW;
  if (statsIdx == 0) statsFilled = true;

  uint8_t count = statsFilled ? STATS_WINDOW : statsIdx;
  if (count == 0) count = 1;

  int mn = statsBuffer[0];
  int mx = statsBuffer[0];
  long sum = 0;
  for (uint8_t i = 0; i < count; i++) {
    int v = statsBuffer[i];
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    sum += v;
  }
  float mean = (float)sum / count;

  float varianceSum = 0;
  for (uint8_t i = 0; i < count; i++) {
    float d = statsBuffer[i] - mean;
    varianceSum += d * d;
  }

  outMin    = mn;
  outMax    = mx;
  outStdDev = sqrt(varianceSum / count);
}


// ------------------------------------------------------------
// Convert ADC counts to resistance in Ohms
// ------------------------------------------------------------
float adcToResistance(float adcCounts) {
  if (adcCounts <= 0.5 || adcCounts >= (ADC_MAX_COUNTS - 0.5)) {
    return -1.0; // Open circuit or short to rail
  }

  float vAdc = (adcCounts / ADC_MAX_COUNTS) * SUPPLY_VOLTAGE;

  if (DIVIDER_TOPOLOGY == TOPOLOGY_UNKNOWN_ON_BOTTOM) {
    // 5V -> [R_KNOWN = 4700] -> ADC -> [R_UNKNOWN = Variable ~1000] -> GND
    // R_unknown = R_known * vAdc / (SUPPLY_VOLTAGE - vAdc)
    return KNOWN_RESISTOR_OHMS * vAdc / (SUPPLY_VOLTAGE - vAdc);
  } else {
    // 5V -> [R_UNKNOWN] -> ADC -> [R_KNOWN] -> GND
    return KNOWN_RESISTOR_OHMS * (SUPPLY_VOLTAGE - vAdc) / vAdc;
  }
}


void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Brief wait for USB serial connection
  }

  for (uint8_t i = 0; i < FILTER_WINDOW; i++) filterBuffer[i] = 0;
  for (uint8_t i = 0; i < STATS_WINDOW; i++) statsBuffer[i] = 0;

  Serial.println();
  Serial.println(F("=================================================="));
  Serial.println(F(" ATTACHMENT SIGNATURE LINE - RESISTANCE TEST UNIT"));
  Serial.println(F("=================================================="));
  Serial.print(F("Analog pin       : A"));
  Serial.println(ANALOG_PIN - A0);
  Serial.print(F("Supply voltage   : "));
  Serial.print(SUPPLY_VOLTAGE, 1);
  Serial.println(F(" V"));
  Serial.print(F("Known resistor   : "));
  Serial.print(KNOWN_RESISTOR_OHMS, 0);
  Serial.println(F(" ohm (4.7k on 5V side)"));
  Serial.println(F("Variable element : Bottom position (ADC to GND)"));
  Serial.println(F("=================================================="));
  Serial.println();
  Serial.println(F("adc_raw, r_raw_ohm, adc_filtered, r_filtered_ohm, adc_min, adc_max, adc_stddev"));
}

void loop() {
  if (millis() - lastPrintMs < PRINT_PERIOD_MS) return;
  lastPrintMs = millis();

  int rawAdc = sampleAttachmentAnalog();
  float filteredAdc = pushFilter(rawAdc);

  int statMin, statMax;
  float statStdDev;
  pushStatsAndCompute(rawAdc, statMin, statMax, statStdDev);

  float rRaw      = adcToResistance((float)rawAdc);
  float rFiltered = adcToResistance(filteredAdc);

  Serial.print(rawAdc);
  Serial.print(F(", "));
  if (rRaw < 0) Serial.print(F("RAIL")); else Serial.print(rRaw, 1);
  Serial.print(F(", "));
  Serial.print(filteredAdc, 1);
  Serial.print(F(", "));
  if (rFiltered < 0) Serial.print(F("RAIL")); else Serial.print(rFiltered, 1);
  Serial.print(F(", "));
  Serial.print(statMin);
  Serial.print(F(", "));
  Serial.print(statMax);
  Serial.print(F(", "));
  Serial.println(statStdDev, 2);
}