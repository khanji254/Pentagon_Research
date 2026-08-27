#include <Wire.h>

// --- CONFIGURATION PARAMETERS ---
#define MPU6050_ADDR         0x68    // I2C address of MPU6050
#define SAMPLE_RATE_HZ       200     // Read raw data at 200 Hz (5ms period)
#define WINDOW_SIZE          50      // 50 samples = 0.25 second rolling window

// --- THRESHOLDS (TUNED TO YOUR SYSTEM) ---
// Set VIBRATION threshold below motor/engine noise, and MOTION threshold above baseline
float VIBRATION_STD_DEV_THRESHOLD = 0.03;  // Below this = Machine is off / static
float MOTION_STD_DEV_THRESHOLD    = 0.15;  // Above this = Active vibration detected

int DEBOUNCE_SAMPLES = 10;   // Debounce counter

// --- GLOBAL VARIABLES ---
unsigned long lastSampleTime = 0;
const unsigned long sampleInterval = 1000000UL / SAMPLE_RATE_HZ; // in microseconds

// Rolling buffer for Acceleration Magnitudes
float magBuffer[WINDOW_SIZE];
int bufferIndex = 0;
bool bufferFull = false;

// State Tracking
int vibrationCounter = 0;
int motionCounter = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  
  // Set I2C Clock to Fast Mode (400kHz) for high-speed raw reads
  Wire.setClock(400000);

  // Wake up MPU6050 (Exit Sleep Mode)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0x00); // Set to 0 to wake up
  Wire.endTransmission(true);

  // Set Accelerometer Full Scale Range to +/- 4g
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C); // ACCEL_CONFIG register
  Wire.write(0x08); // +/- 4g range (Scale Factor = 8192 LSB/g)
  Wire.endTransmission(true);

  Serial.println("==================================================");
  Serial.println(" MPU6050 State & Motion Classifier Initialized    ");
  Serial.println("==================================================");
  delay(500);
}

void loop() {
  unsigned long currentMicros = micros();

  // Non-blocking loop running strictly at SAMPLE_RATE_HZ
  if (currentMicros - lastSampleTime >= sampleInterval) {
    lastSampleTime = currentMicros;

    // 1. High-Speed Direct Register Read (Raw Accel)
    int16_t rawX, rawY, rawZ;
    readRawAccel(rawX, rawY, rawZ);

    // 2. Convert Raw ADC readings to Acceleration Magnitude (in 'g' units)
    float ax = (float)rawX / 8192.0;
    float ay = (float)rawY / 8192.0;
    float az = (float)rawZ / 8192.0;
    
    float accelMag = sqrt(ax * ax + ay * ay + az * az);

    // 3. Store into Rolling Window
    magBuffer[bufferIndex] = accelMag;
    bufferIndex++;
    if (bufferIndex >= WINDOW_SIZE) {
      bufferIndex = 0;
      bufferFull = true;
    }

    // 4. Calculate Standard Deviation once buffer has filled
    if (bufferFull) {
      float currentStdDev = calculateBufferStdDev();

      // String to store current text label
      String stateLabel = "";
      float plotterStateValue = 0.0;

      // 5. Classification Logic
      if (currentStdDev < VIBRATION_STD_DEV_THRESHOLD) {
        // Equipment is idle / turned off
        stateLabel = "STATIONARY (NOT VIBRATING)";
        plotterStateValue = 0.0;
      } 
      else if (currentStdDev >= VIBRATION_STD_DEV_THRESHOLD && currentStdDev < MOTION_STD_DEV_THRESHOLD) {
        // Equipment is moving or low dynamic energy
        stateLabel = "IN MOTION";
        plotterStateValue = 0.75;
      } 
      else {
        // High vibration standard deviation threshold met (your 1.5 signal)
        stateLabel = "STATIONARY (VIBRATING)";
        plotterStateValue = 1.5;
      }

      // 6. Debug Output for Serial Monitor & Serial Plotter
      Serial.print("StdDev:");
      Serial.print(currentStdDev, 4);
      Serial.print(" StateVal:");
      Serial.print(plotterStateValue); // 0.0, 0.75, or 1.5 for Plotter
      Serial.print(" | STATE: ");
      Serial.println(stateLabel);     // Text output
    }
  }
}

// Direct I2C Burst Read function (Fastest way to read 6 bytes)
void readRawAccel(int16_t &x, int16_t &y, int16_t &z) {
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

// Single-pass Standard Deviation Calculation
float calculateBufferStdDev() {
  float sum = 0.0;
  float mean = 0.0;
  float sqDiffSum = 0.0;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    sum += magBuffer[i];
  }
  mean = sum / WINDOW_SIZE;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    float diff = magBuffer[i] - mean;
    sqDiffSum += diff * diff;
  }

  return sqrt(sqDiffSum / WINDOW_SIZE);
}