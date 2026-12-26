// Model test: ESP32 + MPU6050 + BMP280 + Edge Impulse fall model.
// Libraries: firmware/model/ElderLink_inferencing.zip (Sketch > Include Library > Add .ZIP Library)
//            and "Adafruit BMP280 Library".
// Hold the MPU6050 with its X axis pointing up (accX close to +1 g). Serial Monitor: 115200 baud.

#include <ElderLink_inferencing.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <algorithm>

constexpr int kSdaPin = 21;
constexpr int kSclPin = 22;
constexpr uint8_t kMpuAddress = 0x68;

constexpr int kAxes = EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME;       // acc (3), gyr (3), height
constexpr int kInputSize = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
constexpr uint32_t kSamplePeriodUs = 1000000UL / EI_CLASSIFIER_FREQUENCY;
constexpr int kStrideSamples = EI_CLASSIFIER_FREQUENCY / 2;      // classify every 0.5 s

// Height settings, must match height_change() in tinyml/prepare_fallalld.py
constexpr int kBaroDivider = 5;                                  // 50 Hz / 5 = 10 Hz
constexpr int kMedianSize = 5;
constexpr float kBaselineSamples = 5.0f * EI_CLASSIFIER_FREQUENCY;
constexpr float kMetersPerHpa = 8.4f;
constexpr float kHeightLimit = 3.0f;

constexpr float kFallThreshold = 0.7f;
constexpr int kFallWindows = 2;                                  // consecutive windows

static_assert(kAxes == 7, "The model must use 7 axes");

Adafruit_BMP280 bmp;
float pressures[kMedianSize];     // last readings in hPa
int pressureIndex = 0;
float baseline = 0;
uint32_t tick = 0;

float samples[kInputSize] = {};   // last 3 s, oldest sample first
int sampleCount = 0;
int samplesSinceRun = 0;
int fallStreak = 0;
uint32_t nextSampleUs = 0;

bool writeMpu(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kMpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool beginMpu() {
  return writeMpu(0x6B, 0x01)      // wake up
         && writeMpu(0x1A, 0x04)   // about 20 Hz low-pass, as in the training data
         && writeMpu(0x1B, 0x18)   // gyroscope +-2000 deg/s
         && writeMpu(0x1C, 0x10);  // accelerometer +-8 g
}

// Fills accX..accZ in g and gyrX..gyrZ in deg/s.
bool readMpu(float *out) {
  Wire.beginTransmission(kMpuAddress);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(kMpuAddress), 14) != 14) return false;
  int16_t raw[7];
  for (int16_t &value : raw) {
    uint8_t high = Wire.read();
    uint8_t low = Wire.read();
    value = static_cast<int16_t>((high << 8) | low);
  }
  for (int i = 0; i < 3; i++) {
    out[i] = raw[i] / 4096.0f;
    out[i + 3] = raw[i + 4] / 16.4f;  // raw[3] is the temperature
  }
  return true;
}

bool beginBmp() {
  for (int address : {0x76, 0x77}) {
    Wire.beginTransmission(address);
    Wire.write(0xD0);  // chip id register
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, 1) != 1) continue;
    uint8_t id = Wire.read();
    if (!bmp.begin(address, id)) return false;
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16, Adafruit_BMP280::FILTER_OFF,
                    Adafruit_BMP280::STANDBY_MS_1);
    delay(200);  // first measurement
    baseline = bmp.readPressure() / 100.0f;
    for (float &p : pressures) p = baseline;
    return true;
  }
  return false;
}

// Height change in meters relative to the last few seconds. Call once per sample.
float readHeight() {
  if (tick++ % kBaroDivider == 0) {
    float pressure = bmp.readPressure() / 100.0f;
    if (pressure > 300 && pressure < 1100) {
      pressures[pressureIndex] = pressure;
      pressureIndex = (pressureIndex + 1) % kMedianSize;
    }
  }
  float sorted[kMedianSize];
  memcpy(sorted, pressures, sizeof(sorted));
  std::sort(sorted, sorted + kMedianSize);
  float median = sorted[kMedianSize / 2];
  baseline += (median - baseline) / kBaselineSamples;
  return constrain((baseline - median) * kMetersPerHpa, -kHeightLimit, kHeightLimit);
}

// Returns the fall probability, or -1 on error.
float fallProbability() {
  signal_t signal;
  if (numpy::signal_from_buffer(samples, kInputSize, &signal) != 0) return -1;
  ei_impulse_result_t result = {};
  if (run_classifier(&signal, &result, false) != EI_IMPULSE_OK) return -1;
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (strcmp(result.classification[i].label, "fall") == 0) return result.classification[i].value;
  }
  return -1;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(kSdaPin, kSclPin);
  Wire.setClock(400000);
  while (!beginMpu()) {
    Serial.println("MPU6050 not found, check the wiring");
    delay(2000);
  }
  while (!beginBmp()) {
    Serial.println("BMP280 not found, check the wiring");
    delay(2000);
  }
  Serial.println("Sensors OK, collecting the first 3 seconds");
  nextSampleUs = micros();
}

void loop() {
  if (static_cast<int32_t>(micros() - nextSampleUs) < 0) return;
  nextSampleUs += kSamplePeriodUs;

  float sample[kAxes];
  if (!readMpu(sample)) {
    Serial.println("MPU6050 read failed");
    return;
  }
  sample[6] = readHeight();
  memmove(samples, samples + kAxes, (kInputSize - kAxes) * sizeof(float));
  memcpy(samples + kInputSize - kAxes, sample, sizeof(sample));
  if (sampleCount < EI_CLASSIFIER_RAW_SAMPLE_COUNT) sampleCount++;
  if (++samplesSinceRun < kStrideSamples || sampleCount < EI_CLASSIFIER_RAW_SAMPLE_COUNT) return;
  samplesSinceRun = 0;

  float fall = fallProbability();
  if (fall < 0) {
    Serial.println("Classification failed");
    return;
  }
  Serial.printf("fall %.2f | acc[g] %5.2f %5.2f %5.2f | height[m] %5.2f\n",
                fall, sample[0], sample[1], sample[2], sample[6]);

  fallStreak = fall >= kFallThreshold ? fallStreak + 1 : 0;
  if (fallStreak == kFallWindows) Serial.println(">>> FALL DETECTED <<<");
}
