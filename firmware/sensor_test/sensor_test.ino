// Sensor test: ESP32 + MPU6050 + BMP280 on one I2C bus.
// Library: "Adafruit BMP280 Library". Serial Monitor: 115200 baud.

#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <initializer_list>

constexpr int kSdaPin = 21;
constexpr int kSclPin = 22;
constexpr uint8_t kMpuAddress = 0x68;

Adafruit_BMP280 bmp;
bool mpuOk = false;
bool bmpOk = false;
float startPressure = 0;

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t address, uint8_t reg, uint8_t *data, int length) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(address), length) != length) return false;
  for (int i = 0; i < length; i++) data[i] = Wire.read();
  return true;
}

void scanBus() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", address);
      found++;
    }
  }
  if (found == 0) Serial.println("  nothing found, check VCC, GND, SDA and SCL");
}

bool beginMpu() {
  uint8_t id = 0;
  if (!readRegisters(kMpuAddress, 0x75, &id, 1)) return false;
  Serial.printf("MPU6050 chip id: 0x%02X (0x68 expected)\n", id);
  return writeRegister(kMpuAddress, 0x6B, 0x01)      // wake up
         && writeRegister(kMpuAddress, 0x1A, 0x04)   // about 20 Hz low-pass
         && writeRegister(kMpuAddress, 0x1B, 0x18)   // gyroscope +-2000 deg/s
         && writeRegister(kMpuAddress, 0x1C, 0x10);  // accelerometer +-8 g
}

bool beginBmp() {
  for (uint8_t address : {0x76, 0x77}) {
    uint8_t id = 0;
    if (!readRegisters(address, 0xD0, &id, 1)) continue;
    Serial.printf("Pressure sensor at 0x%02X, chip id: 0x%02X (0x58 = BMP280, 0x60 = BME280)\n",
                  address, id);
    return bmp.begin(address, id);
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(kSdaPin, kSclPin);
  scanBus();

  mpuOk = beginMpu();
  bmpOk = beginBmp();
  Serial.printf("MPU6050: %s, BMP280: %s\n", mpuOk ? "OK" : "NOT FOUND", bmpOk ? "OK" : "NOT FOUND");

  if (bmpOk) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16, Adafruit_BMP280::FILTER_OFF,
                    Adafruit_BMP280::STANDBY_MS_1);
    delay(500);
    for (int i = 0; i < 20; i++) {
      startPressure += bmp.readPressure() / 100.0f / 20;
      delay(50);
    }
  }
}

void loop() {
  if (mpuOk) {
    uint8_t data[14];
    if (readRegisters(kMpuAddress, 0x3B, data, sizeof(data))) {
      float v[7];
      for (int i = 0; i < 7; i++) v[i] = static_cast<int16_t>((data[2 * i] << 8) | data[2 * i + 1]);
      // Order in the chip: accX accY accZ temperature gyrX gyrY gyrZ
      Serial.printf("acc[g] %6.2f %6.2f %6.2f | gyr[deg/s] %7.1f %7.1f %7.1f | ",
                    v[0] / 4096, v[1] / 4096, v[2] / 4096, v[4] / 16.4, v[5] / 16.4, v[6] / 16.4);
    } else {
      Serial.print("MPU6050 read failed | ");
    }
  }
  if (bmpOk) {
    float pressure = bmp.readPressure() / 100.0f;
    Serial.printf("pressure %.2f hPa, height %+.2f m, temperature %.1f C",
                  pressure, (startPressure - pressure) * 8.4f, bmp.readTemperature());
  }
  Serial.println();
  delay(200);
}
