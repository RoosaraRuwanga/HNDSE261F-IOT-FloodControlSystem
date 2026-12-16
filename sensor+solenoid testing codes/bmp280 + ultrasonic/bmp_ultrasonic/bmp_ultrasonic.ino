// ESP32 test v2: JSN-SR04T ultrasonic sensor + BMP280 OR BME280 (auto-detected)
// Wiring: Trig -> GPIO5, Echo -> level shifter -> GPIO18, SDA -> GPIO21, SCL -> GPIO22
// Libraries needed (Library Manager): "Adafruit BMP280 Library" and "Adafruit BME280 Library"
// (accept the dependencies, e.g. Adafruit Unified Sensor and Adafruit BusIO)

#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_BME280.h>

const int TRIG_PIN = 18;
const int ECHO_PIN = 5;
const int SDA_PIN  = 22;
const int SCL_PIN  = 21;

Adafruit_BMP280 bmp(&Wire);
Adafruit_BME280 bme;

enum SensorType { NONE, IS_BMP280, IS_BME280 };
SensorType envSensor = NONE;

// Reads the chip ID register (0xD0). Returns -1 if the device doesn't answer.
int readChipId(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0xD0);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom((int)addr, 1) != 1) return -1;
  return Wire.read();
}

void scanI2C() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", a);
      found++;
    }
  }
  if (found == 0) Serial.println("  nothing found - check SDA/SCL wiring and 3.3V power");
}

void setupEnvSensor() {
  const uint8_t addrs[] = {0x76, 0x77};
  for (uint8_t addr : addrs) {
    int id = readChipId(addr);
    if (id < 0) continue;

    Serial.printf("Device at 0x%02X, chip ID = 0x%02X\n", addr, id);

    if (id == 0x60) {                                   // BME280
      if (bme.begin(addr)) {
        envSensor = IS_BME280;
        Serial.println("-> BME280 detected (temp, pressure, humidity)");
        return;
      }
    } else if (id == 0x58 || id == 0x57 || id == 0x56) { // BMP280
      if (bmp.begin(addr, id)) {
        envSensor = IS_BMP280;
        Serial.println("-> BMP280 detected (temp, pressure)");
        return;
      }
    } else {
      Serial.println("-> Unknown chip ID: bad wiring, noise, or a fake/faulty module");
    }
  }
  Serial.println("No usable BMP280/BME280 found");
}

// Returns distance in cm, or -1 if no echo. tempC corrects the speed of sound.
float readDistanceCm(float tempC) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 40000UL);  // 40 ms timeout
  if (duration == 0) return -1;

  float speedCmPerUs = (331.3 + 0.606 * tempC) / 10000.0;
  return duration * speedCmPerUs / 2.0;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n--- Sensor test v2 ---");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);          // slower I2C is more reliable on a breadboard

  scanI2C();
  setupEnvSensor();
}

void loop() {
  float tempC = 25.0;             // fallback for the speed of sound
  bool tempValid = false;

  if (envSensor != NONE) {
    float pressure, humidity = NAN;

    if (envSensor == IS_BME280) {
      tempC = bme.readTemperature();
      pressure = bme.readPressure() / 100.0;
      humidity = bme.readHumidity();
    } else {
      tempC = bmp.readTemperature();
      pressure = bmp.readPressure() / 100.0;
    }

    // Plausibility check so garbage values are flagged, not trusted
    bool ok = (tempC > -40 && tempC < 85) && (pressure > 300 && pressure < 1100);
    if (ok) {
      tempValid = true;
      Serial.printf("ENV  Temp: %.1f C | Pressure: %.1f hPa", tempC, pressure);
      if (!isnan(humidity)) Serial.printf(" | Humidity: %.1f %%", humidity);
      Serial.println();
    } else {
      Serial.printf("ENV  INVALID reading (%.1f C, %.1f hPa) - check wiring/power/module\n",
                    tempC, pressure);
      tempC = 25.0;
    }
  } else {
    Serial.println("ENV  sensor not available");
  }

  float dist = readDistanceCm(tempValid ? tempC : 25.0);
  if (dist < 0) {
    Serial.println("DIST no echo (check 5V power, echo wiring through shifter, distance > ~25 cm)");
  } else {
    Serial.printf("DIST %.1f cm\n", dist);
  }

  Serial.println();
  delay(1000);
}
