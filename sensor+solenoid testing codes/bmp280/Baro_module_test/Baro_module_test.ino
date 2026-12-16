#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>

Adafruit_BME280 bme;
Adafruit_BMP280 bmp;

bool isBME = false;
bool isBMP = false;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Scanning for BME280 / BMP280...");

  // Initialize I2C on D21 (SDA) and D22 (SCL)
  Wire.begin(21, 22);

  // Try BME280 at 0x76, then 0x77
  if (bme.begin(0x76) || bme.begin(0x77)) {
    isBME = true;
    Serial.println("BME280 sensor found!");
  } 
  // Otherwise, try BMP280 at 0x76, then 0x77
  else if (bmp.begin(0x76) || bmp.begin(0x77)) {
    isBMP = true;
    Serial.println("BMP280 sensor found!");
  } 
  else {
    Serial.println("Could not find a valid BME280 or BMP280 sensor. Check wiring!");
    while (1) delay(10);
  }
}

void loop() {
  if (isBME) {
    Serial.print("Temperature = ");
    Serial.print(bme.readTemperature());
    Serial.println(" °C");

    Serial.print("Pressure    = ");
    Serial.print(bme.readPressure() / 100.0F);
    Serial.println(" hPa");

    Serial.print("Humidity    = ");
    Serial.print(bme.readHumidity());
    Serial.println(" %");
  } 
  else if (isBMP) {
    Serial.print("Temperature = ");
    Serial.print(bmp.readTemperature());
    Serial.println(" °C");

    Serial.print("Pressure    = ");
    Serial.print(bmp.readPressure() / 100.0F);
    Serial.println(" hPa");
  }

  Serial.println("-----------------------");
  delay(2000);
}
