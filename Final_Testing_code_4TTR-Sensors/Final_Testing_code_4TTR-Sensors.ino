//Libraries: Firebase Arduino Client Library for ESP8266 and ESP32 (Mobizt), Adafruit BMP280, Adafruit Unified Sensor
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

#define WIFI_SSID       "Mona"
#define WIFI_PASSWORD   "Monafeb102007"
#define API_KEY         "AIzaSyCWqIjOiM6OnCOQkG7H7Lt9WjwtTNX6Mb4"
#define DATABASE_URL    "https://flood-detection-system-b189e-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define DEVICE_EMAIL    "monawazeer04@gmail.com"
#define DEVICE_PASSWORD "Monafeb102007"
// comment out below line when uploading to right board
#define SIDE_LEFT                     

#ifdef SIDE_LEFT
const char* MODULE = "module1";
#else
const char* MODULE = "module2";
#endif

// Pins
const int XKC_PIN  = 33;
const int TRIG_PIN = 18;
const int ECHO_PIN = 5;

const int XKC_WET_LEVEL = LOW;

// Tank (cm)
const float TANK_LENGTH_CM     = 40.0;
const float TANK_WIDTH_CM      = 28.0;
const float TANK_HEIGHT_CM     = 28.0;
const float SENSOR_TO_FLOOR_CM = 32.0;

// Timing (seconds)
const int PUBLISH_EVERY = 5;
const int AWAKE_HOLD    = 60; // ultrasonic stays on this long after the last trigger

// Storm warning
const float STORM_DROP_HPA = 1.0;
const int   STORM_WINDOW   = 900;// 15 min

const int ECHO_FAIL_LIMIT = 5;

// Variables
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
Adafruit_BMP280 bmp;

bool  bmpOk = false; // is bmp280 working
float pressureHpa = 0, temperatureC = 0, stormBasePressure = 0;
bool  stormWarning = false;

bool  xkcWet = false;

bool  awake = false;
int   quietSeconds = 0;
float waterLevelCm = 0;
bool  levelValid = false;
int   echoFails = 0;

unsigned long lastTick = 0;
unsigned long seconds = 0;

// sensors
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long echoTime = pulseIn(ECHO_PIN, HIGH, 30000);
  // no echo from ultrasonic, stop code there
  if (echoTime == 0) return -1;
  // else, get the reading and convert to distance in cm
  float cm = echoTime * 0.0343 / 2.0;
  // ultrasonic only has reliable range of 2cm, discard anything lower
  return (cm < 2.0) ? -1 : cm;
}

// todo: this needs a lot of comments :/
float readDistanceMedianCm() {
  const int N = 5; // max samples
  float s[N]; // sorting sample size
  int n = 0; // current sample in loop
  // collect readings
  for (int i = 0; i < N; i++) {
    float d = readDistanceCm();
    if (d > 0 && d <= SENSOR_TO_FLOOR_CM + 2) s[n++] = d;  // drop impossible values
    delay(50);
  }
  // Sorting
  if (n < 3) return -1; // stops if there arent many samples to work with
  // sorts every sample in ascending order, k (current sample) and j (array position) are temporary
  for (int i = 1; i < n; i++) {
    float k = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
    s[j + 1] = k;
  }
  // Return Median
  return s[n / 2];
}

void readSensors() {
  xkcWet = (digitalRead(XKC_PIN) == XKC_WET_LEVEL);

  if (bmpOk) {
    // measure pressure and temp
    pressureHpa  = bmp.readPressure() / 100.0;
    temperatureC = bmp.readTemperature();

    // if pressure is greather than the storm warning pressure defined
    if ((stormBasePressure - pressureHpa) >= STORM_DROP_HPA) {
      stormWarning = true;
    } else if (pressureHpa >= stormBasePressure - (STORM_DROP_HPA * 0.5)) {
      stormWarning = false;
    }

    if (seconds % STORM_WINDOW == 0 && !stormWarning) {
      stormBasePressure = pressureHpa;
    }
  }

  // Wake the ultrasonic on any trigger, sleep after quietSeconds reaches AWAKE_HOLD
  if (xkcWet || stormWarning) {
    awake = true;
    quietSeconds = 0;
  }
  else if (awake){
    quietSeconds++;
  }

  if (awake && quietSeconds >= AWAKE_HOLD) {
    awake = false;
    levelValid = false;
    echoFails = 0;
  }

  if (awake) {
    float distance = readDistanceMedianCm();
    if (distance > 0) {
      echoFails = 0;
      waterLevelCm = constrain(SENSOR_TO_FLOOR_CM - distance, 0.0, TANK_HEIGHT_CM);
      levelValid = true;
    } else if (++echoFails >= ECHO_FAIL_LIMIT && xkcWet) {
      waterLevelCm = TANK_HEIGHT_CM;
      levelValid = true;
    }
  }
}

// firebase code
bool writeJson(const String& path, FirebaseJson& json, bool push = false) {
  bool ok = push
    ? Firebase.RTDB.pushJSON(&fbdo, path.c_str(), &json)
    : Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json);
  if (!ok) {
    Serial.printf("RTDB error (%s): %s\n", path.c_str(), fbdo.errorReason().c_str());
  }
  return ok;
}

void publishAll() {
  FirebaseJson data;
  data.set("liquidDetected", xkcWet);
  data.set("stormWarning", stormWarning);
  data.set("ultrasonicActive", awake);
  if (bmpOk) {
    data.set("pressureHpa", pressureHpa);
    data.set("temperatureC", temperatureC);
  }
  // check for valid reading before send
  bool sendLevel = awake && levelValid;
  if (sendLevel) {
    data.set("waterLevelCm", waterLevelCm);
    data.set("tankPercent", waterLevelCm / TANK_HEIGHT_CM * 100.0);
    data.set("volumeL", TANK_LENGTH_CM * TANK_WIDTH_CM * waterLevelCm / 1000.0);
  }
  // Write history to dashboard (valid reading only)
  data.set("timestamp/.sv", "timestamp");
  writeJson(String("/modules/") + MODULE + "/latest", data);
  if (sendLevel) writeJson(String("/readings/") + MODULE, data, true);
}

void setup() {
  Serial.begin(115200);

  pinMode(XKC_PIN, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Wire.begin(22, 21); // SDA = 22, SCL = 21
  bmpOk = bmp.begin(0x76) || bmp.begin(0x77);
  Serial.println(bmpOk ? "BMP280 ready" : "BMP280 NOT FOUND - check wiring");
  if (bmpOk) stormBasePressure = bmp.readPressure() / 100.0;

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected" : " failed (sensors still run)");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASSWORD;
  config.token_status_callback = tokenStatusCallback;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
  Firebase.RTDB.setReadTimeout(&fbdo, 3000);
}

void loop() {
  if (millis() - lastTick < 1000) return;
  lastTick = millis();
  seconds++;

  readSensors();
  Serial.printf("wet=%d pressure=%.1f storm=%d awake=%d level=%.1f\n",
                xkcWet, pressureHpa, stormWarning, awake, levelValid ? waterLevelCm : -1.0);

  if (WiFi.status() != WL_CONNECTED || !Firebase.ready()) return;
  if (seconds % PUBLISH_EVERY == 0) publishAll();
}
