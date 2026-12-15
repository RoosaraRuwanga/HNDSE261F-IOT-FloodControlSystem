/*
  Flood basin controller (ESP32) - one board per basin.
  Left board : #define SIDE_LEFT   -> gates left1/left2,  database node modules/module1
  Right board: comment SIDE_LEFT   -> gates right1/right2, database node modules/module2

  Sensors (per basin):
    BMP280      I2C   SDA 21, SCL 22        always on (pressure + storm detection)
    XKC-Y25-NPN       pin 25                always on (water present / not present)
    HC-SR04           TRIG 32, ECHO 33      only pinged while "awake"
    Solenoid relays   pin 26 (gate 1), 27 (gate 2)

  Libraries: Firebase Arduino Client Library for ESP8266 and ESP32 (Mobizt), Adafruit BMP280, Adafruit Unified Sensor
  !! HC-SR04 ECHO is 5 V. Use a voltage divider (e.g. 1k + 2k) before the ESP32 pin.
  !! Mount the XKC BELOW the half-level mark (14 cm). It is the "water has gone down, close the gates" sensor.
*/
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

// ---------- 1. SETTINGS ----------
#define WIFI_SSID       "YOUR_WIFI_NAME"
#define WIFI_PASSWORD   "YOUR_WIFI_PASSWORD"
#define API_KEY         "YOUR_FIREBASE_API_KEY"
#define DATABASE_URL    "https://flood-detection-system-b189e-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define DEVICE_EMAIL    "YOUR_DEVICE_EMAIL"
#define DEVICE_PASSWORD "YOUR_DEVICE_PASSWORD"
#define SIDE_LEFT                      // comment out when flashing the RIGHT basin board

#define OPEN_LEVEL    HIGH
#define CLOSED_LEVEL  LOW
#define XKC_WET_LEVEL LOW              // XKC-Y25-NPN pulls LOW when liquid is sensed. Change to HIGH if inverted.

// Pins
#define XKC_PIN   25
#define TRIG_PIN  32
#define ECHO_PIN  33

// Tank geometry (cm)
const float TANK_LENGTH_CM = 40.0;
const float TANK_WIDTH_CM  = 28.0;
const float TANK_HEIGHT_CM = 28.0;
// Distance from the HC-SR04 face to the tank floor. The HC-SR04 can't read closer than ~2 cm,
// so mount it above the rim: 32 means the sensor sits 4 cm above a 28 cm tank.
// Measure it with a ruler and update this, otherwise every level reading is offset.
const float SENSOR_TO_FLOOR_CM = 32.0;

// Gate thresholds (cm of water)
const float HALF_LEVEL_CM = TANK_HEIGHT_CM / 2.0;   // LOWER VALUE cm -> open gate 1
const float BOTH_LEVEL_CM = HALF_LEVEL_CM + 5.0;    // LOWER VALUE cm -> open gate 2 as well

// Timing (ms)
const unsigned long SENSOR_MS       = 1000;    // read sensors
const unsigned long COMMAND_MS      = 3000;    // poll dashboard commands
const unsigned long PUBLISH_MS      = 5000;    // upload to Firebase
const unsigned long AWAKE_HOLD_MS   = 60000;   // keep ultrasonic on this long after the last trigger
const unsigned long DRY_CONFIRM_MS  = 5000;    // XKC must stay dry this long before gates close
const unsigned long MANUAL_HOLD_MS  = 120000;  // after a dashboard command, auto control pauses this long

// Storm detection: pressure drop between two readings one window apart
const float         STORM_DROP_HPA  = 1.0;     // tune for your site
const unsigned long STORM_WINDOW_MS = 900000;  // 15 minutes

// If the ultrasonic fails this many times in a row while the XKC is wet, assume the tank is full
// (water too close to the sensor to read) and open the gates.
const int ECHO_FAIL_LIMIT = 5;

// ---------- 2. VARIABLES ----------
struct Gate { const char* id; int pin; bool isOpen; bool autoPending; double lastCmdTs; };
#ifdef SIDE_LEFT
Gate gates[] = { {"left1", 26, false, false, 0}, {"left2", 27, false, false, 0} };
const char* MODULE_PATH   = "/modules/module1/latest";
const char* READINGS_PATH = "/readings/module1";
#else
Gate gates[] = { {"right1", 26, false, false, 0}, {"right2", 27, false, false, 0} };
const char* MODULE_PATH   = "/modules/module2/latest";
const char* READINGS_PATH = "/readings/module2";
#endif
const int GATE_COUNT = 2;

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
Adafruit_BMP280 bmp;

//Bmp280 Sensor Variables
bool  bmpOk = false;
float pressureHpa = 0, temperatureC = 0;
float stormBasePressure = 0;
bool  stormWarning = false;

bool  xkcWet = false;
unsigned long xkcDrySince = 0;

//UltraSonic Sensor Variables
bool  awake = false;
unsigned long lastTrigger = 0;
float waterLevelCm = 0;
bool  levelValid = false;
int   echoFails = 0;

unsigned long manualUntil = 0;   // auto control is paused until this time
unsigned long tSensor = 0, tCommand = 0, tPublish = 0, tStorm = 0;

// ---------- 3. GATES ----------
void setGate(int i, bool open, bool fromAuto) {
  Gate &g = gates[i];
  if (g.isOpen == open) return;
  digitalWrite(g.pin, open ? OPEN_LEVEL : CLOSED_LEVEL);
  g.isOpen = open;
  if (fromAuto) g.autoPending = true;      // logged to Firebase on next publish
  Serial.printf("%s -> %s (%s)\n", g.id, open ? "OPEN" : "CLOSED", fromAuto ? "auto" : "manual");
}

bool anyGateOpen() {
  for (int i = 0; i < GATE_COUNT; i++) if (gates[i].isOpen) return true;
  return false;
}

// ---------- 4. SENSORS ----------
// Returns distance in cm, or -1 if there was no valid echo.
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long d = pulseIn(ECHO_PIN, HIGH, 30000);
  if (d == 0) return -1;
  float cm = d * 0.0343f / 2.0f;
  return (cm < 2.0f) ? -1 : cm;            // closer than 2 cm is not reliable
}

void updateWaterLevel() {
  float dist = readDistanceCm();
  if (dist > 0) {
    echoFails = 0;
    waterLevelCm = constrain(SENSOR_TO_FLOOR_CM - dist, 0.0f, TANK_HEIGHT_CM);
    levelValid = true;
  } else if (++echoFails >= ECHO_FAIL_LIMIT && xkcWet) {
    waterLevelCm = TANK_HEIGHT_CM;         // fail safe: water is touching the XKC but we can't read it
    levelValid = true;
  }
  // otherwise keep the last good reading
}

// One comparison every 15 min: did pressure fall by STORM_DROP_HPA since the last one?
void updateStorm() {
  if (millis() - tStorm < STORM_WINDOW_MS) return;
  tStorm = millis();
  stormWarning = (stormBasePressure - pressureHpa) >= STORM_DROP_HPA;
  stormBasePressure = pressureHpa;
}

void readSensors() {
  bool wet = (digitalRead(XKC_PIN) == XKC_WET_LEVEL);
  if (!wet && xkcWet) xkcDrySince = millis();
  xkcWet = wet;

  if (bmpOk) {
    pressureHpa  = bmp.readPressure() / 100.0f;
    temperatureC = bmp.readTemperature();
    updateStorm();
  }

  // Wake the ultrasonic on any trigger; sleep once everything is calm and the gates are shut
  unsigned long now = millis();
  if (xkcWet || stormWarning) { awake = true; lastTrigger = now; }
  else if (awake && !anyGateOpen() && now - lastTrigger > AWAKE_HOLD_MS) { awake = false; levelValid = false; echoFails = 0; }

  if (awake) updateWaterLevel();
}

// ---------- 5. AUTOMATIC GATE LOGIC ----------
void updateAutoControl() {
  if (!awake || !levelValid) return;
  if (millis() < manualUntil) return;      // a dashboard command is in charge for now

  if (waterLevelCm >= BOTH_LEVEL_CM) {
    setGate(0, true, true);
    setGate(1, true, true);
  } else if (waterLevelCm >= HALF_LEVEL_CM) {
    setGate(0, true, true);
  } else if (!xkcWet && millis() - xkcDrySince >= DRY_CONFIRM_MS) {
    // water has dropped to the XKC sensor and stayed away from it
    for (int i = 0; i < GATE_COUNT; i++) setGate(i, false, true);
  }
}

// ---------- 6. FIREBASE ----------
void pollCommands() {
  for (int i = 0; i < GATE_COUNT; i++) {
    Gate &g = gates[i];
    String path = String("/floodgates/") + g.id + "/command";
    if (!Firebase.RTDB.getJSON(&fbdo, path.c_str())) continue;
    FirebaseJson &cmd = fbdo.to<FirebaseJson>();
    FirebaseJsonData d;
    bool open = false; double ts = 0; String src = "";
    if (cmd.get(d, "open"))      open = d.to<bool>();
    if (cmd.get(d, "source"))    src = d.to<String>();
    if (cmd.get(d, "timestamp")) ts = d.to<double>();
    if (ts != g.lastCmdTs) {
      bool firstRead = (g.lastCmdTs == 0);  // ignore the old command left in the database after a reboot
      g.lastCmdTs = ts;
      if (!firstRead && src == "manual") {
        setGate(i, open, false);            // dashboard override
        manualUntil = millis() + MANUAL_HOLD_MS;
      }
    }
  }
}

void publishAll() {
  // Gate status (+ log automatic moves so the dashboard shows "Automatic: open")
  for (int i = 0; i < GATE_COUNT; i++) {
    Gate &g = gates[i];
    String path = String("/floodgates/") + g.id;
    if (g.autoPending) {
      FirebaseJson c;
      c.set("open", g.isOpen);
      c.set("source", "auto");
      c.set("timestamp/.sv", "timestamp");
      if (Firebase.RTDB.setJSON(&fbdo, (path + "/command").c_str(), &c)) g.autoPending = false;
    }
    FirebaseJson json;
    json.set("open", g.isOpen);
    json.set("timestamp/.sv", "timestamp");
    if (!Firebase.RTDB.setJSON(&fbdo, (path + "/status").c_str(), &json))
      Serial.println("Write failed: " + fbdo.errorReason());
  }

  // Basin sensor data
  FirebaseJson m;
  m.set("liquidDetected", xkcWet);
  m.set("stormWarning", stormWarning);
  m.set("ultrasonicActive", awake);
  m.set("state", awake ? "awake" : "monitoring");
  if (bmpOk) {
    m.set("pressureHpa", pressureHpa);
    m.set("temperatureC", temperatureC);
  }
  bool haveLevel = awake && levelValid;
  if (haveLevel) {
    m.set("waterLevelCm", waterLevelCm);
    m.set("tankPercent", waterLevelCm / TANK_HEIGHT_CM * 100.0f);
    m.set("volumeL", TANK_LENGTH_CM * TANK_WIDTH_CM * waterLevelCm / 1000.0f);
  }
  m.set("timestamp/.sv", "timestamp");
  if (!Firebase.RTDB.setJSON(&fbdo, MODULE_PATH, &m))
    Serial.println("Module write failed: " + fbdo.errorReason());
  if (haveLevel) Firebase.RTDB.pushJSON(&fbdo, READINGS_PATH, &m);   // history for rise rate (only while awake)
}

// ---------- 7. START ----------
void setup() {
  Serial.begin(115200);

  for (Gate &g : gates) { pinMode(g.pin, OUTPUT); digitalWrite(g.pin, CLOSED_LEVEL); }
  pinMode(XKC_PIN, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Wire.begin(21, 22);
  bmpOk = bmp.begin(0x76) || bmp.begin(0x77);
  Serial.println(bmpOk ? "BMP280 ready" : "BMP280 NOT FOUND - check wiring/address");
  if (bmpOk) {
    pressureHpa = bmp.readPressure() / 100.0f;
    temperatureC = bmp.readTemperature();
    stormBasePressure = pressureHpa;       // first storm comparison happens one window from now
    tStorm = millis();
  }

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) { delay(500); Serial.print("."); }
  Serial.println(WiFi.status() == WL_CONNECTED ? "\nConnected: " + WiFi.localIP().toString() : "\nNo Wi-Fi yet - sensors and gates still run");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASSWORD;
  config.token_status_callback = tokenStatusCallback;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
  Firebase.RTDB.setReadTimeout(&fbdo, 3000);   // don't let a slow server stall the loop for long
}

// ---------- 8. MAIN LOOP ----------
// Sensors and gate logic run first and never wait on the network.
void loop() {
  unsigned long now = millis();

  if (now - tSensor >= SENSOR_MS) {
    tSensor = now;
    readSensors();
    updateAutoControl();
    Serial.printf("wet=%d P=%.1f storm=%d awake=%d level=%.1f gate1=%d gate2=%d\n",
                  xkcWet, pressureHpa, stormWarning, awake, levelValid ? waterLevelCm : -1.0f,
                  gates[0].isOpen, gates[1].isOpen);
  }

  if (!Firebase.ready()) return;

  if (now - tCommand >= COMMAND_MS) { tCommand = now; pollCommands(); }
  if (now - tPublish >= PUBLISH_MS) { tPublish = now; publishAll(); }
}