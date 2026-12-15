/*
  Flood basin controller (ESP32) - one board per basin.
  Left board : keep  #define SIDE_LEFT   -> gates left1/left2,   database node module1
  Right board: comment SIDE_LEFT out     -> gates right1/right2, database node module2

  Sensors (per basin):
    BMP280      I2C  SDA 21, SCL 22     always on (pressure + storm warning)
    XKC-Y25     pin 25                  always on (water present / not present)
    HC-SR04     TRIG 32, ECHO 33        only used while "awake"
    Relays      pin 26 (gate 1), 27 (gate 2)

  How it works:
    1. Every second the board reads the BMP280 and the XKC.
    2. If the XKC is wet, or the pressure has dropped (storm), the HC-SR04 wakes up and measures the water level.
    3. Water at half height -> gate 1 opens. 5 cm higher -> gate 2 opens too.
    4. When the XKC has been dry for 5 s, both gates close.
    5. Every 5 s the data is uploaded to Firebase, where the FloodWatch dashboard shows it.
       Every 3 s the board checks Firebase for a manual Open/Close from the dashboard.

  Libraries: Firebase Arduino Client Library for ESP8266 and ESP32 (Mobizt), Adafruit BMP280, Adafruit Unified Sensor
  !! HC-SR04 ECHO is 5 V. Use a voltage divider (e.g. 1k + 2k) before the ESP32 pin.
  !! Mount the XKC BELOW the half-level mark. It is the "water has gone down, close the gates" sensor.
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
#define SIDE_LEFT                        // comment out when flashing the RIGHT basin board

#ifdef SIDE_LEFT
const char* GATE_ID[2] = {"left1", "left2"};
const char* MODULE    = "module1";
#else
const char* GATE_ID[2] = {"right1", "right2"};
const char* MODULE    = "module2";
#endif

// Pins
const int XKC_PIN = 33;
const int TRIG_PIN = 18;
const int ECHO_PIN = 5;
const int GATE_PIN[2] = {26, 27};

const int OPEN_LEVEL   = HIGH;           // relay pin level that opens a gate
const int CLOSED_LEVEL = LOW;
const int XKC_WET_LEVEL = LOW;           // XKC pulls the pin LOW when it senses water. Use HIGH if your readings are inverted.

// Tank (cm). The dashboard uses the same numbers, so keep them identical there.
const float TANK_HEIGHT_CM = 28.0;
const float SENSOR_TO_FLOOR_CM = 32.0;   // ruler distance from the HC-SR04 face to the tank floor (must be 2 cm+ above the rim)
const float HALF_LEVEL_CM = TANK_HEIGHT_CM / 2.0;   // water this high -> gate 1 opens
const float BOTH_LEVEL_CM = HALF_LEVEL_CM + 5.0;    // water this high -> gate 2 opens too

// Timing (everything is counted in seconds)
const int COMMAND_EVERY = 3;             // check the dashboard for manual commands
const int PUBLISH_EVERY = 5;             // upload data
const int AWAKE_HOLD    = 60;            // keep the HC-SR04 on this long after the last trigger
const int DRY_CONFIRM   = 5;             // XKC must stay dry this long before the gates close
const int MANUAL_HOLD   = 120;           // after a manual command, automatic control pauses this long

// Storm warning: has pressure fallen by this much since the last check?
const float STORM_DROP_HPA = 1.0;
const int   STORM_WINDOW   = 900;        // seconds between checks (15 min)

const int ECHO_FAIL_LIMIT = 5;           // HC-SR04 gets no echo this many times in a row while wet -> assume tank is full

// ---------- 2. VARIABLES ----------
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
Adafruit_BMP280 bmp;

bool  gateOpen[2]    = {false, false};
bool  autoChanged[2] = {true, true};     // "automatic move not yet reported to Firebase". True at boot so the first upload
                                         // overwrites any old dashboard command instead of replaying it.
bool  bmpOk = false;
float pressureHpa = 0, temperatureC = 0, stormBasePressure = 0;
bool  stormWarning = false;

bool  xkcWet = false;
int   drySeconds = 0;                    // how long the XKC has been dry

bool  awake = false;                     // is the HC-SR04 switched on?
int   quietSeconds = 0;                  // seconds since the last trigger
float waterLevelCm = 0;
bool  levelValid = false;
int   echoFails = 0;

int   manualHold = 0;                    // seconds of automatic-control pause left
unsigned long lastTick = 0;
unsigned long seconds = 0;               // counts ticks of the main loop

// ---------- 3. GATES ----------
void setGate(int i, bool open, bool byAuto) {
  if (gateOpen[i] == open) return;
  gateOpen[i] = open;
  digitalWrite(GATE_PIN[i], open ? OPEN_LEVEL : CLOSED_LEVEL);
  if (byAuto) autoChanged[i] = true;
  Serial.printf("%s -> %s (%s)\n", GATE_ID[i], open ? "OPEN" : "CLOSED", byAuto ? "auto" : "manual");
}

// ---------- 4. SENSORS ----------
// Distance from the HC-SR04 in cm, or -1 if no usable echo.
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long echoTime = pulseIn(ECHO_PIN, HIGH, 30000);    // microseconds, 0 = timed out
  float cm = echoTime * 0.0343 / 2.0;                         // sound: 0.0343 cm/us, there and back
  return (cm < 2.0) ? -1 : cm;                                // under 2 cm the sensor can't read
}

void readSensors() {
  // Always-on sensors
  xkcWet = (digitalRead(XKC_PIN) == XKC_WET_LEVEL);
  drySeconds = xkcWet ? 0 : drySeconds + 1;

  if (bmpOk) {
    pressureHpa  = bmp.readPressure() / 100.0;
    temperatureC = bmp.readTemperature();
    if (seconds % STORM_WINDOW == 0) {                        // compare with the reading from one window ago
      stormWarning = (stormBasePressure - pressureHpa) >= STORM_DROP_HPA;
      stormBasePressure = pressureHpa;
    }
  }

  // Wake the HC-SR04 on any trigger, put it back to sleep when things are calm and the gates are shut
  if (xkcWet || stormWarning) { awake = true; quietSeconds = 0; }
  else quietSeconds++;
  if (awake && quietSeconds >= AWAKE_HOLD && !gateOpen[0] && !gateOpen[1]) { awake = false; levelValid = false; }

  // Measure the water level while awake
  if (awake) {
    float distance = readDistanceCm();
    if (distance > 0) {
      echoFails = 0;
      waterLevelCm = constrain(SENSOR_TO_FLOOR_CM - distance, 0.0, TANK_HEIGHT_CM);
      levelValid = true;
    } else if (++echoFails >= ECHO_FAIL_LIMIT && xkcWet) {
      waterLevelCm = TANK_HEIGHT_CM;                          // too close to read and the XKC is wet: treat as full
      levelValid = true;
    }
  }
}

// ---------- 5. AUTOMATIC GATES ----------
void updateGates() {
  if (manualHold > 0) { manualHold--; return; }               // a dashboard command is in charge for now
  if (!awake || !levelValid) return;

  if (waterLevelCm >= BOTH_LEVEL_CM) {
    setGate(0, true, true);
    setGate(1, true, true);
  } else if (waterLevelCm >= HALF_LEVEL_CM) {
    setGate(0, true, true);
  } else if (drySeconds >= DRY_CONFIRM) {                     // water is back down to the XKC
    setGate(0, false, true);
    setGate(1, false, true);
  }
}

// ---------- 6. FIREBASE ----------
// Dashboard buttons write /floodgates/<gate>/command = {open, source:"manual", timestamp}
void pollCommands() {
  for (int i = 0; i < 2; i++) {
    if (autoChanged[i]) continue;                             // our own move hasn't been reported yet, the old command is outdated
    String path = String("/floodgates/") + GATE_ID[i] + "/command";
    if (!Firebase.RTDB.getString(&fbdo, (path + "/source").c_str())) continue;
    if (fbdo.to<String>() != "manual") continue;
    if (!Firebase.RTDB.getBool(&fbdo, (path + "/open").c_str())) continue;
    bool wantOpen = fbdo.to<bool>();
    if (wantOpen != gateOpen[i]) {
      setGate(i, wantOpen, false);
      manualHold = MANUAL_HOLD;
    }
  }
}

void publishAll() {
  // Gates: /floodgates/<gate>/status (state) and /command (only when the board moved a gate itself)
  for (int i = 0; i < 2; i++) {
    String path = String("/floodgates/") + GATE_ID[i];
    if (autoChanged[i]) {
      FirebaseJson cmd;
      cmd.set("open", gateOpen[i]);
      cmd.set("source", "auto");
      cmd.set("timestamp/.sv", "timestamp");                  // ".sv": "timestamp" = let the server write the time
      if (Firebase.RTDB.setJSON(&fbdo, (path + "/command").c_str(), &cmd)) autoChanged[i] = false;
    }
    FirebaseJson status;
    status.set("open", gateOpen[i]);
    status.set("timestamp/.sv", "timestamp");
    Firebase.RTDB.setJSON(&fbdo, (path + "/status").c_str(), &status);
  }

  // Basin data: /modules/<module>/latest
  FirebaseJson data;
  data.set("liquidDetected", xkcWet);
  data.set("stormWarning", stormWarning);
  data.set("ultrasonicAwake", awake);
  if (bmpOk) {
    data.set("pressureHpa", pressureHpa);
    data.set("temperatureC", temperatureC);
  }
  if (awake && levelValid) data.set("waterLevelCm", waterLevelCm);   // only sent while the HC-SR04 is on
  data.set("timestamp/.sv", "timestamp");
  Firebase.RTDB.setJSON(&fbdo, (String("/modules/") + MODULE + "/latest").c_str(), &data);

  // History of readings (the dashboard uses the last two to tell if the water is rising fast)
  if (awake && levelValid) Firebase.RTDB.pushJSON(&fbdo, (String("/readings/") + MODULE).c_str(), &data);
}

// ---------- 7. START ----------
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 2; i++) { pinMode(GATE_PIN[i], OUTPUT); digitalWrite(GATE_PIN[i], CLOSED_LEVEL); }
  pinMode(XKC_PIN, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Wire.begin(22, 21);   // SDA = 22, SCL = 21
  bmpOk = bmp.begin(0x76) || bmp.begin(0x77);
  Serial.println(bmpOk ? "BMP280 ready" : "BMP280 NOT FOUND - check wiring");
  if (bmpOk) stormBasePressure = bmp.readPressure() / 100.0;

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) { delay(500); Serial.print("."); }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected" : " failed (sensors and gates still run)");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASSWORD;
  config.token_status_callback = tokenStatusCallback;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
  Firebase.RTDB.setReadTimeout(&fbdo, 3000);                  // don't wait long on a slow connection
}

// ---------- 8. MAIN LOOP ----------
// Once per second: sensors, then gates, then (if online) Firebase. The gates never depend on Wi-Fi.
void loop() {
  if (millis() - lastTick < 1000) return;
  lastTick = millis();
  seconds++;

  readSensors();
  updateGates();
  Serial.printf("wet=%d pressure=%.1f storm=%d awake=%d level=%.1f gate1=%d gate2=%d\n",
                xkcWet, pressureHpa, stormWarning, awake, levelValid ? waterLevelCm : -1.0, gateOpen[0], gateOpen[1]);

  if (!Firebase.ready()) return;
  if (seconds % COMMAND_EVERY == 0) pollCommands();
  if (seconds % PUBLISH_EVERY == 0) publishAll();
}