/*
  Floodgate CONTROLLER (one ESP32) - drives all 4 solenoids.

  It does NOT read any sensors itself. It reads what the two sensor boards upload to Firebase
  (modules/module1/latest = left basin, modules/module2/latest = right basin) and decides
  which gates to open. Dashboard buttons (manual commands) override the automatic rules.

  Automatic rules, per basin:
    - XKC sensor wet                 -> open gate 1 only
    - water level above half (14 cm) -> open BOTH gates
    - XKC dry for a few seconds      -> close both gates

  Relays (change to match your wiring):
    left1 = pin 26, left2 = pin 27, right1 = pin 32, right2 = pin 33

  Library: Firebase Arduino Client Library for ESP8266 and ESP32 (Mobizt)
*/
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

#define WIFI_SSID       "SLT-Fiber-2.4G_0d08"
#define WIFI_PASSWORD   "feed5264"
#define API_KEY         "AIzaSyCWqIjOiM6OnCOQkG7H7Lt9WjwtTNX6Mb4"
#define DATABASE_URL    "https://flood-detection-system-b189e-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define DEVICE_EMAIL    "gaveenpremadasa204@gmail.com"
#define DEVICE_PASSWORD "Gaveen123"

// Gates 0,1 = left basin   Gates 2,3 = right basin
const char* GATE_ID[4]  = {"left1", "left2", "right1", "right2"};
const int   GATE_PIN[4] = {26, 27, 32, 33};
const char* MODULE[2]   = {"module1", "module2"};     // sensor board of each basin

const int OPEN_LEVEL   = HIGH;           // relay pin level that opens a gate (verify active-HIGH vs active-LOW)
const int CLOSED_LEVEL = LOW;

// Tank (cm)
const float TANK_HEIGHT_CM     = 28.0;
const float HALF_LEVEL_CM      = TANK_HEIGHT_CM / 2.0;   // above this -> both gates
const float HALF_MARGIN_CM     = 1.0;                    // must fall 1 cm below half before gate 2 closes again

// Timing (seconds)
const int SENSOR_EVERY   = 3;            // read the sensor boards' data
const int COMMAND_EVERY  = 3;            // check dashboard buttons
const int PUBLISH_EVERY  = 5;            // report gate status
const int DRY_CONFIRM    = 5;            // XKC must stay dry this long before gates close
const int MANUAL_HOLD    = 120;          // after a dashboard button, auto control leaves that gate alone this long
const int SENSOR_TIMEOUT = 30;           // sensor board data older than this is ignored

// ---------- 2. VARIABLES ----------
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// Gates
bool   gateOpen[4]        = {false, false, false, false};
bool   autoChanged[4]     = {false, false, false, false};  // automatic move not yet reported to Firebase
bool   commandSeen[4]     = {false, false, false, false};
double lastCommandTime[4] = {0, 0, 0, 0};
int    manualHold[4]      = {0, 0, 0, 0};

// Data from each basin's sensor board
bool   xkcWet[2]          = {false, false};
float  waterLevelCm[2]    = {0, 0};
bool   levelKnown[2]      = {false, false};     // false while the ultrasonic is asleep
int    drySeconds[2]      = {0, 0};
bool   bothMode[2]        = {false, false};     // true while both gates of the basin should be open

// "Is the sensor board still alive?" We can't compare clocks, so we watch whether its timestamp keeps changing.
double lastModuleTime[2]     = {0, 0};
bool   moduleSeen[2]         = {false, false};  // timestamp has changed at least once since boot
int    secondsSinceUpdate[2] = {0, 0};

unsigned long lastTick = 0;
unsigned long seconds = 0;

// ---------- 3. GATES ----------
void setGate(int i, bool open, bool byAuto) {
  if (gateOpen[i] == open) return;
  gateOpen[i] = open;
  digitalWrite(GATE_PIN[i], open ? OPEN_LEVEL : CLOSED_LEVEL);
  if (byAuto) autoChanged[i] = true;
  Serial.printf("%s -> %s (%s)\n", GATE_ID[i], open ? "OPEN" : "CLOSED", byAuto ? "auto" : "manual");
}

// Automatic move, unless a dashboard button took control of this gate recently
void autoGate(int i, bool open) {
  if (manualHold[i] > 0) return;
  setGate(i, open, true);
}

// ---------- 4. AUTOMATIC RULES ----------
void updateGates(int side) {
  bool fresh = moduleSeen[side] && secondsSinceUpdate[side] < SENSOR_TIMEOUT;
  if (!fresh) return;                                  // sensor board silent: keep gates as they are

  int g1 = side * 2, g2 = side * 2 + 1;

  // Above half -> both gates. Needs to fall a little below half to leave this mode (stops flicker).
  if (levelKnown[side] && waterLevelCm[side] > HALF_LEVEL_CM) bothMode[side] = true;
  else if (!levelKnown[side] || waterLevelCm[side] < HALF_LEVEL_CM - HALF_MARGIN_CM) bothMode[side] = false;

  if (bothMode[side]) {
    autoGate(g1, true);
    autoGate(g2, true);
  } else if (xkcWet[side]) {
    autoGate(g1, true);                                // XKC triggered -> only one gate
    autoGate(g2, false);
  } else if (drySeconds[side] >= DRY_CONFIRM) {
    autoGate(g1, false);                               // water is gone -> close both
    autoGate(g2, false);
  }
}

// ---------- FIREBASE ----------
bool writeJson(const String& path, FirebaseJson& json) {
  bool ok = Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json);
  if (!ok) Serial.printf("RTDB error (%s): %s\n", path.c_str(), fbdo.errorReason().c_str());
  return ok;
}

// Read the latest data uploaded by a basin's sensor board
void fetchSensors(int side) {
  String path = String("/modules/") + MODULE[side] + "/latest";
  if (!Firebase.RTDB.getJSON(&fbdo, path.c_str())) return;
  FirebaseJson &json = fbdo.to<FirebaseJson>();
  FirebaseJsonData d;

  if (json.get(d, "timestamp")) {
    double t = d.to<double>();
    if (lastModuleTime[side] != 0 && t != lastModuleTime[side]) {   // a NEW upload arrived
      moduleSeen[side] = true;
      secondsSinceUpdate[side] = 0;
    }
    lastModuleTime[side] = t;
  }
  if (json.get(d, "liquidDetected")) xkcWet[side] = d.to<bool>();
  levelKnown[side] = json.get(d, "waterLevelCm");                   // missing while the ultrasonic sleeps
  if (levelKnown[side]) waterLevelCm[side] = d.to<float>();
}

// Look for a new "manual" command from the dashboard
void pollCommands() {
  for (int i = 0; i < 4; i++) {
    String path = String("/floodgates/") + GATE_ID[i] + "/command";

    if (!Firebase.RTDB.getDouble(&fbdo, (path + "/timestamp").c_str())) {
      if (fbdo.dataType() == "null") commandSeen[i] = true;         // no command stored yet
      continue;
    }
    double t = fbdo.to<double>();
    if (t == lastCommandTime[i]) continue;                          // nothing new
    lastCommandTime[i] = t;

    if (!commandSeen[i]) { commandSeen[i] = true; continue; }       // old command from before a reboot: ignore

    if (!Firebase.RTDB.getString(&fbdo, (path + "/source").c_str())) continue;
    if (fbdo.to<String>() != "manual") continue;                    // our own automatic log entry
    if (!Firebase.RTDB.getBool(&fbdo, (path + "/open").c_str())) continue;

    setGate(i, fbdo.to<bool>(), false);
    manualHold[i] = MANUAL_HOLD;
  }
}

void publishAll() {
  for (int i = 0; i < 4; i++) {
    String path = String("/floodgates/") + GATE_ID[i];

    if (autoChanged[i]) {                                           // let the dashboard show "Automatic: open"
      FirebaseJson cmd;
      cmd.set("open", gateOpen[i]);
      cmd.set("source", "auto");
      cmd.set("timestamp/.sv", "timestamp");
      if (writeJson(path + "/command", cmd)) autoChanged[i] = false;
    }

    FirebaseJson status;
    status.set("open", gateOpen[i]);
    status.set("timestamp/.sv", "timestamp");
    writeJson(path + "/status", status);
  }
}

// ---------- 5. START ----------
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 4; i++) {                        // all gates start closed
    pinMode(GATE_PIN[i], OUTPUT);
    digitalWrite(GATE_PIN[i], CLOSED_LEVEL);
  }

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected" : " failed (will keep retrying)");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASSWORD;
  config.token_status_callback = tokenStatusCallback;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
  Firebase.RTDB.setReadTimeout(&fbdo, 3000);
}

// ---------- 6. MAIN LOOP (once per second) ----------
void loop() {
  if (millis() - lastTick < 1000) return;
  lastTick = millis();
  seconds++;

  for (int i = 0; i < 4; i++) if (manualHold[i] > 0) manualHold[i]--;
  for (int s = 0; s < 2; s++) {
    secondsSinceUpdate[s]++;
    drySeconds[s] = xkcWet[s] ? 0 : drySeconds[s] + 1;
    updateGates(s);
  }

  Serial.printf("L: wet=%d level=%.1f gates=%d%d | R: wet=%d level=%.1f gates=%d%d\n",
                xkcWet[0], levelKnown[0] ? waterLevelCm[0] : -1.0, gateOpen[0], gateOpen[1],
                xkcWet[1], levelKnown[1] ? waterLevelCm[1] : -1.0, gateOpen[2], gateOpen[3]);

  if (WiFi.status() != WL_CONNECTED || !Firebase.ready()) return;
  if (seconds % SENSOR_EVERY == 0)  { fetchSensors(0); fetchSensors(1); }
  if (seconds % COMMAND_EVERY == 1) pollCommands();
  if (seconds % PUBLISH_EVERY == 0) publishAll();
}
