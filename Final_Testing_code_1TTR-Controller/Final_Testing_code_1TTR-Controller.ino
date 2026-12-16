
// Library: Firebase Arduino Client Library for ESP8266 and ESP32 (Mobizt)
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

#define WIFI_SSID       "Galaxy A52s 5G 3197"
#define WIFI_PASSWORD   "12345678"
#define API_KEY         "AIzaSyCWqIjOiM6OnCOQkG7H7Lt9WjwtTNX6Mb4"
#define DATABASE_URL    "https://flood-detection-system-b189e-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define DEVICE_EMAIL    "monawazeer04@gmail.com"
#define DEVICE_PASSWORD "Monafeb102007"

// Gates 0,1 = left basin   Gates 2,3 = right basin
const char* GATE_ID[4]  = {"left1", "left2", "right1", "right2"};
const int   GATE_PIN[4] = {26, 27, 25, 32};
const char* MODULE[2]   = {"module1", "module2"};

const int OPEN_LEVEL   = HIGH; // gate is open when voltage is high/1
const int CLOSED_LEVEL = LOW; // gate is closed when voltage is low/0

// Tank (cm)
const float TANK_HEIGHT_CM     = 28.0;
const float HALF_LEVEL_CM      = TANK_HEIGHT_CM / 2.0; 
const float HALF_MARGIN_CM     = 1.0;

// Timing (seconds)
const int SENSOR_EVERY   = 3; 
const int COMMAND_EVERY  = 3;
const int PUBLISH_EVERY  = 5; 
const int DRY_CONFIRM    = 5; // XKC must stay dry this long before gates close
const int MANUAL_HOLD    = 120; // after a dashboard button, auto control leaves that gate alone this long
const int SENSOR_TIMEOUT = 30; // sensor board data older than this is ignored

// Variables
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

// check if sensor board still on
double lastModuleTime[2]     = {0, 0};
bool   moduleSeen[2]         = {false, false};  // timestamp has changed at least once since boot
int    secondsSinceUpdate[2] = {0, 0};

unsigned long lastTick = 0;
unsigned long seconds = 0;

// Gates
void setGate(int i, bool open, bool byAuto) {
  if (gateOpen[i] == open) return;
  gateOpen[i] = open;
  digitalWrite(GATE_PIN[i], open ? OPEN_LEVEL : CLOSED_LEVEL);
  if (byAuto) autoChanged[i] = true;
  Serial.printf("%s -> %s (%s)\n", GATE_ID[i], open ? "OPEN" : "CLOSED", byAuto ? "auto" : "manual");
}

// Automatic control
void autoGate(int i, bool open) {
  if (manualHold[i] > 0) return;
  setGate(i, open, true);
}
void updateGates(int side) {
  bool fresh = moduleSeen[side] && secondsSinceUpdate[side] < SENSOR_TIMEOUT;
  if (!fresh) return;

  int g1 = side * 2, g2 = side * 2 + 1;

  // Above half -> both gates. Needs to fall a little below half to leave this mode (stops flicker).
  if (levelKnown[side] && waterLevelCm[side] > HALF_LEVEL_CM) bothMode[side] = true;
  else if (!levelKnown[side] || waterLevelCm[side] < HALF_LEVEL_CM - HALF_MARGIN_CM) bothMode[side] = false;

  if (bothMode[side]) {
    autoGate(g1, true);
    autoGate(g2, true);
  } else if (xkcWet[side]) {
    autoGate(g1, true); 
    autoGate(g2, false);
  } else if (drySeconds[side] >= DRY_CONFIRM) {
    autoGate(g1, false);
    autoGate(g2, false);
  }
}

// Firebase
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
    if (lastModuleTime[side] != 0 && t != lastModuleTime[side]) {
      moduleSeen[side] = true;
      secondsSinceUpdate[side] = 0;
    }
    lastModuleTime[side] = t;
  }
  if (json.get(d, "liquidDetected")) xkcWet[side] = d.to<bool>();
  levelKnown[side] = json.get(d, "waterLevelCm");
  if (levelKnown[side]) waterLevelCm[side] = d.to<float>();
}

// manual commands from dashboard
void pollCommands() {
  for (int i = 0; i < 4; i++) {
    String path = String("/floodgates/") + GATE_ID[i] + "/command";

    // Read command timestamp; a null node means no command exists yet
    if (!Firebase.RTDB.getDouble(&fbdo, (path + "/timestamp").c_str())) {
      if (fbdo.dataType() == "null") commandSeen[i] = true;
      continue;
    }
    double t = fbdo.to<double>();
    if (t == lastCommandTime[i]) continue;   // already handled
    lastCommandTime[i] = t;

    // Ignore the command left over from before boot
    if (!commandSeen[i]) { commandSeen[i] = true; continue; }  

    // Only dashboard ("manual") commands are applied; "auto" ones are this device's own reports
    if (!Firebase.RTDB.getString(&fbdo, (path + "/source").c_str())) continue;
    if (fbdo.to<String>() != "manual") continue; 
    if (!Firebase.RTDB.getBool(&fbdo, (path + "/open").c_str())) continue;

    setGate(i, fbdo.to<bool>(), false);
    manualHold[i] = MANUAL_HOLD;   // pause auto control for this gate
  }
}

void publishAll() {
  for (int i = 0; i < 4; i++) {
    String path = String("/floodgates/") + GATE_ID[i];

    // Report automatic moves to the dashboard; retried next time if the write fails
    if (autoChanged[i]) { 
      FirebaseJson cmd;
      cmd.set("open", gateOpen[i]);
      cmd.set("source", "auto");
      cmd.set("timestamp/.sv", "timestamp");   // server fills in the time
      if (writeJson(path + "/command", cmd)) autoChanged[i] = false;
    }

    // Always publish current gate state
    FirebaseJson status;
    status.set("open", gateOpen[i]);
    status.set("timestamp/.sv", "timestamp");
    writeJson(path + "/status", status);
  }
}

void setup() {
  Serial.begin(115200);

  // Gate pins start CLOSED
  for (int i = 0; i < 4; i++) {
    pinMode(GATE_PIN[i], OUTPUT);
    digitalWrite(GATE_PIN[i], CLOSED_LEVEL);
  }

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setAutoReconnect(true);
  Serial.print("Connecting to Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {   // 20 s timeout
    delay(500);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected" : " failed (will keep retrying)");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASSWORD;
  config.token_status_callback = tokenStatusCallback;   // logs token status
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
  Firebase.RTDB.setReadTimeout(&fbdo, 3000);
}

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
