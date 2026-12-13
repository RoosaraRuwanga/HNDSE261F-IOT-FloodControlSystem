#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

// ---------- 1. SETTINGS (edit these) ----------
#define WIFI_SSID "Mona"
#define WIFI_PASSWORD "Monafeb102007"
#define API_KEY         "AIzaSyCWqIjOiM6OnCOQkG7H7Lt9WjwtTNX6Mb4"
#define DATABASE_URL    "https://flood-detection-system-b189e-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define DEVICE_EMAIL    "monawazeer04@gmail.com"      
#define DEVICE_PASSWORD "Monafeb102007"
#define SIDE_LEFT


#define OPEN_LEVEL   HIGH 
#define CLOSED_LEVEL LOW


struct Gate { const char* id; int pin; bool isOpen; };
#ifdef SIDE_LEFT
Gate gates[] = { {"left1", 26, false}, {"left2", 27, false} };
#else
Gate gates[] = { {"right1", 26, false}, {"right2", 27, false} };
#endif

// ---------- 2. VARIABLES ----------
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ---------- 3. START ----------
void setup() {
  Serial.begin(115200);

  // Start with every gate closed
  for (Gate &g : gates) {
    pinMode(g.pin, OUTPUT);
    digitalWrite(g.pin, CLOSED_LEVEL);
  }

  WiFi.begin("Mona", "Monafeb102007");
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nConnected: " + WiFi.localIP().toString());

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASSWORD;
  config.token_status_callback = tokenStatusCallback;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);   // reconnects by itself if the Wi-Fi drops
}

// ---------- 4. MAIN LOOP (every 5 seconds) ----------
void loop() {
  if (!Firebase.ready()) { delay(1000); return; }

  for (Gate &g : gates) {
    String path = String("/floodgates/") + g.id;

    // 1. Has the dashboard (or a sensor module) asked for a change?
    if (Firebase.RTDB.getBool(&fbdo, (path + "/command/open").c_str())) {
      bool wantOpen = fbdo.boolData();
      if (wantOpen != g.isOpen) {
        digitalWrite(g.pin, wantOpen ? OPEN_LEVEL : CLOSED_LEVEL);
        g.isOpen = wantOpen;
        Serial.printf("%s -> %s\n", g.id, wantOpen ? "OPEN" : "CLOSED");
      }
    }

    // 2. Report the state. This also tells the dashboard the controller is online.
    FirebaseJson json;
    json.set("open", g.isOpen);
    json.set("timestamp/.sv", "timestamp");
    if (!Firebase.RTDB.setJSON(&fbdo, (path + "/status").c_str(), &json))
      Serial.println("Write failed: " + fbdo.errorReason());
  }

  delay(5000);
}