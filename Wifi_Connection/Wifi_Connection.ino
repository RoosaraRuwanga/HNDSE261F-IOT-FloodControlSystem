#include <WiFi.h>

const char* WIFI_SSID     = "Mona";
const char* WIFI_PASSWORD = "Monafeb102007";

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\nWi-Fi connection timed out");
  }
}

void loop() {}