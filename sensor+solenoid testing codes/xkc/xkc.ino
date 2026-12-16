const int WATER_PIN = 33;
void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  pinMode(WATER_PIN, INPUT);

}

void loop() {
  // put your main code here, to run repeatedly:
  Serial.println(digitalRead(WATER_PIN) ? "HIGH" : "LOW");
  delay(500);

}
