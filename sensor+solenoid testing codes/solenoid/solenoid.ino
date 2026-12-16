const int RELAY_PIN = 26;

void relayOn()
{
  pinMode(RELAY_PIN, OUTPUT); digitalWrite(RELAY_PIN, LOW);
}
void relayOff()
{
  pinMode(RELAY_PIN, INPUT);
}
void setup()
{
  relayOff();
}

void loop()
{
  relayOn();
  delay(2000);
  relayOff();
  delay(2000);
}
