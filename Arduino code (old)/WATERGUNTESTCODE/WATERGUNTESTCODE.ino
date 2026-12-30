// Water gun relay tester: fires once every 20 seconds
const int RELAY_PIN = 7;            // relay IN1
const bool ACTIVE_LOW = true;       // most 4-relay modules switch ON when IN is LOW
const unsigned long FIRE_MS = 500;  // squirt length (0.5 s)
const unsigned long WAIT_S  = 20;   // seconds between shots

void relay(bool on) {
  digitalWrite(RELAY_PIN, (on ^ ACTIVE_LOW) ? HIGH : LOW);
}

void setup() {
  relay(false);                 // set OFF level first...
  pinMode(RELAY_PIN, OUTPUT);   // ...then enable the pin (no click at startup)
  Serial.begin(9600);
  Serial.println("Relay tester ready. Relay is OFF.");
}

void loop() {
  for (int s = WAIT_S; s > 0; s--) {   // countdown so you know when it's coming
    Serial.print("Firing in ");
    Serial.print(s);
    Serial.println(" s");
    delay(1000);
  }
  Serial.println(">>> FIRE");
  relay(true);
  delay(FIRE_MS);
  relay(false);
  Serial.println("Relay OFF");
}