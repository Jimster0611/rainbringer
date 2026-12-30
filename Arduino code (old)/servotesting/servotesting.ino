#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// ---------- servos ----------
const uint8_t PAN_CH  = 0;     // left / right servo
const uint8_t TILT_CH = 4;     // up / down servo
const int SERVOMIN = 125;      // MG996R pulse at -90
const int SERVOMAX = 490;      // MG996R pulse at +90

const int PAN_RANGE  = 45;     // degrees left/right of centre
const int TILT_RANGE = 15;     // degrees up/down of centre

// SPEED: ms per degree -> bigger number = slower
const int PAN_DELAY  = 40;     // left/right speed  (was 15)
const int TILT_DELAY = 50;     // up/down speed     (was 15)

// ---------- relay / water gun ----------
const int  RELAY_PIN        = 7;
const bool RELAY_ACTIVE_LOW = true;
const bool FIRE_ENABLED     = true;
const int  FIRE_MS          = 100;
int panPos = 0, tiltPos = 0;

void writeServo(uint8_t ch, int deg) {
  deg = constrain(deg, -90, 90);
  pwm.setPWM(ch, 0, map(deg, -90, 90, SERVOMIN, SERVOMAX));
}

void moveTo(uint8_t ch, int &cur, int target, int stepDelay) {
  while (cur != target) {
    cur += (target > cur) ? 1 : -1;
    writeServo(ch, cur);
    delay(stepDelay);
  }
}

void pan(int target)  { moveTo(PAN_CH,  panPos,  target, PAN_DELAY);  }
void tilt(int target) { moveTo(TILT_CH, tiltPos, target, TILT_DELAY); }

void relay(bool on) {
  digitalWrite(RELAY_PIN, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void fire() {
  if (!FIRE_ENABLED) return;
  relay(true);
  delay(FIRE_MS);
  relay(false);
}

void nod() {
  tilt( TILT_RANGE);
  tilt(-TILT_RANGE);
  tilt(0);
}

void setup() {
  relay(false);
  pinMode(RELAY_PIN, OUTPUT);
  relay(false);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  writeServo(PAN_CH, 0);
  writeServo(TILT_CH, 0);
  delay(1000);
}

void loop() {
  pan(-PAN_RANGE);  nod();           delay(800);   // left   - no shot
  pan(0);           nod();  fire();  delay(800);   // centre - SHOOTS (only shot)
  pan( PAN_RANGE);  nod();           delay(800);   // right  - no shot
  pan(0);                                          // back to centre - no shot

  delay(5000);                                     // wait 5 s before next round
}