/*
  ESP32 mini elevator (3 floors) - stepper + call buttons + limit switch + OLED
  K iTech Review (TikTok) / Kham iTech Lab (YouTube, Facebook)

  Stepper : 28BYJ-48 + ULN2003   IN1..IN4 -> GPIO 19, 18, 5, 17   (driver powered from 5V)
  Buttons : floor 1/2/3 -> GPIO 32, 33, 25   (other leg to GND, INPUT_PULLUP)
  Limit   : bottom limit switch (COM -> GND, NO -> GPIO 26)  pressed = LOW
  OLED    : SSD1306 128x64 I2C  SDA -> 21, SCL -> 22, VCC 3.3V
  Buzzer  : optional active buzzer on GPIO 27 (-1 = none)

  Library : "Adafruit SSD1306" (+ "Adafruit GFX") from Library Manager
*/
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- settings ----------
const int FLOORS = 3;
const long STEPS_PER_FLOOR = 6500;      // calibrate: half-steps to lift the car one floor
                                         // (28BYJ-48 = 4096 half-steps/turn, spool 20 mm ~ 63 mm/turn, floor 10 cm)
const unsigned int STEP_US = 1200;       // time per half-step (smaller = faster; < 900 may skip)
const bool UP_IS_CW = true;              // flip if the car goes the wrong way
const unsigned long DOOR_MS = 2000;      // stop time at each floor
const long HOMING_MAX_STEPS = STEPS_PER_FLOOR * (FLOORS + 1);

const int IN_PINS[4]  = {19, 18, 5, 17};
const int BTN_PINS[3] = {32, 33, 25};
const int LIMIT_PIN   = 26;
const int BUZZER_PIN  = 27;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);

// 28BYJ-48 half-step sequence
const uint8_t SEQ[8][4] = {
  {1,0,0,0},{1,1,0,0},{0,1,0,0},{0,1,1,0},{0,0,1,0},{0,0,1,1},{0,0,0,1},{1,0,0,1}
};

long position = 0;          // half-steps above floor 1
int  seqIdx = 0;
long target = 0;
int  direction = 0;         // +1 up, -1 down, 0 idle
int  lastDir = 1;           // remembered while stopped at a floor
bool requests[FLOORS] = {false, false, false};
unsigned long lastStep = 0, doorUntil = 0;
bool lastBtn[3] = {HIGH, HIGH, HIGH};
unsigned long btnTime[3] = {0, 0, 0};

void coils(bool on) {
  for (int i = 0; i < 4; i++) digitalWrite(IN_PINS[i], on ? SEQ[seqIdx][i] : LOW);
}

void stepOnce(int dir) {                     // dir +1 = up
  int d = UP_IS_CW ? dir : -dir;
  seqIdx = (seqIdx + (d > 0 ? 1 : 7)) % 8;
  coils(true);
  position += dir;
}

void beep(int ms) {
  if (BUZZER_PIN < 0) return;
  digitalWrite(BUZZER_PIN, HIGH); delay(ms); digitalWrite(BUZZER_PIN, LOW);
}

int currentFloor() {                         // 1..FLOORS (nearest)
  long f = (position + STEPS_PER_FLOOR / 2) / STEPS_PER_FLOOR;
  return constrain((int)f, 0, FLOORS - 1) + 1;
}

void drawScreen() {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(6);
  oled.setCursor(10, 8);
  oled.print(currentFloor());
  if (direction > 0) oled.fillTriangle(86, 34, 118, 34, 102, 6, SSD1306_WHITE);
  if (direction < 0) oled.fillTriangle(86, 10, 118, 10, 102, 38, SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(76, 50);
  oled.print("Q:");
  bool any = false;
  for (int i = 0; i < FLOORS; i++) if (requests[i]) { oled.print(" "); oled.print(i + 1); any = true; }
  if (!any) oled.print(" -");
  oled.display();
}

void home() {                                // go down until the bottom limit switch closes
  oled.clearDisplay(); oled.setTextSize(2); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(4, 24); oled.print("HOMING..."); oled.display();
  long n = 0;
  while (digitalRead(LIMIT_PIN) == HIGH && n < HOMING_MAX_STEPS) {
    stepOnce(-1); delayMicroseconds(STEP_US); n++;
  }
  coils(false);
  position = 0;
  Serial.println(n >= HOMING_MAX_STEPS ? "Homing: limit switch not found!" : "Homing OK");
}

// pick next floor: keep going the same way while there are requests ahead (like a real lift)
int nextFloor() {
  int cur = currentFloor() - 1;
  int dir = direction != 0 ? direction : lastDir;
  for (int pass = 0; pass < 2; pass++) {
    for (int f = cur; f >= 0 && f < FLOORS; f += dir) if (requests[f]) return f;
    dir = -dir;
  }
  return -1;
}

void readButtons() {
  for (int i = 0; i < 3 && i < FLOORS; i++) {
    bool v = digitalRead(BTN_PINS[i]);
    if (v != lastBtn[i] && millis() - btnTime[i] > 40) {      // debounce
      btnTime[i] = millis();
      lastBtn[i] = v;
      if (v == LOW) {
        requests[i] = true;
        Serial.print("Call floor "); Serial.println(i + 1);
        beep(30);
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) pinMode(IN_PINS[i], OUTPUT);
  for (int i = 0; i < 3; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);
  pinMode(LIMIT_PIN, INPUT_PULLUP);
  if (BUZZER_PIN >= 0) { pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW); }
  Wire.begin(21, 22);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("OLED not found (check 0x3C / wiring)");
  home();
  drawScreen();
}

void loop() {
  readButtons();

  if (direction == 0 && millis() > doorUntil) {               // idle -> pick next request
    int f = nextFloor();
    if (f >= 0) {
      target = (long)f * STEPS_PER_FLOOR;
      if (target == position) { requests[f] = false; beep(80); doorUntil = millis() + DOOR_MS; }
      else { direction = target > position ? 1 : -1; lastDir = direction; }
    }
  }

  if (direction != 0 && micros() - lastStep >= STEP_US) {     // move one half-step
    lastStep = micros();
    if (direction < 0 && digitalRead(LIMIT_PIN) == LOW) { position = 0; target = 0; }  // hit bottom: re-sync
    else stepOnce(direction);
    // passing a requested floor in the same direction? stop there too
    if (position % STEPS_PER_FLOOR == 0) {
      int f = position / STEPS_PER_FLOOR;
      if (f >= 0 && f < FLOORS && requests[f]) target = position;
    }
    if (position == target) {
      int f = position / STEPS_PER_FLOOR;
      requests[f] = false;
      direction = 0;
      coils(false);                                           // motor cool; gearbox holds the car
      beep(80);
      doorUntil = millis() + DOOR_MS;
      Serial.print("Arrived floor "); Serial.println(f + 1);
    }
  }

  // redraw only when something changes (OLED update is slow and would make the motor jerk)
  static int lastKey = -1;
  int key = currentFloor() * 100 + (direction + 1) * 10;
  for (int i = 0; i < FLOORS; i++) key += requests[i] << i;
  if (key != lastKey) { lastKey = key; drawScreen(); }
}
