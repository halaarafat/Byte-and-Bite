// =====================================================================================
// Byte & Bite · AWV (Autonomous Waiter Vehicle)
// =====================================================================================
// Takes delivery tasks from the gateway over encrypted MQTT, drives the route using the
// gyro + wheel speed sensors, stops on the table's RFID card, counts the food on the tray
// with the load cell and returns to the kitchen by reversing the same route.
// Safety: hardwired E-stop, ultrasonic stop-and-wait, stall detection, operator commands.
//
// Files:     AWV.ino · secure_mqtt.h (same file on all three boards)
// Libraries: PicoMQTT (mlesniew), MFRC522
// Board:     ESP32 Dev Module · Serial 115200
// =====================================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <SPI.h>
#include <MFRC522.h>
#include <PicoMQTT.h>
#include "secure_mqtt.h"

struct Step { char t; int v; };   // route step: F B L R + cm / degrees
struct Msg  { char topic[24]; char payload[200]; };
enum Run { R_IDLE, R_AT_KITCHEN, R_GOING, R_AT_TABLE, R_RETURNING };
enum Mode { IDLE, MANUAL, TURN, DRIVE, SETTLE };

// ---------------- network ----------------
const char* SSID = "RestaurantNet";
const char* PASS = "YOUR_WIFI_PASSWORD";
const char* BROKER = "192.168.4.1";
const char* PAGE_USER = "staff";
const char* PAGE_PASS = "YOUR_PAGE_PASSWORD";   // the AWV page is only for staff

// ---------------- what is connected ----------------
const char* CARD_KITCHEN = "2B 32 75 53";
const char* CARD_T1      = "6A 9E 4F 83";
const char* CARD_T2      = "7B 78 A0 53";
const bool PAUSE_ON_LINK_LOSS = false;
const int BUMPER_PRESSED_LEVEL = HIGH;   // our switches: normally-closed chain
const bool ESTOP_WIRED = true, BUMPER_WIRED = false, SONAR_WIRED = true, RFID_WIRED = true, LOADCELL_WIRED = true, LCD_WIRED = true;

// ---------------- tuning ----------------
const int   DEF_DRIVE = 200, DEF_TURN = 190, DEF_SLOW = 130;   // motor power 0-255
const float DEF_CPC = 1.02, DEF_GSC = 1.00;   // cm per wheel count, gyro scale
float GYRO_SCALE = DEF_GSC, CM_PER_COUNT = DEF_CPC, KP = 4.0, TURN_EARLY = 4.0;
int   DRIVE_PWM = DEF_DRIVE, TURN_PWM = DEF_TURN, TURN_SLOW = DEF_TURN - 50, SLOW_PWM = DEF_SLOW;
int   OBST_CM = 25, EXTRA_CM = 15, APPROACH_CM = 30, BOOST_MAX = 120;
const bool RETURN_BY_REVERSING = true;
const char* DEF_R1 = "F150 L F50";
const char* DEF_R2 = "F350 L F50";

// ---------------- pins ----------------
const int PWMA = 14, AIN1 = 13, AIN2 = 33, PWMB = 25, BIN1 = 26, BIN2 = 27;   // left / right motors
const int ENC_L = 34, ENC_R = 35, TRIG = 32, ECHO = 36, BUMPER = 12, ESTOP = 39;   // bumper loop on D12
const bool BUZZER_ACTIVE_LOW = false;   // our buzzer: + on D4, - on GND -> HIGH = beep
const int BUZZER = 4, LED_R = 15, LED_G = 2, RF_SS = 5, RF_RST = 16, HX_DT = 17, HX_SCK = 3;

WebServer web(80);
Preferences prefs;
MFRC522 rfid(RF_SS, RF_RST);
String mqttId() { char b[16]; snprintf(b, sizeof(b), "awv-%04X", (unsigned)(esp_random() & 0xFFFF)); return String(b); }
PicoMQTT::Client mqtt(BROKER, 1883, mqttId().c_str(), nullptr, nullptr, 3000, 10000, 1500);
QueueHandle_t inQ, outQ;

volatile unsigned long countL = 0, countR = 0, lastL = 0, lastR = 0;
void IRAM_ATTR isrL() { unsigned long t = micros(); if (t - lastL > 2000) { countL++; lastL = t; } }
void IRAM_ATTR isrR() { unsigned long t = micros(); if (t - lastR > 2000) { countR++; lastR = t; } }

uint8_t mpu = 0; float bias = 0, heading = 0; int gyroSign = 1; unsigned long lastUs = 0;
char lastMsg[90] = "Starting";

const int MAXS = 24;
String routeTxt[3];
Step plan[MAXS * 2 + 2]; int nPlan = 0, cur = 0, table = 0;

// what the AWV is doing (these names go to the gateway)

Run run = R_IDLE;
const char* RUNNAME[] = {"IDLE", "AT_KITCHEN", "MOVING", "AT_TABLE", "RETURNING"};
bool paused = false; char pauseWhy[24] = "";

Mode mode = IDLE;
float targetH = 0, homeH = 0, turnFromH = 0;
int driveDir = 0, stepCm = 0; float doneCm = 0;
unsigned long startL = 0, startR = 0, taskStart = 0, lastCountMs = 0, lastCountSum = 0, settleUntil = 0, manUntil = 0;
bool estopLatched = false, blocked = false, held = false, returnAsked = false; unsigned long clearSince = 0;
int sonarNow = 999, closeHits = 0; unsigned long lastSonar = 0, beepUntil = 0;

// gateway task
int taskOrder = 0, taskTable = 0, taskPieces = 0; bool fromGateway = false;
volatile unsigned long gwHbAt = 0; volatile bool mqttUp = false;
unsigned long lastStatusAt = 0; bool statusDirty = true;

// RFID
bool rfidOk = false; String tagUid[3], lastUid = ""; unsigned long lastRfid = 0, lastUidAt = 0;
bool tagFound = false, creeping = false;

// load cell
long hxOffset = 0; float hxScale = 420.0, pieceG = 5.0, grams = 0; int pieces = 0, piecesShown = -1;
unsigned long lastHx = 0; float hxBuf[5]; int hxN = 0; bool hxOk = false;

// LCD
uint8_t lcdAddr = 0; char lcdNow[2][17] = {"", ""}; unsigned long lastLcd = 0;
unsigned long celebrateUntil = 0, sorryUntil = 0; bool sadReturn = false;   // face moods after events

// reliability + testing
int boost = 0; unsigned long bSum = 0, bMoveAt = 0, bAt = 0, lastWheelMs = 0, pausedAt = 0;
bool stuckRetried = false;
bool testMode = false; Step testPlan[MAXS]; int nTest = 0; float testCm = 0, testDeg = 0;
float lcAvg[6], lcHist[5], lcBase = 0; int lcN = 0, lcH = 0;

int finalDrive(); void nextStep(); void startStep(); void beep(int ms);

void side(int pwm, int in1, int in2, int v) { v = constrain(v, -255, 255); digitalWrite(in1, v > 0); digitalWrite(in2, v < 0); analogWrite(pwm, abs(v)); }
void motors(int l, int r) { side(PWMA, AIN1, AIN2, l); side(PWMB, BIN1, BIN2, r); }
bool found(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
void wr(uint8_t r, uint8_t v) { Wire.beginTransmission(mpu); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
float gyroZraw() {
  if (!mpu) return 0;
  Wire.beginTransmission(mpu); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom((int)mpu, 2); if (Wire.available() < 2) return 0;
  int16_t v = (Wire.read() << 8) | Wire.read(); return v / 65.5;
}
void gyroUpdate() {
  unsigned long now = micros(); float dt = (now - lastUs) / 1e6; lastUs = now;
  static unsigned long ws = 0; if (countL + countR != ws) { ws = countL + countR; lastWheelMs = millis(); }
  float r = gyroZraw();
  if (mode == IDLE && millis() - lastWheelMs > 1500 && fabs(r - bias) < 1.0) bias += (r - bias) * 0.002;   // standing still: follow the gyro's slow drift
  float z = (r - bias) * GYRO_SCALE * gyroSign; if (fabs(z) < 0.3) z = 0; heading += z * dt;
}
void calibrate() {
  motors(0, 0); mode = IDLE;
  if (!mpu) return;
  float s = 0; for (int i = 0; i < 400; i++) { s += gyroZraw(); delay(5); }
  bias = s / 400; heading = 0; targetH = homeH = 0; lastUs = micros();
  snprintf(lastMsg, sizeof(lastMsg), "Gyro zeroed: this direction = down the aisle");
}
float segCm() {
  unsigned long dl = countL - startL, dr = countR - startR, hi = max(dl, dr), lo = min(dl, dr);
  float c = (lo > 5 && lo * 2 > hi) ? (dl + dr) / 2.0 : hi; return c * CM_PER_COUNT;
}
int readSonar() {
  digitalWrite(TRIG, LOW); delayMicroseconds(3); digitalWrite(TRIG, HIGH); delayMicroseconds(10); digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 12000); return us ? (int)(us / 58) : 999;
}
bool estopDown() { return ESTOP_WIRED && digitalRead(ESTOP) == LOW; }
bool bumperHit() {
  if (!BUMPER_WIRED) return false;
  static bool state = false; static uint8_t n = 0; static unsigned long t = 0;
  if (millis() - t >= 5) {
    t = millis(); bool raw = digitalRead(BUMPER) == BUMPER_PRESSED_LEVEL;
    if (raw != state) { if (++n >= 6) { state = raw; n = 0; } } else n = 0;
  }
  return state;
}
void buzz(bool on) { digitalWrite(BUZZER, (on != BUZZER_ACTIVE_LOW) ? HIGH : LOW); }
void beep(int ms) { buzz(true); beepUntil = millis() + ms; }
bool linkOk() { return gwHbAt && millis() - gwHbAt < 3500; }

// ---------------- load cell (HX711, no library) ----------------
long hxRead() {
  if (digitalRead(HX_DT) == HIGH) return LONG_MIN;   // not ready: try again later (never blocks)
  long v = 0;
  noInterrupts();
  for (int i = 0; i < 24; i++) { digitalWrite(HX_SCK, HIGH); delayMicroseconds(1); v = (v << 1) | digitalRead(HX_DT); digitalWrite(HX_SCK, LOW); delayMicroseconds(1); }
  digitalWrite(HX_SCK, HIGH); delayMicroseconds(1); digitalWrite(HX_SCK, LOW);
  interrupts();
  if (v & 0x800000) v |= 0xFF000000;
  return v;
}
long hxAvgBlocking(int n) {
  long s = 0; int k = 0; unsigned long t0 = millis();
  while (k < n && millis() - t0 < 2000) { long v = hxRead(); if (v != LONG_MIN) { s += v; k++; } delay(2); }
  return k ? s / k : LONG_MIN;
}
void tare() {
  if (!LOADCELL_WIRED) return; long v = hxAvgBlocking(10);
  if (v != LONG_MIN) { hxOffset = v; lcN = 0; lcH = 0; lcBase = 0; grams = 0; if (pieces) { pieces = 0; statusDirty = true; } }
}
void loadUpdate() {
  if (!LOADCELL_WIRED || millis() - lastHx < 90) return;
  long v = hxRead(); if (v == LONG_MIN) return;
  lastHx = millis(); hxOk = true;
  static float r3[3]; static int k3 = 0;   // median of 3 removes single spikes
  r3[k3++ % 3] = (v - hxOffset) / hxScale; if (k3 < 3) return;
  float x = r3[0], y = r3[1], z = r3[2], med = max(min(x, y), min(max(x, y), z));
  lcAvg[lcN++ % 6] = med; if (lcN < 6) return;   // average of the last 6 (~0.6 s)
  float sum = 0; for (int i = 0; i < 6; i++) sum += lcAvg[i]; grams = sum / 6;
  lcHist[lcH++ % 5] = grams; if (lcH < 5) return;
  float lo = lcHist[0], hi = lcHist[0]; for (int i = 1; i < 5; i++) { lo = min(lo, lcHist[i]); hi = max(hi, lcHist[i]); }
  if (hi - lo > pieceG * 0.35) return;   // still changing: wait until it settles
  float diff = grams - lcBase;
  if (fabs(diff) >= pieceG * 0.4) {   // a real step: piece(s) added or removed
    float q = fabs(diff) / pieceG;
    int k = q < 1.7 ? 1 : (int)lroundf(q); if (diff < 0) k = -k;
    int np = max(0, pieces + k); if (np != pieces) { pieces = np; statusDirty = true; }
    lcBase = grams;
  } else {
    lcBase += diff * 0.1;   // tiny slow change = drift: follow it
    if (pieces == 0) hxOffset += (long)(grams * hxScale * 0.1);   // empty tray: keep zero at 0
  }
  if (pieces > 0 && grams < pieceG * 0.3) { pieces = 0; lcBase = grams; statusDirty = true; }   // tray clearly empty
}
float loadedG = 0;   // tray weight when the AWV left the kitchen
int traySend() {   // -1 = "not measured"
  if (!LOADCELL_WIRED || !hxOk) return -1;
  if (run == R_AT_TABLE && loadedG > 0.5 && grams < loadedG * 0.5) return 0;
  return pieces;
}

// ---------------- LCD 16x2 with PCF8574 backpack (no library) ----------------
void lcdWrite4(uint8_t v) { Wire.beginTransmission(lcdAddr); Wire.write(v | 0x08); Wire.endTransmission();
  Wire.beginTransmission(lcdAddr); Wire.write(v | 0x0C); Wire.endTransmission(); delayMicroseconds(1);
  Wire.beginTransmission(lcdAddr); Wire.write((v | 0x08) & ~0x04); Wire.endTransmission(); delayMicroseconds(50); }
void lcdSend(uint8_t b, bool data) { uint8_t rs = data ? 1 : 0; lcdWrite4((b & 0xF0) | rs); lcdWrite4(((b << 4) & 0xF0) | rs); }
void lcdBegin() {
  if (!LCD_WIRED) return;
  lcdAddr = found(0x27) ? 0x27 : found(0x3F) ? 0x3F : 0;
  if (!lcdAddr) { Serial.println("LCD not found (0x27 / 0x3F)"); return; }
  delay(50); lcdWrite4(0x30); delay(5); lcdWrite4(0x30); delayMicroseconds(150); lcdWrite4(0x30); lcdWrite4(0x20);
  lcdSend(0x28, false); lcdSend(0x0C, false); lcdSend(0x06, false); lcdSend(0x01, false); delay(2);
  lcdLoadFaces();
}
void lcdShow(const char* a, const char* b) {
  if (!lcdAddr) return;
  const char* l[2] = {a, b};
  for (int r = 0; r < 2; r++) {
    char pad[17]; snprintf(pad, sizeof(pad), "%-16.16s", l[r]);
    int pos = -1;
    for (int i = 0; i < 16; i++) {
      if (pad[i] == lcdNow[r][i]) continue;
      if (pos != i) lcdSend(0x80 | (r ? 0x40 : 0) | i, false);
      lcdSend((uint8_t)pad[i], true); lcdNow[r][i] = pad[i]; pos = i + 1;
    }
    lcdNow[r][16] = 0;
  }
}

// ---------------- LCD faces (eyes + mouth, from LCD_Faces) ----------------
const uint8_t EYE_OPEN = 0, EYE_HALF = 1, EYE_SHUT = 2, EYE_WINK = 3, M_SMILE = 4, M_FLAT = 5, M_WOW = 6, M_SAD = 7;
const uint8_t FACE_CHARS[8][8] = {
  {0b00000, 0b00100, 0b01110, 0b01110, 0b01110, 0b00100, 0b00000, 0b00000},   // open eye
  {0b00000, 0b00000, 0b00000, 0b01110, 0b01110, 0b00100, 0b00000, 0b00000},   // half eye (sleepy)
  {0b00000, 0b00000, 0b00000, 0b01110, 0b00000, 0b00000, 0b00000, 0b00000},   // closed eye
  {0b00000, 0b00000, 0b00100, 0b01010, 0b10001, 0b00000, 0b00000, 0b00000},   // wink  ^
  {0b00000, 0b00000, 0b10001, 0b10001, 0b01110, 0b00000, 0b00000, 0b00000},   // smile
  {0b00000, 0b00000, 0b00000, 0b01110, 0b00000, 0b00000, 0b00000, 0b00000},   // neutral mouth
  {0b00000, 0b00000, 0b00100, 0b01010, 0b01010, 0b00100, 0b00000, 0b00000},   // surprised  o
  {0b00000, 0b00000, 0b01110, 0b10001, 0b00000, 0b00000, 0b00000, 0b00000}};   // sad
void lcdLoadFaces() {
  if (!lcdAddr) return;
  lcdSend(0x40, false);   // start of custom-character memory
  for (int c = 0; c < 8; c++) for (int r = 0; r < 8; r++) lcdSend(FACE_CHARS[c][r], true);
  lcdSend(0x80, false);
}
void faceRow(char* out, const char* left, uint8_t le, uint8_t mo, uint8_t re, const char* right) {
  snprintf(out, 17, "%-5.5s %c %c %c %-4.4s", left, (char)(8 + le), (char)(8 + mo), (char)(8 + re), right);
}
void lcdFace(const char* top, uint8_t le, uint8_t mo, uint8_t re) { char b[17]; faceRow(b, "", le, mo, re, ""); lcdShow(top, b); }

int parseRoute(const String& s, Step* out, int maxN) {
  int n = 0, i = 0, L = s.length();
  while (i < L && n < maxN) {
    char c = toupper(s[i]);
    if (c == 'F' || c == 'B' || c == 'L' || c == 'R') {
      i++; int v = 0; bool num = false;
      while (i < L && isdigit(s[i])) { v = v * 10 + (s[i] - '0'); i++; num = true; }
      if (c == 'L' || c == 'R') { if (!num) v = 90; if (v < 5 || v > 360) return -1; }
      else if (!num || v < 1 || v > 800) return -1;
      out[n++] = {c, v};
    } else if (c == ' ' || c == ',') i++;
    else return -1;
  }
  return n;
}
int finalDrive() { for (int i = nPlan - 1; i >= 0; i--) if (plan[i].t == 'F' || plan[i].t == 'B') return i; return -1; }
int wantTag() { return run == R_GOING ? table : 0; }
bool wantKnown() { return !testMode && rfidOk && tagUid[wantTag()].length() > 0; }
const char* tagName(const String& u) {
  if (!u.length()) return "-";
  if (u == tagUid[0]) return "Kitchen"; if (u == tagUid[1]) return "T1"; if (u == tagUid[2]) return "T2";
  return "unknown card";
}

void setRun(Run r) { if (run != r) { run = r; statusDirty = true; } }
void say(const char* m) { snprintf(lastMsg, sizeof(lastMsg), "%s", m); Serial.println(lastMsg); }

void startStep() {
  if (cur >= nPlan) {
    motors(0, 0); mode = IDLE;
    if (testMode) {   // test drive finished
      testMode = false; setRun(R_IDLE); beep(150);
      snprintf(lastMsg, sizeof(lastMsg), "Test done: counted %.0f cm, turned %.0f deg", testCm, testDeg); return;
    }
    if (run == R_GOING) { setRun(R_AT_TABLE); beep(600); say("At the table - take your food"); }
    else { homeH = targetH; beep(150); say("Back at the kitchen");
           if (fromGateway) { fromGateway = false; taskOrder = 0; taskTable = 0; taskPieces = 0; } setRun(R_IDLE); }
    return;
  }
  Step& s = plan[cur];
  stuckRetried = false; bMoveAt = millis(); bSum = countL + countR; lastCountMs = millis(); lastCountSum = countL + countR;
  if (s.t == 'L' || s.t == 'R') { targetH += (s.t == 'L' ? s.v : -s.v); turnFromH = heading; mode = TURN; taskStart = millis(); }
  else { driveDir = (s.t == 'F') ? 1 : -1; stepCm = s.v; doneCm = 0; creeping = false; if (cur == finalDrive()) tagFound = false;
         startL = countL; startR = countR; mode = DRIVE; taskStart = lastCountMs = millis(); lastCountSum = countL + countR; }
  snprintf(lastMsg, sizeof(lastMsg), "Step %d/%d: %c%d", cur + 1, nPlan, s.t, s.v);
}
void buildReturn(const Step* done, int n) {
  Step tmp[MAXS * 2 + 2]; int k = 0;
  if (RETURN_BY_REVERSING) {
    for (int i = n - 1; i >= 0; i--) { Step s = done[i]; if (s.v <= 0) continue;
      s.t = s.t == 'F' ? 'B' : s.t == 'B' ? 'F' : s.t == 'L' ? 'R' : 'L'; tmp[k++] = s; }
  } else {
    tmp[k++] = {'L', 180};
    for (int i = n - 1; i >= 0; i--) { Step s = done[i]; if (s.t == 'L') s.t = 'R'; else if (s.t == 'R') s.t = 'L'; if (s.v > 0) tmp[k++] = s; }
    tmp[k++] = {'L', 180};
  }
  memcpy(plan, tmp, sizeof(Step) * k); nPlan = k; cur = 0;
}
void nextStep() {
  motors(0, 0);
  if (testMode && run == R_GOING) {   // remember what the test did (for calibration)
    if (mode == DRIVE) testCm += doneCm + segCm(); else if (mode == TURN && cur < nPlan) testDeg += plan[cur].v;
  }
  if (returnAsked && run == R_GOING) {
    returnAsked = false; int doneN = cur + 1;
    buildReturn(plan, doneN); setRun(R_RETURNING); paused = false;
    mode = SETTLE; settleUntil = millis() + 350; say("Returning to the kitchen");
    return;
  }
  cur++; mode = SETTLE; settleUntil = millis() + 350;
}
void pauseRoute(const char* why) {
  motors(0, 0); pausedAt = millis();
  if (mode == DRIVE) { doneCm += segCm(); }
  if (mode == TURN || mode == DRIVE || mode == SETTLE || mode == MANUAL) mode = IDLE;
  if (run == R_GOING || run == R_RETURNING) { paused = true; strncpy(pauseWhy, why, sizeof(pauseWhy) - 1); statusDirty = true; }
  say(why);
}
void continueRoute() {
  if (!paused) return;
  if (estopLatched) { say("E-STOP - release it, then Resume"); return; }
  if (bumperHit()) { say("Bumper still pressed"); return; }
  paused = false; statusDirty = true;
  if (cur >= nPlan) { startStep(); return; }
  Step& s = plan[cur];
  bMoveAt = millis(); bSum = countL + countR; lastCountMs = millis(); lastCountSum = countL + countR;
  if (s.t == 'L' || s.t == 'R') { turnFromH = heading; mode = TURN; taskStart = millis(); }
  else { startL = countL; startR = countR; mode = DRIVE; taskStart = lastCountMs = millis(); lastCountSum = countL + countR; }
  say("Continuing");
}
bool goTable(int t, bool gw) {
  if (!mpu) { say("No gyro - can't drive"); return false; }
  if (run != R_IDLE && run != R_AT_KITCHEN) { say("Not at the kitchen"); return false; }
  if (estopLatched) { say("E-STOP - release it, then Resume"); return false; }
  int n = parseRoute(routeTxt[t], plan, MAXS); if (n <= 0) { say("Route is empty or wrong"); return false; }
  nPlan = n; cur = 0; table = t; homeH = targetH = heading; fromGateway = gw; paused = false; held = false; testMode = false;   // the way it faces now = down the aisle
  loadedG = grams > 0.5 ? grams : 0;
  setRun(R_GOING); startStep(); return true;
}
void askReturn() {
  if (run != R_GOING) return;
  returnAsked = true; held = false;
  if (paused || mode == IDLE || mode == SETTLE) {
    if (cur < nPlan && (plan[cur].t == 'F' || plan[cur].t == 'B')) plan[cur].v = (int)(doneCm + 0.5);   // only the part we drove
    if (mode == SETTLE && cur < nPlan) plan[cur].v = 0;   // next step not started yet
    paused = false; nextStep();
  }
}
void goReturn() {
  if (run != R_AT_TABLE) return;
  Step fwd[MAXS]; int n = parseRoute(routeTxt[table], fwd, MAXS); if (n <= 0) return;
  buildReturn(fwd, n); setRun(R_RETURNING); paused = false; held = false; startStep();
}
void runTest(const String& r) {
  if (run != R_IDLE) { say("Test only when idle (tap Cancel first)"); return; }
  if (!mpu) { say("No gyro - can't drive"); return; }
  if (estopLatched) { say("E-STOP - release it, then Resume"); return; }
  int n = parseRoute(r, testPlan, MAXS); if (n <= 0) { say("Route not understood, e.g. F200 or F100 L F50"); return; }
  nTest = n; memcpy(plan, testPlan, sizeof(Step) * n); nPlan = n; cur = 0; table = 0;
  testMode = true; testCm = testDeg = 0; homeH = targetH = heading; fromGateway = false; paused = false; held = false;
  setRun(R_GOING); startStep();
}
void testBack() {   // undo the last test drive
  if (run != R_IDLE || nTest <= 0) { say("Run a test first (and wait until it stops)"); return; }
  buildReturn(testPlan, nTest); testMode = true; fromGateway = false; paused = false; held = false;
  setRun(R_RETURNING); startStep();
}
void updateBoost() {
  unsigned long sNow = countL + countR, now = millis();
  if (sNow != bSum) { bSum = sNow; bMoveAt = now; if (boost > 0 && now - bAt > 150) { boost = max(0, boost - 10); bAt = now; } }
  else if (now - bMoveAt > 250 && now - bAt > 200) { boost = min(boost + 25, BOOST_MAX); bAt = now; }
}

void runTurn() {
  float err = targetH - heading, moved = heading - turnFromH, want = targetH - turnFromH;
  if (fabs(moved) > 15 && fabs(want) > 15 && ((moved > 0) != (want > 0))) { gyroSign = -gyroSign; heading = turnFromH - moved; err = targetH - heading; }
  if (fabs(err) <= TURN_EARLY) { nextStep(); return; }
  updateBoost();
  int dir = err > 0 ? 1 : -1, p = min(255, (fabs(err) < 20 ? TURN_SLOW : TURN_PWM) + boost);   // full push from the start (spins need it)
  motors(-dir * p, dir * p);
  unsigned long sum = countL + countR;
  if (sum != lastCountSum) { lastCountSum = sum; lastCountMs = millis(); }
  else if (millis() - lastCountMs > 2500) { pauseRoute("STUCK"); return; }
  if (millis() - taskStart > 10000) pauseRoute("Turn timeout");
}
void runDrive() {
  float d = doneCm + segCm();
  if (returnAsked && run == R_GOING) { plan[cur].v = (int)(d + 0.5); nextStep(); return; }   // stop here, go back
  if (d >= stepCm) {
    if (cur == finalDrive() && wantKnown() && !tagFound && !creeping) { creeping = true; stepCm += EXTRA_CM; say("Looking for the card"); return; }
    nextStep(); return;
  }
  unsigned long sum = countL + countR;
  if (sum != lastCountSum) { lastCountSum = sum; lastCountMs = millis(); }
  else if (millis() - lastCountMs > 2500) { pauseRoute("STUCK"); return; }
  if (blocked) { motors(0, 0); bMoveAt = millis(); return; }
  updateBoost();
  bool approach = creeping || (cur == finalDrive() && wantKnown() && stepCm - d < APPROACH_CM);   // slow near the card so it reads it
  int base = approach ? SLOW_PWM : (stepCm - d < 10 ? max(SLOW_PWM, DRIVE_PWM - 50) : DRIVE_PWM);
  float ramp = min(1.0f, 0.6f + (millis() - taskStart) / 750.0f);
  base = min(255, (int)(base * ramp) + boost);
  int corr = (int)(KP * (heading - targetH)) * driveDir;
  motors(driveDir * base + corr, driveDir * base - corr);
}
void checkObstacle() {
  bool fwd = (mode == DRIVE && driveDir > 0);
  if (!SONAR_WIRED || !fwd) { if (blocked) { blocked = false; statusDirty = true; } closeHits = 0; return; }
  if (millis() - lastSonar < 60) return;
  lastSonar = millis(); sonarNow = readSonar();
  if (sonarNow < OBST_CM) {
    clearSince = 0;
    if (!blocked && ++closeHits >= 2) { blocked = true; motors(0, 0); beep(200); statusDirty = true; say("Obstacle - waiting"); }
  } else {
    closeHits = 0;
    if (blocked) { if (!clearSince) clearSince = millis(); if (millis() - clearSince > 1000) { blocked = false; statusDirty = true; say("Path clear"); } }
  }
  if (blocked) lastCountMs = millis();
}

void rfidBegin() {
  if (!RFID_WIRED) return;
  SPI.begin(18, 19, 23, RF_SS); rfid.PCD_Init(); rfid.PCD_SetAntennaGain(rfid.RxGain_max);   // strongest antenna
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  rfidOk = (v == 0x91 || v == 0x92 || v == 0x88 || v == 0xB2);
  Serial.printf("RFID reader 0x%02X -> %s\n", v, rfidOk ? "OK" : "NOT FOUND");
}
void rfidPoll() {
  if (!rfidOk || millis() - lastRfid < 40) return;
  lastRfid = millis();
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;
  char b[32]; int p = 0;
  for (byte i = 0; i < rfid.uid.size && p < 28; i++) p += snprintf(b + p, sizeof(b) - p, "%s%02X", i ? " " : "", rfid.uid.uidByte[i]);
  rfid.PICC_HaltA();
  lastUid = b; lastUidAt = millis();
  Serial.printf("Card %s (%s)\n", b, tagName(lastUid));
  if (mode == DRIVE && cur == finalDrive() && wantKnown() && lastUid == tagUid[wantTag()]) { tagFound = true; motors(0, 0); nextStep(); }
}
void learnTag(int k) {
  if (!rfidOk) { say("RFID reader not found"); return; }
  if (!lastUid.length() || millis() - lastUidAt > 15000) { say("Hold the card under the reader first"); return; }
  const char* key[3] = {"tk", "t1", "t2"};
  for (int i = 0; i < 3; i++) if (i != k && tagUid[i] == lastUid) { tagUid[i] = ""; prefs.putString(key[i], ""); }
  tagUid[k] = lastUid; prefs.putString(key[k], lastUid);
  snprintf(lastMsg, sizeof(lastMsg), "Card saved as %s", k == 0 ? "Kitchen" : k == 1 ? "T1" : "T2");
}

void onMqtt(const char* topic, const char* raw) {   // network task
  Msg m; uint8_t from = 0;
  int r = smq::open(topic, raw, m.payload, sizeof(m.payload), &from, !smq::isHeartbeat(topic));
  if (r != smq::OK) { static unsigned long w = 0; if (millis() - w > 2000) { w = millis(); Serial.printf("SECURITY: rejected %s (%s)\n", topic, smq::reason(r)); } return; }
  if (from != smq::ID_GATEWAY) return;   // only the gateway gives us orders
  if (!strcmp(topic, "gw/hb")) { gwHbAt = millis(); return; }
  strncpy(m.topic, topic, sizeof(m.topic) - 1); m.topic[sizeof(m.topic) - 1] = 0;
  xQueueSend(inQ, &m, 0);
}
void netTask(void*) {
  const char* subs[] = {"awv/task", "awv/go", "awv/done", "awv/cmd", "gw/hb"};
  for (auto t : subs) mqtt.subscribe(t, onMqtt);
  mqtt.begin();
  unsigned long hbAt = 0; static char sealed[480];
  for (;;) {
    bool wifi = WiFi.status() == WL_CONNECTED;
    static unsigned long ipAt = 0;   // print the AWV page address every 5 s
    if (millis() - ipAt > 5000) {   // every 5 s: what the network is doing
      ipAt = millis();
      if (!wifi) Serial.println("NET: Wi-Fi NOT connected");
      else Serial.printf("NET: Wi-Fi ok (AWV page http://%s) | MQTT %s | gateway heartbeat %s | rejected %lu\n",
                         WiFi.localIP().toString().c_str(), mqtt.connected() ? "CONNECTED" : "NOT connected",
                         gwHbAt && millis() - gwHbAt < 3500 ? "OK" : "missing", (unsigned long)smq::S.rejected);
    }
    if (wifi) mqtt.loop();
    mqttUp = wifi && mqtt.connected();
    if (mqttUp) {
      if (millis() - hbAt >= 500) { hbAt = millis(); if (smq::seal("awv/hb", "1", sealed, sizeof(sealed))) mqtt.publish("awv/hb", sealed); }
      Msg o; int k = 0;
      while (k < 4 && xQueueReceive(outQ, &o, 0) == pdTRUE) { if (smq::seal(o.topic, o.payload, sealed, sizeof(sealed))) mqtt.publish(o.topic, sealed); k++; }
    }
    vTaskDelay(5);
  }
}
void send(const char* topic, const char* payload) { Msg o; strncpy(o.topic, topic, sizeof(o.topic) - 1); o.topic[sizeof(o.topic) - 1] = 0; strncpy(o.payload, payload, sizeof(o.payload) - 1); o.payload[sizeof(o.payload) - 1] = 0; xQueueSend(outQ, &o, 0); }

const char* stateName() {   // what the gateway and kitchen see
  if (estopLatched || (paused && run != R_IDLE)) return "WAITING";
  if (blocked) return "OBSTACLE";
  if (run == R_GOING && cur == 0 && mode != DRIVE) return "LEAVING";
  return RUNNAME[run];
}
void sendStatus() {
  char b[180];
  snprintf(b, sizeof(b), "{\"state\":\"%s\",\"order\":%d,\"table\":%d,\"items\":%d,\"expected\":%d,\"bat\":-1}",
           stateName(), taskOrder, taskTable, traySend(), taskPieces);
  send("awv/status", b); lastStatusAt = millis(); statusDirty = false;
}
long jInt(const char* s, const char* key, long def) {
  char pat[20]; snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(s, pat); if (!p) return def; p = strchr(p + strlen(pat), ':'); if (!p) return def;
  return strtol(p + 1, nullptr, 10);
}
void handleGateway(const Msg& m) {
  const char* p = m.payload;
  if (!strcmp(m.topic, "awv/task")) {   // new delivery: get ready at the kitchen
    int o = jInt(p, "order", 0);
    if (run == R_AT_KITCHEN && o == taskOrder) { statusDirty = true; return; }   // same task again
    if (run != R_IDLE) { statusDirty = true; return; }   // busy: the gateway sees our state
    taskOrder = o; taskTable = jInt(p, "table", 0); taskPieces = jInt(p, "items", 0);
    if (taskTable < 1 || taskTable > 2) { say("Task for an unknown table"); return; }
    fromGateway = true; tare(); beep(120);
    setRun(R_AT_KITCHEN); snprintf(lastMsg, sizeof(lastMsg), "Load order #%d for T%d", taskOrder, taskTable); statusDirty = true;
  }
  else if (!strcmp(m.topic, "awv/go")) {   // cook tapped "All loaded"
    if (run == R_GOING || run == R_RETURNING) return;   // already on the way (repeated message)
    int o = jInt(p, "order", 0), t = jInt(p, "table", taskTable);
    if (run == R_AT_TABLE && o == taskOrder) { statusDirty = true; return; }   // already there
    if (o) taskOrder = o; taskTable = t;
    goTable(taskTable, true);
  }
  else if (!strcmp(m.topic, "awv/done")) {   // customer confirmed: go home
    if (run == R_AT_TABLE) { goReturn(); celebrateUntil = millis() + 4000; }
  }
  else if (!strcmp(m.topic, "awv/cmd")) {
    if (!strcmp(p, "HOLD")) { held = true; if (mode == TURN || mode == DRIVE) pauseRoute("HOLD (operator)"); statusDirty = true; }
    else if (!strcmp(p, "STOP")) { pauseRoute("STOP (operator)"); held = true; statusDirty = true; }
    else if (!strcmp(p, "RESUME")) { held = false; if (paused) continueRoute(); }
    else if (!strcmp(p, "RETURN")) {
      held = false;
      if (run == R_GOING || run == R_AT_TABLE) { sadReturn = true; sorryUntil = millis() + 3000; }   // order sent back
      if (run == R_AT_TABLE) goReturn();
      else if (run == R_GOING) askReturn();
      else if (run == R_AT_KITCHEN) { setRun(R_IDLE); taskOrder = 0; fromGateway = false; }
    }
  }
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>AWV</title>
<style>body{margin:0;font-family:system-ui,sans-serif;background:#fff6fa;color:#3a1c2c;text-align:center;user-select:none}
h1{background:#ec407a;color:#fff;margin:0;padding:12px;font-size:20px}.box{background:#fff;border:1px solid #f6cede;border-radius:14px;max-width:340px;margin:10px auto;padding:10px;text-align:left}
#st{font-size:20px;font-weight:800;color:#c2185b}.row{display:grid;grid-template-columns:1fr 1fr;gap:8px;max-width:340px;margin:8px auto}
button{font:inherit;font-weight:700;border:0;border-radius:12px;height:48px;background:#ec407a;color:#fff;font-size:16px;touch-action:none}
.w{background:#fff;color:#c2185b;border:2px solid #ec407a}.stop{background:#e53935;height:58px;font-size:21px;width:100%;max-width:340px}
input{width:100%;box-sizing:border-box;font-size:16px;padding:8px;border-radius:10px;border:1px solid #f6cede;margin:4px 0}
.pad{display:grid;grid-template-columns:repeat(3,60px);gap:8px;justify-content:center}small{color:#966e82}</style></head><body>
<h1>🤖 AWV · Byte &amp; Bite</h1>
<div class="box"><div id="st">…</div><div id="msg" style="font-weight:700">…</div>
<small>Gateway <b id="gw">–</b> · heading <b id="h">–</b>° · sonar <b id="so">–</b> · tray <b id="g">–</b> g = <b id="pc">–</b> pieces · card <b id="tg">–</b></small></div>
<div style="max-width:340px;margin:auto"><button class="stop" onclick="go('x')">■ STOP</button></div>
<div class="row"><button onclick="go('1')">Test: go T1</button><button onclick="go('2')">Test: go T2</button></div>
<div class="row"><button onclick="go('H')">Return</button><button onclick="go('C')">Continue</button></div>
<div class="row"><button class="w" onclick="go('R')">Resume (E-stop)</button><button class="w" onclick="go('K')">Cancel</button></div>
<div class="box"><b>Routes</b> <small>F150 = forward 150 cm · L / R = turn 90°</small>
T1 <input id="r1"><button class="w" style="width:100%;height:38px" onclick="save(1)">Save T1</button>
T2 <input id="r2"><button class="w" style="width:100%;height:38px;margin-top:4px" onclick="save(2)">Save T2</button></div>
<div class="box"><b>Test drive</b> <small>any route from where it stands: F200 · B50 · L · R45 · F100 L F50</small>
<input id="tr" value="F150"><div class="row"><button onclick="tst('run')">Run test</button><button class="w" onclick="tst('back')">Go back</button></div>
<small id="tres">–</small><br>
<b>Speeds</b> <small>80-255 (Slow = last 30 cm before a card)</small>
<div class="row" style="grid-template-columns:1fr 1fr 1fr"><input id="sd" placeholder="drive"><input id="stt" placeholder="turn"><input id="ss" placeholder="slow"></div>
<small>drive · turn · slow</small><button class="w" style="width:100%;height:38px" onclick="spd()">Save speeds</button>
<b>Calibrate</b> <small>after a test, measure what really happened</small>
<div class="row"><input id="mcm" placeholder="real cm"><button class="w" onclick="calD()">Fix distance</button></div>
<div class="row"><input id="mdeg" placeholder="real degrees"><button class="w" onclick="calT()">Fix turns</button></div>
<small id="cal"></small><button class="w" style="width:100%;height:38px;margin-top:4px" onclick="fetch('/set?reset=1').then(ld)">Reset speeds + calibration</button></div>
<div class="box"><b>RFID cards</b> <small>hold a card under the reader, then save it</small>
<div class="row" style="grid-template-columns:1fr 1fr 1fr"><button class="w" onclick="go('TK')">Kitchen</button><button class="w" onclick="go('T1')">T1</button><button class="w" onclick="go('T2')">T2</button></div><small id="tags"></small></div>
<div class="box"><b>Load cell</b> <small>empty tray → Tare · known weight → Calibrate · 1 food piece → Piece</small>
<div class="row"><button class="w" onclick="go('T')">Tare (empty)</button><button class="w" onclick="go('P')">This is 1 piece</button></div>
<small>Better: put SEVERAL pieces on (mixed food), type how many, tap Teach</small>
<div class="row"><input id="pn" type="number" min="1" max="20" placeholder="how many? e.g. 4"><button class="w" onclick="fetch('/piece?n='+$('pn').value)">Teach</button></div>
<input id="cg" placeholder="known weight in grams, e.g. 50"><button class="w" style="width:100%;height:38px" onclick="cal()">Calibrate</button></div>
<div class="box"><b>Manual</b> <small>hold to drive</small><div class="pad"><span></span><button data-c="w">▲</button><span></span><button data-c="a">◀</button><span></span><button data-c="d">▶</button><span></span><button data-c="s">▼</button><span></span></div>
<div class="row"><button class="w" onclick="go('z')">Zero gyro</button><span></span></div></div>
<script>var held=null,tm=null;function $(i){return document.getElementById(i)}
function go(c){fetch('/cmd?c='+encodeURIComponent(c)).catch(function(){})}
function save(t){fetch('/route?t='+t+'&r='+encodeURIComponent($('r'+t).value))}
function cal(){fetch('/cal?g='+encodeURIComponent($('cg').value))}
function tst(a){fetch('/test?a='+a+'&r='+encodeURIComponent($('tr').value))}
function spd(){fetch('/set?d='+$('sd').value+'&t='+$('stt').value+'&s='+$('ss').value).then(ld)}
function calD(){fetch('/calD?cm='+encodeURIComponent($('mcm').value)).then(ld)}
function calT(){fetch('/calT?deg='+encodeURIComponent($('mdeg').value)).then(ld)}
function ld(){fetch('/settings').then(function(r){return r.json()}).then(function(j){$('sd').value=j.d;$('stt').value=j.t;$('ss').value=j.s;$('cal').textContent='distance x'+j.cpc.toFixed(3)+' · turns x'+j.gsc.toFixed(3)})}
ld();
function start(c){held=c;go(c);clearInterval(tm);tm=setInterval(function(){go(held)},250)}function end(){if(!held)return;held=null;clearInterval(tm);go('x')}
document.querySelectorAll('[data-c]').forEach(function(b){var c=b.dataset.c;b.addEventListener('pointerdown',function(e){e.preventDefault();start(c)});['pointerup','pointerleave','pointercancel'].forEach(function(v){b.addEventListener(v,end)})});
fetch('/routes').then(function(r){return r.json()}).then(function(j){$('r1').value=j.r1;$('r2').value=j.r2});
setInterval(function(){fetch('/status').then(function(r){return r.json()}).then(function(s){$('st').textContent=s.st;$('msg').textContent=s.msg;$('gw').textContent=s.gw?'connected':'not connected';
$('h').textContent=s.h.toFixed(1);$('so').textContent=s.so>=999?'–':s.so;$('g').textContent=s.g.toFixed(1);$('pc').textContent=s.pc;$('tg').textContent=s.tg;$('tags').textContent=s.tags;$('tres').textContent='Last test: counted '+s.tc+' cm, turned '+s.tdg+'° · 1 piece = '+s.pg+' g'}).catch(function(){$('msg').textContent='No connection'})},600);
</script></body></html>)HTML";

bool authOk() { if (web.authenticate(PAGE_USER, PAGE_PASS)) return true; web.requestAuthentication(); return false; }
void manual(int l, int r) {
  if (estopLatched || run == R_GOING || run == R_RETURNING) return;
  if (mode == TURN || mode == DRIVE) return;
  mode = MANUAL; manUntil = millis() + 600; motors(l, r);
}
void command(const String& c) {
  int s = DRIVE_PWM;
  if (c == "x") { pauseRoute("STOPPED"); return; }
  if (c == "R") { if (estopDown()) say("E-stop still pressed"); else { estopLatched = false; statusDirty = true; say(paused ? "Resumed - tap Continue" : "Ready"); } return; }
  if (estopLatched) { say("E-STOP - release it, then Resume"); return; }
  if (c == "w") manual(s, s); else if (c == "s") manual(-s, -s); else if (c == "a") manual(-s, s); else if (c == "d") manual(s, -s);
  else if (c == "1" || c == "2") goTable(c[0] - '0', false);
  else if (c == "H") { if (run == R_AT_TABLE) goReturn(); else askReturn(); }
  else if (c == "C") continueRoute();
  else if (c == "K") { motors(0, 0); mode = IDLE; paused = false; nPlan = 0; testMode = false; homeH = targetH = heading; fromGateway = false; taskOrder = 0; setRun(R_IDLE); say("Cancelled. Put the AWV on the Kitchen card, Zero gyro"); }
  else if (c == "TK") learnTag(0); else if (c == "T1") learnTag(1); else if (c == "T2") learnTag(2);
  else if (c == "z") { if (run == R_GOING || run == R_RETURNING) say("Stop first"); else calibrate(); }
  else if (c == "T") { tare(); say("Tray tared: empty = 0 g"); }
  else if (c == "P") { if (grams > 0.3) { pieceG = grams; prefs.putFloat("piece", pieceG); pieces = 1; lcBase = grams; statusDirty = true; snprintf(lastMsg, sizeof(lastMsg), "1 piece = %.2f g", pieceG); } else say("Put one piece on the tray first"); }
}

void lcdUpdate() {
  if (!lcdAddr || millis() - lastLcd < 100 || mode == TURN) return;   // never slow down a turn
  lastLcd = millis();
  unsigned long now = millis();
  char a[17], L[6] = "", R[5] = "";
  uint8_t eye = EYE_OPEN, mouth = M_SMILE; bool blinks = true, winks = false;
  if (run == R_IDLE) sadReturn = false;

  if (estopLatched)            { strcpy(a, "!! E-STOP !!");   mouth = M_SAD; }
  else if (blocked)            { strcpy(a, "Obstacle ahead"); mouth = M_WOW; snprintf(R, sizeof(R), "%dcm", sonarNow); }
  else if (paused) {
    snprintf(a, sizeof(a), "Paused %s", pauseWhy);
    if (!strncmp(pauseWhy, "BUMPER", 6)) mouth = M_WOW;   // bumped into something
    else if (!strncmp(pauseWhy, "HOLD", 4) || !strncmp(pauseWhy, "STOP", 4)) mouth = M_FLAT;   // operator said wait
    else mouth = M_SAD;   // link lost, stuck, timeout
  }
  else if (now < celebrateUntil) { strcpy(a, "Enjoy your meal!"); winks = true; }   // customer tapped Received
  else if (now < sorryUntil)     { strcpy(a, "Sorry! Back home"); mouth = M_SAD; }   // order sent back
  else switch (run) {
    case R_IDLE:
      if (!linkOk()) {   // show WHY there is no link
        mouth = M_SAD;
        if (WiFi.status() != WL_CONNECTED) strcpy(a, (now / 2000) % 2 ? "No WiFi yet..." : "Ready (no link)");
        else if ((now / 2000) % 2) snprintf(a, sizeof(a), "%s", WiFi.localIP().toString().c_str());
        else strcpy(a, "WiFi ok, no MQTT");
      }
      else if ((now / 3000) % 2) snprintf(a, sizeof(a), "%s", WiFi.localIP().toString().c_str());
      else strcpy(a, "Ready! (online)");
      if (linkOk()) winks = true;
      break;
    case R_AT_KITCHEN: {
      snprintf(a, sizeof(a), "Load #%d > T%d", taskOrder, taskTable);
      int have = traySend();
      if (have >= 0 && taskPieces > 0) {
        snprintf(R, sizeof(R), "%d/%d", have, taskPieces);
        if (have > taskPieces) { strcpy(a, "Too many pieces!"); mouth = M_SAD; }   // wrong order on the tray
        else if (have == taskPieces) { strcpy(a, "All loaded! :)"); mouth = M_SMILE; winks = true; }
        else mouth = M_FLAT;   // still waiting for food
      } else mouth = M_FLAT;
      break; }
    case R_GOING:      if (testMode) strcpy(a, "Test drive"); else { snprintf(a, sizeof(a), "Going to T%d", table); snprintf(L, sizeof(L), "#%d", taskOrder); } break;
    case R_AT_TABLE:
      if (traySend() > 0) { strcpy(a, "Take your food!"); snprintf(R, sizeof(R), "%dpc", pieces); mouth = M_WOW; }
      else { strcpy(a, "Tap Received :)"); winks = true; }
      break;
    default:
      if (testMode) strcpy(a, "Test: going back");
      else if (sadReturn) { strcpy(a, "Going back..."); mouth = M_SAD; }
      else { strcpy(a, "Returning home"); eye = EYE_HALF; mouth = M_FLAT; blinks = false; }   // sleepy on the way home
      break;
  }

  // blink every 4 s; a happy face winks every 3rd time
  uint8_t le = eye, re = eye;
  if (eye == EYE_OPEN && blinks) {
    unsigned long t = now % 4000;
    if (winks && (now / 4000) % 3 == 2) { if (t < 600) le = EYE_WINK; }
    else if (t < 130) le = re = EYE_SHUT;
    else if (t < 230) le = re = EYE_HALF;
  }
  char b[17]; faceRow(b, L, le, mouth, re, R);
  lcdShow(a, b);
}
void lights() {
  bool bad = estopLatched || blocked || paused;
  bool moving = (mode == TURN || mode == DRIVE || mode == MANUAL);
  if (LED_R >= 0) digitalWrite(LED_R, bad ? HIGH : LOW);
  digitalWrite(LED_G, bad ? LOW : moving ? ((millis() / 250) % 2) : HIGH);
  if (beepUntil && millis() > beepUntil) { buzz(false); beepUntil = 0; }
}

void setup() {
  Serial.begin(115200); delay(300);
  int outs[] = {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, TRIG, BUZZER, LED_R, LED_G, HX_SCK};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  buzz(false);   // buzzer quiet (works for both buzzer types)
  pinMode(ENC_L, INPUT); pinMode(ENC_R, INPUT); pinMode(ECHO, INPUT); pinMode(HX_DT, INPUT);
  pinMode(BUMPER, INPUT_PULLUP); pinMode(ESTOP, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, FALLING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, FALLING);
  Serial.println("\n=== Byte & Bite AWV ===");

  prefs.begin("awv", false);
  routeTxt[1] = DEF_R1; routeTxt[2] = DEF_R2;
  // Our RFID cards (read with AWV_Parts_Test). These are used at every start-up.
  tagUid[0] = CARD_KITCHEN; tagUid[1] = CARD_T1; tagUid[2] = CARD_T2;
  hxScale = prefs.getFloat("scale", 420.0); pieceG = prefs.getFloat("piece", 5.0);
  DRIVE_PWM = prefs.getInt("drv", DEF_DRIVE); TURN_PWM = prefs.getInt("trn", DEF_TURN); SLOW_PWM = prefs.getInt("slo", DEF_SLOW);
  TURN_SLOW = max(90, TURN_PWM - 50); CM_PER_COUNT = prefs.getFloat("cpc", DEF_CPC); GYRO_SCALE = prefs.getFloat("gsc", DEF_GSC);

  Wire.begin(21, 22);
  lcdBegin();
  lcdFace("  AWV ONLINE", EYE_SHUT, M_FLAT, EYE_SHUT); delay(800);   // wake-up animation
  lcdFace("  AWV ONLINE", EYE_HALF, M_FLAT, EYE_HALF); delay(300);
  lcdFace("  AWV ONLINE", EYE_OPEN, M_FLAT, EYE_OPEN); delay(350);
  lcdFace("  AWV ONLINE", EYE_SHUT, M_FLAT, EYE_SHUT); delay(150);
  lcdFace("Byte & Bite AWV", EYE_OPEN, M_SMILE, EYE_OPEN); delay(700);
  mpu = found(0x68) ? 0x68 : found(0x69) ? 0x69 : 0;
  if (mpu) { wr(0x6B, 0x00); wr(0x1B, 0x08); delay(100); } else Serial.println("GYRO NOT FOUND (SDA 21 / SCL 22)");
  lcdFace("Keep me still...", EYE_SHUT, M_FLAT, EYE_SHUT); calibrate();   // eyes shut while zeroing the gyro
  rfidBegin();
  if (LOADCELL_WIRED) { tare(); Serial.println(hxOk || hxAvgBlocking(1) != LONG_MIN ? "Load cell OK" : "Load cell NOT responding (DT TX2 / SCK RX0)"); }
  if (BUMPER_WIRED && bumperHit()) Serial.println("WARNING: bumper loop open at start - check GND -> COM-NC -> COM-NC -> D12");

  smq::begin(smq::ID_AWV);
  inQ = xQueueCreate(8, sizeof(Msg)); outQ = xQueueCreate(8, sizeof(Msg));
  WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.setAutoReconnect(true); WiFi.begin(SSID, PASS);
  delay(100);
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);

  web.on("/", []() { if (!authOk()) return; web.send_P(200, "text/html; charset=utf-8", PAGE); });
  web.on("/cmd", []() { if (!authOk()) return; command(web.arg("c")); web.send(200, "text/plain", "ok"); });
  web.on("/route", []() {
    if (!authOk()) return;
    int t = web.arg("t").toInt() == 2 ? 2 : 1; String r = web.arg("r"); Step tmp[MAXS];
    if (parseRoute(r, tmp, MAXS) > 0) { r.toUpperCase(); routeTxt[t] = r; prefs.putString(t == 1 ? "r1" : "r2", r); snprintf(lastMsg, sizeof(lastMsg), "T%d route saved", t); }
    else say("Route not understood, e.g. F150 L F50");
    web.send(200, "text/plain", "ok");
  });
  web.on("/piece", []() {
    if (!authOk()) return;
    int n = web.arg("n").toInt();
    if (n >= 1 && n <= 20 && grams > 0.3) { pieceG = grams / n; prefs.putFloat("piece", pieceG); pieces = n; lcBase = grams; statusDirty = true; snprintf(lastMsg, sizeof(lastMsg), "%d pieces = %.1f g -> 1 piece = %.2f g", n, grams, pieceG); }
    else say("Put the pieces on the tray and type how many (1-20)");
    web.send(200, "text/plain", "ok");
  });
  web.on("/routes", []() { if (!authOk()) return; web.send(200, "application/json", "{\"r1\":\"" + routeTxt[1] + "\",\"r2\":\"" + routeTxt[2] + "\"}"); });
  web.on("/cal", []() {
    if (!authOk()) return;
    float g = web.arg("g").toFloat(); long v = hxAvgBlocking(15);
    if (g > 0 && v != LONG_MIN && v != hxOffset) { hxScale = (v - hxOffset) / g; prefs.putFloat("scale", hxScale); snprintf(lastMsg, sizeof(lastMsg), "Calibrated: scale %.1f", hxScale); }
    else say("Put the known weight on the tray and type its grams");
    web.send(200, "text/plain", "ok");
  });
  web.on("/test", []() {
    if (!authOk()) return;
    String a = web.arg("a");
    if (a == "run") runTest(web.arg("r")); else if (a == "back") testBack();
    web.send(200, "text/plain", "ok");
  });
  web.on("/set", []() {
    if (!authOk()) return;
    if (web.hasArg("reset")) {
      DRIVE_PWM = DEF_DRIVE; TURN_PWM = DEF_TURN; SLOW_PWM = DEF_SLOW; CM_PER_COUNT = DEF_CPC; GYRO_SCALE = DEF_GSC;
      const char* k[] = {"drv", "trn", "slo", "cpc", "gsc"}; for (auto x : k) prefs.remove(x);
      say("Speeds + calibration back to the code values");
    } else {
      int d = web.arg("d").toInt(), t = web.arg("t").toInt(), sl = web.arg("s").toInt();
      if (d >= 80 && d <= 255) { DRIVE_PWM = d; prefs.putInt("drv", d); }
      if (t >= 80 && t <= 255) { TURN_PWM = t; prefs.putInt("trn", t); }
      if (sl >= 70 && sl <= 255) { SLOW_PWM = sl; prefs.putInt("slo", sl); }
      snprintf(lastMsg, sizeof(lastMsg), "Speeds saved: drive %d, turn %d, slow %d", DRIVE_PWM, TURN_PWM, SLOW_PWM);
    }
    TURN_SLOW = max(90, TURN_PWM - 50);
    web.send(200, "text/plain", "ok");
  });
  web.on("/settings", []() {
    if (!authOk()) return;
    char b[140]; snprintf(b, sizeof(b), "{\"d\":%d,\"t\":%d,\"s\":%d,\"cpc\":%.4f,\"gsc\":%.4f}", DRIVE_PWM, TURN_PWM, SLOW_PWM, CM_PER_COUNT, GYRO_SCALE);
    web.send(200, "application/json", b);
  });
  web.on("/calD", []() {
    if (!authOk()) return;
    float cm = web.arg("cm").toFloat();
    if (cm > 5 && testCm > 5) { CM_PER_COUNT *= cm / testCm; prefs.putFloat("cpc", CM_PER_COUNT); snprintf(lastMsg, sizeof(lastMsg), "Distance fixed (x%.3f). Run the test again to check", CM_PER_COUNT); testCm = cm; }
    else say("Run a test with F first, then type the real distance in cm");
    web.send(200, "text/plain", "ok");
  });
  web.on("/calT", []() {   // real angle of the last test -> fix gyro scale
    if (!authOk()) return;
    float dg = web.arg("deg").toFloat();
    if (dg > 5 && testDeg > 5) { GYRO_SCALE *= dg / testDeg; prefs.putFloat("gsc", GYRO_SCALE); snprintf(lastMsg, sizeof(lastMsg), "Turns fixed (x%.3f). Run the test again to check", GYRO_SCALE); testDeg = dg; }
    else say("Run a test with a turn first, then type the real angle");
    web.send(200, "text/plain", "ok");
  });
  web.on("/status", []() {
    if (!authOk()) return;
    char tg[48], b[560];
    if (!rfidOk) strcpy(tg, "no reader"); else if (!lastUid.length()) strcpy(tg, "none yet"); else snprintf(tg, sizeof(tg), "%s", tagName(lastUid));
    snprintf(b, sizeof(b), "{\"st\":\"%s%s\",\"msg\":\"%s\",\"gw\":%d,\"h\":%.1f,\"so\":%d,\"g\":%.2f,\"pc\":%d,\"tc\":%.0f,\"tdg\":%.0f,\"pg\":%.2f,\"tg\":\"%s\",\"tags\":\"Saved: Kitchen %s, T1 %s, T2 %s\"}",
             stateName(), taskOrder ? (String(" #") + taskOrder).c_str() : "", lastMsg, linkOk() ? 1 : 0, heading - homeH, sonarNow, grams, pieces, testCm, testDeg, pieceG, tg,
             tagUid[0].length() ? "yes" : "no", tagUid[1].length() ? "yes" : "no", tagUid[2].length() ? "yes" : "no");
    web.send(200, "application/json", b);
  });
  web.begin();
  say("Ready - put me on the Kitchen card");
}

void loop() {
  web.handleClient();
  gyroUpdate();

  // ---- safety first ----
  if (estopDown() && !estopLatched) { estopLatched = true; pauseRoute("E-STOP"); beep(300); statusDirty = true; }
  if ((mode == DRIVE || mode == TURN) && bumperHit()) { pauseRoute("BUMPER"); beep(300); }
  { static bool lastB = false; bool b = bumperHit();   // standing still: short test beep on each press
    if (b && !lastB && !(mode == DRIVE || mode == TURN)) beep(80);
    lastB = b; }
  if (PAUSE_ON_LINK_LOSS && fromGateway && (run == R_GOING || run == R_RETURNING)) {   // lost the gateway? stop and wait
    if (!linkOk() && (mode == DRIVE || mode == TURN || mode == SETTLE)) pauseRoute("LINK LOST");
    else if (linkOk() && paused && !strcmp(pauseWhy, "LINK LOST") && !held && !estopLatched) continueRoute();
  }
  if (mode == MANUAL && millis() > manUntil) { motors(0, 0); mode = IDLE; }
  if (paused && !strcmp(pauseWhy, "STUCK") && !stuckRetried && !held && !estopLatched && millis() - pausedAt > 2000) {
    stuckRetried = true; boost = BOOST_MAX; say("Stuck - trying once more, harder"); continueRoute();   // one automatic retry
  }

  // ---- sensors + driving ----
  checkObstacle();
  rfidPoll();
  loadUpdate();
  if (!paused && !held) {
    if (mode == TURN) runTurn();
    else if (mode == DRIVE) runDrive();
    else if (mode == SETTLE && millis() > settleUntil) startStep();
  }

  // ---- gateway ----
  Msg m; while (xQueueReceive(inQ, &m, 0) == pdTRUE) handleGateway(m);
  if (mqttUp && (statusDirty || millis() - lastStatusAt > 1000)) sendStatus();

  lcdUpdate();
  lights();
  delay(2);
}
