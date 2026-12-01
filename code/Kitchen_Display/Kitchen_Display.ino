// =====================================================================================
// Byte & Bite · Kitchen display (320 x 240 touch screen)
// =====================================================================================
// The cook's interface: new orders, Start -> tick each part -> READY, loading the AWV,
// customer reports, menu / sold-out, recent orders.
// Touch and MQTT each run in their own task, so the screen never freezes.
//
// Files:     Kitchen_Display.ino · secure_mqtt.h
// Libraries: GFX Library for Arduino, PicoMQTT (mlesniew), U8g2
// Board:     ESP32 Dev Module · CPU 240 MHz · Serial 115200
// First start: tap the 3 targets (touch calibration).
// =====================================================================================

#include <U8g2lib.h>
#include <Arduino_GFX_Library.h>
#include <SPI.h>
#include <WiFi.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include "secure_mqtt.h"   // AES-128-GCM for every MQTT message

// ---------------------------- settings you may change ----------------------------------
const char* SSID   = "RestaurantNet";
const char* PASS   = "YOUR_WIFI_PASSWORD";
const char* BROKER = "192.168.4.1";
const uint8_t  SCREEN_ROT = 1;
const bool     SCREEN_INV = false;   // true if colours look wrong (pink shows green)
const bool     USE_WAKE   = false;   // true only if the screen stays white
const uint32_t SPI_HZ     = 40000000;   // use 27000000 if the picture shows noise
const bool     NEED_ACK   = false;   // true once the gateway sends order/ack
const int SPK_PIN = 26;   // board speaker (-1 = none)
const int LED_R = 4, LED_G = 16, LED_B = 17;   // board RGB LED, ON = LOW (-1 = none)

// ---------------------------- types (keep at the top) ----------------------------------
enum OSt : uint8_t { K_PLACED, K_PREP, K_READY, K_ASSIGNED, K_DELIVERING, K_DELIVERED, K_PROBLEM };
enum RSt : uint8_t { RB_NONE, RB_IDLE, RB_COMING, RB_KITCHEN, RB_LEAVING, RB_MOVING, RB_WAITING,
                     RB_OBSTACLE, RB_TABLE, RB_RETURNING };
enum Page : uint8_t { P_ORDERS, P_PREP, P_ROBOT, P_MENU, P_SET, P_DETAIL, P_RECENT };
enum Ov : uint8_t { OV_NONE, OV_NEW, OV_LOAD, OV_LEAVE, OV_PROB };
enum Act : uint8_t { A_NONE, A_ROW_BTN, A_ROW_OPEN, A_PG_UP, A_PG_DN, A_D_MAIN, A_D_UNDO, A_D_BACK,
                     A_D_ITEM, A_MENU, A_THEME, A_BRI, A_LATE, A_SOUND, A_AUTO, A_RECENT, A_CAL,
                     A_RECALL, A_R_BACK, A_LOADED, A_P_SEND, A_P_BACK, A_P_REMAKE, A_OV_CLOSE, A_D_UP, A_D_MORE };
struct Item  { char name[20]; uint8_t qty; bool done; uint8_t pdone; };   // pdone: one bit per combo part
struct Order { int16_t id; uint8_t table; uint8_t st; bool prio; uint8_t nItems; Item items[8]; char note[24];
               uint32_t tIn, tStart, tReady, tDone; bool pend; uint32_t pendAt; };
struct Robot { uint8_t st; int16_t order; uint8_t table; int8_t items; int8_t expected; int16_t eta;
               bool paused; uint32_t lastMsg; };
struct Problem { int16_t id; uint8_t table; char reason[12]; int8_t still; };
struct MenuItem { char name[20]; bool out; uint8_t nParts; char parts[4][16]; };
struct Theme { uint16_t bg, surface, primary, primaryDk, onPrimary, text, sub, line, tint, cook, ready, danger, ok, aging; };
struct Hit { int16_t x, y, w, h; uint8_t id; int16_t arg; };
struct Cal { int aTL, aTR, bTL, bBL; bool swap; };
struct TapXY { int16_t x, y; };
struct Msg { char topic[28]; char payload[300]; };
struct Agg { char name[20]; uint8_t cnt; char from[28]; };
MenuItem* menuFind(const char* name);

constexpr uint16_t RGB(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
#define WHITE16 0xFFFF
const Theme LIGHT = { RGB(255,246,250), RGB(255,255,255), RGB(236,64,122), RGB(194,24,91), RGB(255,255,255),
                      RGB(58,28,44), RGB(150,110,130), RGB(246,206,222), RGB(252,228,238),
                      RGB(255,152,0), RGB(0,150,136), RGB(229,57,53), RGB(67,160,71), RGB(255,152,0) };
const Theme DARK  = { RGB(28,16,23), RGB(50,30,42), RGB(244,143,177), RGB(236,64,122), RGB(45,12,28),
                      RGB(252,236,244), RGB(196,156,176), RGB(88,56,72), RGB(78,40,58),
                      RGB(255,183,77), RGB(77,182,172), RGB(239,83,80), RGB(129,199,132), RGB(255,183,77) };
Theme T = LIGHT;
// robot-mode colours (same in both themes)
const uint16_t R_BG = RGB(20,26,51), R_FACE = RGB(34,43,82), R_CYAN = RGB(77,208,225), R_TXT = RGB(232,236,255),
               R_SUB = RGB(154,165,214), R_BAR = RGB(42,52,99), R_RED_BG = RGB(58,16,24), R_RED = RGB(255,107,107),
               R_GOOD_BG = RGB(29,77,58), R_GOOD = RGB(124,252,154), R_WARN_BG = RGB(74,58,18), R_WARN = RGB(255,209,102),
               C_ROBOT = RGB(92,107,192), C_SENDING = RGB(185,165,174);

#define F_XL  u8g2_font_helvB24_tr
#define F_L   u8g2_font_helvB18_tr
#define F_M   u8g2_font_helvB14_tr
#define F_MB  u8g2_font_helvB12_tr
#define F_S   u8g2_font_helvR10_tr
#define F_SB  u8g2_font_helvB10_tr
#define F_XS  u8g2_font_helvR08_tr
#define F_XSB u8g2_font_helvB08_tr
#define F_BIG u8g2_font_logisoso42_tn

// ---------------------------- hardware ------------------------------------------------
Arduino_DataBus *bus = new Arduino_HWSPI(2 /*DC*/, 15 /*CS*/, 14 /*SCK*/, 13 /*MOSI*/, 12 /*MISO*/, &SPI);
Arduino_GFX *gfx  = new Arduino_ILI9341(bus, GFX_NOT_DEFINED, SCREEN_ROT);   // 240 x 320 panel
Arduino_GFX *wake = new Arduino_ILI9488_18bit(bus, GFX_NOT_DEFINED, 0);   // only if USE_WAKE
#define BL_PIN 21
#define T_CS   33
#define T_IRQ  36
#define T_CLK  25
#define T_MOSI 32
#define T_MISO 39
Preferences prefs;
PicoMQTT::Client mqtt(BROKER, 1883, "kitchen", nullptr, nullptr, 3000, 60000, 1500);

// ---------------------------- layout --------------------------------------------------
const int SW = 320, SH = 240, RAIL = 44, TOPH = 24, CX = 44, CY = 24, CW = 276, CH = 216;
const int CARD_X = 50, CARD_W = 264;   // content cards: x and width

// ---------------------------- state ---------------------------------------------------
const int MAXO = 16;
Order ord[MAXO];   // id 0 = free slot
const int MAXMENU = 12;
MenuItem menu[MAXMENU]; uint8_t nMenu = 0;
Robot rb = { RB_NONE, 0, 0, -1, 0, -1, false, 0 };
Problem prob;
uint16_t statDelivered = 0;
char clockTxt[6] = "";

bool darkTheme = false, soundOn = true, autoReady = false;
uint8_t bri = 4, lateIdx = 1;
const uint8_t LATE_MIN[4] = {3, 5, 8, 10};
const uint8_t BRI_DUTY[5] = {30, 70, 120, 180, 255};
Cal cal;

uint8_t page = P_ORDERS, ov = OV_NONE;
int16_t sel = 0, ovId = 0, leaveDoneId = 0;
uint8_t ordPg = 0, dOff = 0;
uint32_t newUntil = 0, leaveStart = 0, beepUntil = 0, ledUntil = 0;
int8_t lastLeaveSec = -1, lastItems = -1;
bool needFull = true, needContent = false, needTop = false, needRail = false, loadDirty = false;
bool pulseOn = false, blinkClosed = false, linkLostShown = false, wasOnline = false, demoRobot = false;
uint32_t blinkAt = 0;

Hit hits[36]; int nHits = 0;
int16_t visIds[4]; uint8_t visN = 0;

QueueHandle_t tapQ, inQ, outQ;
volatile bool netOnline = false, netWifi = false, awvSeen = false;
volatile uint32_t gwHbAt = 0, awvHbAt = 0;

int textW(const char* s, const uint8_t* f) {
  gfx->setFont(f); int16_t x1, y1; uint16_t w, h; gfx->getTextBounds(s, 0, 100, &x1, &y1, &w, &h); return w;
}
// align: 0 left, 1 centre, 2 right · y = text baseline
void txt(const char* s, int x, int y, const uint8_t* f, uint16_t c, uint8_t align = 0) {
  if (align) { int w = textW(s, f); x -= (align == 1) ? w / 2 : w; }
  gfx->setFont(f); gfx->setTextColor(c); gfx->setCursor(x, y); gfx->print(s);
}
void fitText(const char* in, char* out, size_t n, const uint8_t* f, int maxW) {
  strncpy(out, in, n - 1); out[n - 1] = 0;
  if (textW(out, f) <= maxW) return;
  char tmp[72]; int len = strlen(out);
  while (len > 1) {
    len--; out[len] = 0;
    snprintf(tmp, sizeof(tmp), "%s..", out);
    if (textW(tmp, f) <= maxW) { strncpy(out, tmp, n - 1); out[n - 1] = 0; return; }
  }
}
void mmss(char* b, uint32_t ms) { uint32_t s = ms / 1000; sprintf(b, "%02lu:%02lu", (unsigned long)(s / 60) % 100, (unsigned long)(s % 60)); }
void addHit(int x, int y, int w, int h, uint8_t id, int arg = 0) {
  if (nHits < 36) hits[nHits++] = { (int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, id, (int16_t)arg };
}
void button(int x, int y, int w, int h, const char* label, uint16_t fill, uint16_t fg, uint8_t id, int arg = 0, bool outline = false) {
  int r = h / 2 > 9 ? 9 : h / 2;
  if (outline) { gfx->fillRoundRect(x, y, w, h, r, T.surface); gfx->drawRoundRect(x, y, w, h, r, fill); gfx->drawRoundRect(x + 1, y + 1, w - 2, h - 2, r - 1, fill); }
  else gfx->fillRoundRect(x, y, w, h, r, fill);
  txt(label, x + w / 2, y + h / 2 + 4, h >= 28 ? F_SB : F_XSB, outline ? fill : fg, 1);
  if (id) addHit(x, y, w, h, id, arg);
}
int chip(int x, int y, const char* label, uint16_t col, uint16_t fg = WHITE16) {
  int w = textW(label, F_XSB) + 10;
  gfx->fillRoundRect(x, y, w, 14, 7, col);
  txt(label, x + w / 2, y + 10, F_XSB, fg, 1);
  return w;
}
void segs(int x, int y, int w, int h, const char* const* labels, int n, int selIdx, uint8_t id) {
  gfx->fillRoundRect(x, y, w, h, h / 2, T.tint);
  int sw = w / n;
  for (int i = 0; i < n; i++) {
    int sx = x + i * sw;
    if (i == selIdx) gfx->fillRoundRect(sx + 2, y + 2, sw - 4, h - 4, (h - 4) / 2, T.primary);
    txt(labels[i], sx + sw / 2, y + h / 2 + 4, F_XSB, i == selIdx ? T.onPrimary : T.text, 1);
    addHit(sx, y, sw, h, id, i);
  }
}
void tick(int x, int y, uint16_t c) {   // small check mark, 10 x 8
  for (int d = 0; d < 2; d++) { gfx->drawLine(x, y + 4 + d, x + 3, y + 7 + d, c); gfx->drawLine(x + 3, y + 7 + d, x + 9, y + d, c); }
}

// ---------------------------- tiny JSON readers (no String, no heap) ------------------
bool jFind(const char* s, const char* key, const char** val) {
  char pat[24]; snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(s, pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  p++; while (*p == ' ') p++;
  *val = p; return true;
}
long jInt(const char* s, const char* key, long def) {
  const char* v; if (!jFind(s, key, &v)) return def;
  if (*v == '"') v++;
  if (!strncmp(v, "true", 4)) return 1;
  if (!strncmp(v, "false", 5)) return 0;
  return strtol(v, nullptr, 10);
}
bool jStr(const char* s, const char* key, char* out, size_t n) {
  out[0] = 0; const char* v; if (!jFind(s, key, &v) || *v != '"') return false;
  v++; size_t i = 0; while (*v && *v != '"' && i < n - 1) out[i++] = *v++;
  out[i] = 0; return true;
}

// ---------------------------- sound + LED (never blocking) ----------------------------
void beep(uint16_t ms, uint16_t hz = 2000) {
  if (!soundOn || SPK_PIN < 0) return;
  ledcWriteTone(SPK_PIN, hz); beepUntil = millis() + ms;
}
void led(bool r, bool g, bool b, uint16_t ms) {
  if (LED_R < 0) return;
  digitalWrite(LED_R, !r); digitalWrite(LED_G, !g); digitalWrite(LED_B, !b);
  ledUntil = millis() + ms;
}

// ---------------------------- orders ----------------------------------------------------
Order* findOrd(int16_t id) { if (!id) return nullptr; for (int i = 0; i < MAXO; i++) if (ord[i].id == id) return &ord[i]; return nullptr; }
const char* stName(uint8_t s) {
  switch (s) { case K_PLACED: return "PLACED"; case K_PREP: return "PREPARING"; case K_READY: return "READY";
    case K_ASSIGNED: return "ASSIGNED"; case K_DELIVERING: return "DELIVERING"; case K_DELIVERED: return "DELIVERED"; }
  return "PROBLEM";
}
uint16_t stCol(uint8_t s) {
  switch (s) { case K_PLACED: return T.primary; case K_PREP: return T.cook; case K_READY: return T.ready;
    case K_ASSIGNED: case K_DELIVERING: return C_ROBOT; case K_DELIVERED: return T.ok; }
  return T.danger;
}
int stFrom(const char* s) {
  if (!strcmp(s, "PLACED") || !strcmp(s, "NEW")) return K_PLACED;
  if (!strcmp(s, "PREPARING")) return K_PREP;
  if (!strcmp(s, "READY")) return K_READY;
  if (!strcmp(s, "ASSIGNED")) return K_ASSIGNED;
  if (!strcmp(s, "DELIVERING")) return K_DELIVERING;
  if (!strcmp(s, "DELIVERED")) return K_DELIVERED;
  return -1;
}
bool isLate(const Order& o) { return o.st <= K_PREP && millis() - o.tIn > LATE_MIN[lateIdx] * 60000UL; }
uint16_t ageCol(const Order& o) { if (isLate(o)) return T.danger; return millis() - o.tIn < 180000UL ? T.ok : T.aging; }
int totalQty(const Order& o) { int q = 0; for (int i = 0; i < o.nItems; i++) q += o.items[i].qty; return q; }
MenuItem* menuFind(const char* name) { for (int i = 0; i < nMenu; i++) if (!strcmp(menu[i].name, name)) return &menu[i]; return nullptr; }
int partsOf(const Item& it) { MenuItem* m = menuFind(it.name); return m ? m->nParts : 0; }
int pieces(const Order& o) { int n = 0; for (int i = 0; i < o.nItems; i++) { int p = partsOf(o.items[i]); n += o.items[i].qty * (p ? p : 1); } return n; }
int doneCount(const Order& o) { int q = 0; for (int i = 0; i < o.nItems; i++) if (o.items[i].done) q++; return q; }
void itemsStr(const Order& o, char* b, size_t n) {
  b[0] = 0; if (!o.nItems) { strncpy(b, "(no item list)", n - 1); b[n - 1] = 0; return; }
  for (int i = 0; i < o.nItems; i++) {
    size_t l = strlen(b); snprintf(b + l, n - l, "%s%ux %s", i ? ", " : "", o.items[i].qty, o.items[i].name);
  }
}
void parseItems(Order& o, const char* s) {
  o.nItems = 0;
  while (*s && o.nItems < 8) {
    const char* c = strchr(s, ',');
    size_t len = c ? (size_t)(c - s) : strlen(s);
    char tok[32]; size_t L = len < 31 ? len : 31; memcpy(tok, s, L); tok[L] = 0;
    char* colon = strchr(tok, ':'); uint8_t q = 1;
    if (colon) { *colon = 0; q = atoi(colon + 1); if (!q) q = 1; }
    char* nm = tok; while (*nm == ' ') nm++;
    if (*nm) { Item& it = o.items[o.nItems++]; strncpy(it.name, nm, sizeof(it.name) - 1); it.name[sizeof(it.name) - 1] = 0; it.qty = q; it.done = false; it.pdone = 0; }
    s += len; if (*s == ',') s++;
  }
}
bool before(const Order& a, const Order& b) { if (a.prio != b.prio) return a.prio; return a.tIn < b.tIn; }
int openList(int8_t* idx) {
  int n = 0;
  for (int i = 0; i < MAXO; i++) if (ord[i].id && ord[i].st <= K_PREP) idx[n++] = i;
  for (int a = 1; a < n; a++) { int8_t v = idx[a]; int b = a - 1; while (b >= 0 && before(ord[v], ord[idx[b]])) { idx[b + 1] = idx[b]; b--; } idx[b + 1] = v; }
  return n;
}
int countPlaced() { int n = 0; for (int i = 0; i < MAXO; i++) if (ord[i].id && ord[i].st == K_PLACED) n++; return n; }
Order* nextPickup() { Order* best = nullptr; for (int i = 0; i < MAXO; i++) if (ord[i].id && ord[i].st == K_READY && (!best || ord[i].tReady < best->tReady)) best = &ord[i]; return best; }
Order* newSlot() {
  for (int i = 0; i < MAXO; i++) if (!ord[i].id) return &ord[i];
  Order* old = nullptr;   // full: reuse the oldest delivered order
  for (int i = 0; i < MAXO; i++) if (ord[i].st == K_DELIVERED && (!old || ord[i].tDone < old->tDone)) old = &ord[i];
  return old;
}

// ---------------------------- MQTT out (queued, sent by the network task) -------------
void sendMsg(const char* topic, const char* payload) {
  Msg m; strncpy(m.topic, topic, sizeof(m.topic) - 1); m.topic[sizeof(m.topic) - 1] = 0;
  strncpy(m.payload, payload, sizeof(m.payload) - 1); m.payload[sizeof(m.payload) - 1] = 0;
  if (xQueueSend(outQ, &m, 0) != pdTRUE) Serial.println("! send queue full");
  Serial.printf("-> %s %s\n", topic, payload);
}
void publishOrder(Order& o) {
  char p[64]; snprintf(p, sizeof(p), "{\"id\":%d,\"state\":\"%s\"}", o.id, stName(o.st));
  sendMsg("order/status", p);
  if (NEED_ACK) { o.pend = true; o.pendAt = millis(); }
}

uint16_t tRd(uint8_t c) {
  for (int i = 7; i >= 0; i--) { digitalWrite(T_MOSI, (c >> i) & 1); delayMicroseconds(2); digitalWrite(T_CLK, HIGH); delayMicroseconds(2); digitalWrite(T_CLK, LOW); }
  uint16_t v = 0;
  for (int i = 0; i < 16; i++) { digitalWrite(T_CLK, HIGH); delayMicroseconds(2); v = (v << 1) | digitalRead(T_MISO); digitalWrite(T_CLK, LOW); delayMicroseconds(2); }
  return (v >> 3) & 0xFFF;
}
bool touchRaw(int &rx, int &ry) {
  if (digitalRead(T_IRQ) == HIGH) return false;
  long sx = 0, sy = 0; int n = 0;
  digitalWrite(T_CS, LOW);
  for (int i = 0; i < 8; i++) { uint16_t z = tRd(0xB0), x = tRd(0xD0), y = tRd(0x90); if (z > 80) { sx += x; sy += y; n++; } }
  tRd(0x90); digitalWrite(T_CS, HIGH);
  if (n < 4) return false;
  rx = sx / n; ry = sy / n; return true;
}
const int CAL_X0 = 20, CAL_X1 = 300, CAL_Y0 = 20, CAL_Y1 = 220;
bool touchXY(int &x, int &y) {
  int rx, ry; if (!touchRaw(rx, ry)) return false;
  int a = cal.swap ? ry : rx, b = cal.swap ? rx : ry;
  x = CAL_X0 + (long)(a - cal.aTL) * (CAL_X1 - CAL_X0) / (cal.aTR - cal.aTL);
  y = CAL_Y0 + (long)(b - cal.bTL) * (CAL_Y1 - CAL_Y0) / (cal.bBL - cal.bTL);
  x = constrain(x, 0, SW - 1); y = constrain(y, 0, SH - 1); return true;
}
volatile bool touchPause = false, touchBusy = false;
void touchTask(void*) {
  bool penWas = false; uint32_t upSince = 0;
  for (;;) {
    if (touchPause) { touchBusy = false; vTaskDelay(10); continue; }
    touchBusy = true;
    if (digitalRead(T_IRQ) == HIGH) {
      if (!upSince) upSince = millis();
      if (millis() - upSince > 80) penWas = false;
    } else {
      upSince = 0; int x, y;
      if (!penWas && touchXY(x, y)) { penWas = true; TapXY t = { (int16_t)x, (int16_t)y }; xQueueSend(tapQ, &t, 0); }
    }
    touchBusy = false;
    vTaskDelay(8);
  }
}
void pauseTouch(bool p) { touchPause = p; if (p) while (touchBusy) delay(1); else xQueueReset(tapQ); }
bool getTap(int &x, int &y) { TapXY t; if (xQueueReceive(tapQ, &t, 0) != pdTRUE) return false; x = t.x; y = t.y; return true; }

void target(int x, int y, uint16_t c) { gfx->drawFastHLine(x - 12, y, 25, c); gfx->drawFastVLine(x, y - 12, 25, c); gfx->drawCircle(x, y, 7, c); gfx->drawCircle(x, y, 8, c); }
void calTap(int x, int y, int &rx, int &ry) {
  target(x, y, T.primary);
  while (!touchRaw(rx, ry)) delay(10);
  delay(150);
  long sx = 0, sy = 0; int n = 0, tx, ty;
  for (int i = 0; i < 10; i++) { if (touchRaw(tx, ty)) { sx += tx; sy += ty; n++; } delay(10); }
  if (n) { rx = sx / n; ry = sy / n; }
  target(x, y, T.ok);
  while (digitalRead(T_IRQ) == LOW) delay(10);
  delay(300); target(x, y, T.bg);
}
void calibrate() {
  pauseTouch(true);
  while (digitalRead(T_IRQ) == LOW) delay(10);
  delay(300);
  while (true) {
    gfx->fillScreen(T.bg);
    txt("Touch calibration", SW / 2, 100, F_M, T.primary, 1);
    txt("Tap the centre of each pink target", SW / 2, 126, F_S, T.text, 1);
    txt("firmly with the pen", SW / 2, 144, F_S, T.text, 1);
    int x0, y0, x1, y1, x2, y2;
    calTap(CAL_X0, CAL_Y0, x0, y0); calTap(CAL_X1, CAL_Y0, x1, y1); calTap(CAL_X0, CAL_Y1, x2, y2);
    Serial.printf("Cal raw TL(%d,%d) TR(%d,%d) BL(%d,%d)\n", x0, y0, x1, y1, x2, y2);
    cal.swap = abs(y1 - y0) > abs(x1 - x0);
    cal.aTL = cal.swap ? y0 : x0; cal.aTR = cal.swap ? y1 : x1;
    cal.bTL = cal.swap ? x0 : y0; cal.bBL = cal.swap ? x2 : y2;
    if (abs(cal.aTR - cal.aTL) > 400 && abs(cal.bBL - cal.bTL) > 300) break;
    txt("Not accurate - again", SW / 2, 180, F_SB, T.danger, 1); delay(1500);
  }
  prefs.putBytes("cal3", &cal, sizeof(cal));
  pauseTouch(false);
}

void onMqtt(const char* topic, const char* payload) {   // runs in the network task
  Msg m; uint8_t from = 0;
  int r = smq::open(topic, payload, m.payload, sizeof(m.payload), &from, !smq::isHeartbeat(topic));   // decrypt + check
  if (r != smq::OK) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 2000) { lastWarn = millis(); Serial.printf("SECURITY: rejected %s (%s), total %lu\n", topic, smq::reason(r), (unsigned long)smq::S.rejected); }
    return;
  }
  if (!strcmp(topic, "awv/hb")) { awvHbAt = millis(); awvSeen = true; return; }
  if (!strcmp(topic, "gw/hb"))  { gwHbAt = millis(); return; }
  strncpy(m.topic, topic, sizeof(m.topic) - 1); m.topic[sizeof(m.topic) - 1] = 0;
  xQueueSend(inQ, &m, 0);
}
void netTask(void*) {
  mqtt.begin();
  for (;;) {
    bool wifi = WiFi.status() == WL_CONNECTED;
    if (wifi) mqtt.loop();
    bool on = wifi && mqtt.connected();
    netWifi = wifi; netOnline = on;
    if (on) { Msg m; int k = 0; static char sealed[600];
      while (k < 4 && xQueueReceive(outQ, &m, 0) == pdTRUE) {
        if (smq::seal(m.topic, m.payload, sealed, sizeof(sealed))) mqtt.publish(m.topic, sealed);   // encrypt, then send
        k++;
      } }
    vTaskDelay(5);
  }
}

void drawRail() {
  gfx->fillRect(0, 0, RAIL, SH, T.surface); gfx->drawFastVLine(RAIL - 1, 0, SH, T.line);
  const char* names[5] = {"Orders", "Prep", "Robot", "Menu", "Settings"};
  uint8_t cur = page == P_DETAIL ? P_ORDERS : page == P_RECENT ? P_SET : page;
  for (int i = 0; i < 5; i++) {
    int y0 = i * 48, cx = RAIL / 2, cy = y0 + 18; bool on = (i == cur);
    uint16_t c = on ? T.primary : T.sub, bg = T.surface;
    if (on) { gfx->fillRoundRect(4, y0 + 4, RAIL - 9, 40, 9, T.tint); bg = T.tint; }
    if (i == 0) { for (int k = 0; k < 3; k++) { gfx->fillCircle(cx - 8, cy - 5 + k * 5, 1, c); gfx->fillRect(cx - 5, cy - 6 + k * 5, 13, 2, c); } }
    else if (i == 1) { gfx->fillRect(cx - 8, cy, 4, 6, c); gfx->fillRect(cx - 2, cy - 4, 4, 10, c); gfx->fillRect(cx + 4, cy - 7, 4, 13, c); }
    else if (i == 2) { gfx->drawRoundRect(cx - 8, cy - 5, 17, 12, 3, c); gfx->fillRect(cx - 4, cy - 2, 3, 4, c); gfx->fillRect(cx + 2, cy - 2, 3, 4, c); gfx->drawFastVLine(cx, cy - 9, 4, c); }
    else if (i == 3) { gfx->fillRect(cx - 7, cy - 6, 6, 5, c); gfx->fillRect(cx + 1, cy - 6, 6, 5, c); gfx->fillRect(cx - 7, cy + 1, 6, 5, c); gfx->fillRect(cx + 1, cy + 1, 6, 5, c); }
    else { for (int a = 0; a < 360; a += 45) { float r = a * DEG_TO_RAD; gfx->fillCircle(cx + 6 * cos(r), cy + 6 * sin(r), 2, c); } gfx->fillCircle(cx, cy, 5, c); gfx->fillCircle(cx, cy, 2, bg); }
    txt(names[i], cx, y0 + 40, on ? F_XSB : F_XS, c, 1);
  }
  int nNew = countPlaced();
  if (nNew) { char b[4]; sprintf(b, "%d", nNew); gfx->fillCircle(RAIL - 9, 9, 7, T.danger); txt(b, RAIL - 9, 13, F_XSB, WHITE16, 1); }
  bool lost = awvSeen && millis() - awvHbAt > 2000;
  if (lost || prob.id) { gfx->fillCircle(RAIL - 9, 96 + 9, 7, T.danger); txt("!", RAIL - 9, 96 + 13, F_XSB, WHITE16, 1); }
  needRail = false;
}
const char* pageTitle() {
  switch (page) { case P_ORDERS: return "Orders"; case P_PREP: return "Still to make"; case P_ROBOT: return "Robot";
    case P_MENU: return "Menu"; case P_SET: return "Settings"; case P_RECENT: return "Recent orders"; }
  return "Order";
}
void drawTop() {
  bool lost = awvSeen && millis() - awvHbAt > 2000;
  uint16_t bg = T.primary;
  if (page == P_ROBOT && lost) bg = T.danger;
  else if (rb.st == RB_COMING) bg = R_BG;
  gfx->fillRect(CX, 0, CW, TOPH, bg);
  int right = SW - 22;
  if (rb.st == RB_COMING && !(page == P_ROBOT && lost)) {
    char b[48]; snprintf(b, sizeof(b), "Robot coming for #%d - Table %d", rb.order, rb.table);
    txt(b, CX + 8, 16, F_XSB, R_TXT);
    if (rb.eta >= 0) { char e[10]; snprintf(e, sizeof(e), "~%d s", rb.eta); txt(e, right, 16, F_XSB, R_CYAN, 2); }
  } else {
    char t[24];
    if (page == P_DETAIL) snprintf(t, sizeof(t), "Order #%d", sel); else strncpy(t, pageTitle(), sizeof(t));
    txt(t, CX + 8, 17, F_MB, WHITE16);
    if (clockTxt[0]) txt(clockTxt, right, 16, F_XSB, WHITE16, 2);
  }
  uint16_t dot = netOnline ? RGB(124,252,154) : netWifi ? T.aging : T.danger;
  gfx->fillCircle(SW - 11, 12, 6, WHITE16); gfx->fillCircle(SW - 11, 12, 4, dot);
  needTop = false;
}
// mode: 0 normal, 1 happy, 2 x-eyes (sad), 3 eyes closed
void drawEyes(int x, int y, int w, int h, uint8_t mode, uint16_t c) {
  int ew = w * 17 / 100, eh = h * 28 / 100, ey = y + h * 28 / 100;
  int ex[2] = { x + w * 22 / 100, x + w - w * 22 / 100 - ew };
  gfx->fillRect(ex[0] - 2, ey - 2, ew + 4, eh + 4, R_FACE); gfx->fillRect(ex[1] - 2, ey - 2, ew + 4, eh + 4, R_FACE);
  for (int k = 0; k < 2; k++) {
    if (mode == 0) gfx->fillRoundRect(ex[k], ey, ew, eh, ew / 3, c);
    else if (mode == 1) gfx->fillArc(ex[k] + ew / 2, ey + eh * 2 / 3, ew / 2 + 1, ew / 2 - 2, 180, 360, c);
    else if (mode == 2) { for (int d = -1; d <= 1; d++) { gfx->drawLine(ex[k], ey + d, ex[k] + ew, ey + eh + d, c); gfx->drawLine(ex[k], ey + eh + d, ex[k] + ew, ey + d, c); } }
    else gfx->fillRect(ex[k], ey + eh / 2 - 1, ew, 3, c);
  }
}
void drawFace(int x, int y, int w, int h, uint8_t mode, uint16_t c) {
  int r = h / 4;
  gfx->drawFastVLine(x + w / 2, y - 7, 7, c); gfx->drawFastVLine(x + w / 2 + 1, y - 7, 7, c); gfx->fillCircle(x + w / 2, y - 9, 3, c);
  gfx->fillRoundRect(x, y, w, h, r, R_FACE);
  gfx->drawRoundRect(x, y, w, h, r, c); gfx->drawRoundRect(x + 1, y + 1, w - 2, h - 2, r - 1, c);
  drawEyes(x, y, w, h, mode, c);
  int mr = w / 7, mcx = x + w / 2;
  if (mode == 2) gfx->fillArc(mcx, y + h * 86 / 100, mr, mr - 2, 200, 340, c);
  else gfx->fillArc(mcx, y + h * 58 / 100, mr, mr - 2, 20, 160, c);
}

int rowY(int k) { return CY + 5 + k * 53; }
void drawRowTimer(int k, const Order& o) {
  int x = CARD_X, y = rowY(k), w = CARD_W; char b[10]; mmss(b, millis() - o.tIn);
  gfx->fillRect(x + w - 106, y + 5, 38, 16, T.surface);
  txt(b, x + w - 68, y + 18, F_SB, ageCol(o), 2);
}
void drawRow(int k, const Order& o) {
  int x = CARD_X, y = rowY(k), w = CARD_W, h = 49; bool late = isLate(o); char b[72], f[72];
  gfx->fillRoundRect(x, y, w, h, 8, T.surface);
  gfx->drawRoundRect(x, y, w, h, 8, late ? T.danger : T.line);
  gfx->fillRoundRect(x + 3, y + 6, 4, h - 12, 2, ageCol(o));
  sprintf(b, "#%d", o.id); txt(b, x + 12, y + 19, F_MB, T.text);
  int cx = x + 12 + textW(b, F_MB) + 5;
  sprintf(b, "T%d", o.table); cx += chip(cx, y + 7, b, T.tint, T.primaryDk) + 4;
  cx += chip(cx, y + 7, stName(o.st), stCol(o.st)) + 4;
  int dn = doneCount(o); if (dn) { sprintf(b, "%d/%d", dn, o.nItems); txt(b, cx, y + 18, F_XSB, T.ok); }
  drawRowTimer(k, o);
  itemsStr(o, b, sizeof(b));
  int maxW = w - 82;
  if (o.note[0]) {
    int nw = textW(o.note, F_XSB) + 8;
    fitText(b, f, sizeof(f), F_XS, maxW - nw);
    txt(f, x + 12, y + 40, F_XS, T.text);
    txt(o.note, x + 12 + textW(f, F_XS) + 8, y + 40, F_XSB, RGB(230,81,0));
  } else { fitText(b, f, sizeof(f), F_XS, maxW); txt(f, x + 12, y + 40, F_XS, T.text); }
  addHit(x, y, w - 68, h, A_ROW_OPEN, o.id);
  if (o.pend) button(x + w - 62, y + 8, 56, 33, "Sending", C_SENDING, WHITE16, A_NONE);
  else if (o.st == K_PLACED) button(x + w - 62, y + 8, 56, 33, "Start", T.cook, WHITE16, A_ROW_BTN, o.id);
  else button(x + w - 62, y + 8, 56, 33, "Ready", T.ready, WHITE16, A_ROW_BTN, o.id);
}
void drawIdle() {
  int cx = CX + CW / 2;
  gfx->fillCircle(cx - 6, 74, 20, T.tint); gfx->fillCircle(cx - 6, 74, 13, T.primary); gfx->fillRoundRect(cx + 12, 71, 22, 6, 3, T.primary);
  if (clockTxt[0]) txt(clockTxt, cx, 140, F_XL, T.primary, 1);
  txt("Waiting for orders...", cx, clockTxt[0] ? 166 : 136, F_SB, T.text, 1);
  char b[40]; snprintf(b, sizeof(b), "All caught up - %u delivered", statDelivered);
  txt(b, cx, clockTxt[0] ? 186 : 156, F_XS, T.sub, 1);
}
void drawOrders() {
  int8_t idx[MAXO]; int n = openList(idx); visN = 0;
  if (!n) { drawIdle(); return; }
  int per = n <= 4 ? 4 : 3, pages = (n + per - 1) / per;
  if (ordPg >= pages) ordPg = pages - 1;
  for (int k = 0; k < per; k++) { int i = ordPg * per + k; if (i >= n) break; drawRow(k, ord[idx[i]]); visIds[visN++] = ord[idx[i]].id; }
  if (pages > 1) {
    int y = rowY(3) + 2; char b[20];
    button(CARD_X, y, 50, 24, "<", T.primary, WHITE16, A_PG_UP, 0, ordPg == 0);
    button(CARD_X + CARD_W - 50, y, 50, 24, ">", T.primary, WHITE16, A_PG_DN, 0, ordPg == pages - 1);
    sprintf(b, "Page %d of %d", ordPg + 1, pages); txt(b, CARD_X + CARD_W / 2, y + 16, F_XSB, T.text, 1);
  }
}
int partFlow(const Item& it, MenuItem* m, int x0, int xmax, int y, int idx, bool draw) {
  int cx = x0, rows = 1;
  for (int p = 0; p < m->nParts; p++) {
    int cw = 16 + textW(m->parts[p], F_XS) + 6;
    if (cx + cw > xmax && cx > x0) { cx = x0; rows++; }
    if (draw) {
      int ry = y + (rows - 1) * 18; bool d = it.pdone & (1 << p);
      gfx->fillRoundRect(cx, ry + 1, cw, 15, 4, d ? T.tint : T.bg);
      if (d) { gfx->fillRoundRect(cx + 3, ry + 4, 9, 9, 2, T.ok); } else gfx->drawRoundRect(cx + 3, ry + 4, 9, 9, 2, T.primary);
      txt(m->parts[p], cx + 15, ry + 12, F_XS, d ? T.sub : T.text);
      if (d) gfx->drawFastHLine(cx + 15, ry + 8, textW(m->parts[p], F_XS), T.sub);
      addHit(cx, ry, cw, 17, A_D_ITEM, idx * 16 + p + 1);
    }
    cx += cw + 4;
  }
  return rows;
}
int itemBlockH(const Item& it, int w) {
  MenuItem* m = menuFind(it.name);
  if (!m || !m->nParts) return 22;
  return 20 + partFlow(it, m, 0, w - 36, 0, 0, false) * 18 + 2;
}
void drawItemBlock(const Item& it, int idx, int x, int ry, int w) {
  char b[32];
  if (it.done) { gfx->fillRoundRect(x + 8, ry + 4, 14, 14, 3, T.ok); tick(x + 10, ry + 7, WHITE16); }
  else { gfx->drawRoundRect(x + 8, ry + 4, 14, 14, 3, T.primary); gfx->drawRoundRect(x + 9, ry + 5, 12, 12, 2, T.primary); }
  snprintf(b, sizeof(b), "%ux %s", it.qty, it.name);
  txt(b, x + 30, ry + 16, F_SB, it.done ? T.sub : T.text);
  if (it.done) gfx->drawFastHLine(x + 30, ry + 11, textW(b, F_SB), T.sub);
  MenuItem* m = menuFind(it.name);
  if (m && m->nParts) {
    int dn = 0; for (int p = 0; p < m->nParts; p++) if (it.pdone & (1 << p)) dn++;
    snprintf(b, sizeof(b), "%d/%d", dn, m->nParts); txt(b, x + w - 8, ry + 16, F_XSB, dn == m->nParts ? T.ok : T.sub, 2);
    addHit(x, ry, w, 20, A_D_ITEM, idx * 16);
    partFlow(it, m, x + 30, x + w - 6, ry + 20, idx, true);
  } else addHit(x, ry, w, 22, A_D_ITEM, idx * 16);
}
void drawDetail() {
  Order* o = findOrd(sel);
  if (!o || o->st > K_PREP) { page = P_ORDERS; drawOrders(); needTop = needRail = true; return; }
  int x = CARD_X, w = CARD_W, y = CY + 5; char b[40];
  gfx->fillRoundRect(x, y, w, 30, 8, T.surface); gfx->drawRoundRect(x, y, w, 30, 8, T.line);
  sprintf(b, "#%d", o->id); txt(b, x + 8, y + 23, F_L, T.text);
  int idw = textW(b, F_L);
  sprintf(b, "Table %d", o->table); chip(x + 16 + idw, y + 8, b, T.tint, T.primaryDk);
  char tm[10]; mmss(tm, millis() - o->tIn); snprintf(b, sizeof(b), "%s  %s", stName(o->st), tm);
  int cw = textW(b, F_XSB) + 10; chip(x + w - cw - 6, y + 8, b, isLate(*o) ? T.danger : stCol(o->st));
  int iy = y + 34, bottom = SH - 38, n = o->nItems, noteH = o->note[0] ? 16 : 0;
  if (dOff >= n) dOff = n ? n - 1 : 0;
  int avail = bottom - iy - noteH, used = 0, k = dOff;
  bool paged = false;
  { int tot = 0; for (int i = 0; i < n; i++) tot += itemBlockH(o->items[i], w); paged = tot > avail; }
  if (paged) avail -= 20;
  gfx->fillRoundRect(x, iy, w, bottom - iy, 8, T.surface);
  if (!n) txt("(no item list from the gateway)", x + 10, iy + 15, F_XS, T.sub);
  for (; k < n; k++) {
    int hgt = itemBlockH(o->items[k], w);
    if (used + hgt > avail && k > dOff) break;
    if (used) gfx->drawFastHLine(x + 8, iy + used, w - 16, T.line);
    drawItemBlock(o->items[k], k, x, iy + used, w);
    used += hgt;
  }
  if (paged) {
    int py = iy + avail + 1;
    if (dOff > 0) button(x + w - 104, py, 48, 18, "Up", T.primary, WHITE16, A_D_UP, 0, true);
    if (k < n) { char m[12]; snprintf(m, sizeof(m), "More %d", n - k); button(x + w - 52, py, 48, 18, m, T.primary, WHITE16, A_D_MORE, 0, true); }
    snprintf(b, sizeof(b), "Items %d-%d of %d", dOff + 1, k, n); txt(b, x + 8, py + 13, F_XS, T.sub);
  }
  if (o->note[0]) { snprintf(b, sizeof(b), "Note: %s", o->note); txt(b, x + 10, bottom - 4, F_XSB, RGB(230,81,0)); }
  int bh = bottom - iy;
  int ty = iy + bh + 13;
  char t1[10], t2[10]; mmss(t1, millis() - o->tIn);
  if (o->tStart) { mmss(t2, millis() - o->tStart); snprintf(b, sizeof(b), "Placed %s ago   Started %s ago", t1, t2); }
  else snprintf(b, sizeof(b), "Placed %s ago   Not started", t1);
  if (ty < SH - 38) txt(b, x + 4, ty, F_XS, T.sub);
  int by = SH - 34;
  if (o->st == K_PLACED) button(x, by, 140, 30, "Start", T.cook, WHITE16, A_D_MAIN);
  else button(x, by, 140, 30, "Mark READY", T.ready, WHITE16, A_D_MAIN);
  if (o->st == K_PREP) button(x + 146, by, 56, 30, "Undo", T.primary, WHITE16, A_D_UNDO, 0, true);
  else button(x + 146, by, 56, 30, "Undo", T.line, WHITE16, A_NONE, 0, true);
  button(x + 208, by, 56, 30, "Back", T.sub, WHITE16, A_D_BACK, 0, true);
}
void drawPrep() {
  Agg ag[14]; int na = 0, total = 0;
  int8_t idx[MAXO]; int n = openList(idx);
  for (int k = 0; k < n; k++) {
    Order& o = ord[idx[k]];
    for (int i = 0; i < o.nItems; i++) {
      Item& it = o.items[i]; if (it.done) continue;
      MenuItem* m = menuFind(it.name); int np = m ? m->nParts : 0;
      for (int p = 0; p < (np ? np : 1); p++) {   // combo: each part that is not ticked yet
        if (np && (it.pdone & (1 << p))) continue;
        const char* nm = np ? m->parts[p] : it.name;
        int a = 0; while (a < na && strcmp(ag[a].name, nm)) a++;
        if (a == na) { if (na >= 14) continue; strncpy(ag[a].name, nm, sizeof(ag[a].name) - 1); ag[a].name[sizeof(ag[a].name) - 1] = 0; ag[a].cnt = 0; ag[a].from[0] = 0; na++; }
        ag[a].cnt += it.qty; total += it.qty;
        size_t l = strlen(ag[a].from);
        if (it.qty > 1) snprintf(ag[a].from + l, sizeof(ag[a].from) - l, "%s#%d x%u", l ? ", " : "", o.id, it.qty);
        else snprintf(ag[a].from + l, sizeof(ag[a].from) - l, "%s#%d", l ? ", " : "", o.id);
      }
    }
  }
  if (!na) { txt("Nothing to make", CX + CW / 2, 120, F_M, T.text, 1); txt("Items from open orders show up here", CX + CW / 2, 142, F_XS, T.sub, 1); return; }
  // biggest first
  for (int a = 1; a < na; a++) { Agg v = ag[a]; int b = a - 1; while (b >= 0 && ag[b].cnt < v.cnt) { ag[b + 1] = ag[b]; b--; } ag[b + 1] = v; }
  int mx = ag[0].cnt, rows = na < 7 ? na : 7, x = CARD_X, y = CY + 5; char b[40];
  snprintf(b, sizeof(b), "%d items in %d orders", total, n); txt(b, x + CARD_W, y + 10, F_XS, T.sub, 2);
  y += 14;
  gfx->fillRoundRect(x, y, CARD_W, rows * 27 + 2, 8, T.surface);
  for (int a = 0; a < rows; a++) {
    int ry = y + 1 + a * 27;
    if (a) gfx->drawFastHLine(x + 8, ry, CARD_W - 16, T.line);
    sprintf(b, "%u", ag[a].cnt); txt(b, x + 30, ry + 20, F_L, T.primary, 2);
    char nm[24]; fitText(ag[a].name, nm, sizeof(nm), F_SB, 78); txt(nm, x + 38, ry + 18, F_SB, T.text);
    int bw = 46 * ag[a].cnt / mx; gfx->fillRoundRect(x + 118, ry + 11, 46, 6, 3, T.tint); gfx->fillRoundRect(x + 118, ry + 11, bw < 6 ? 6 : bw, 6, 3, T.primary);
    char fr[40]; fitText(ag[a].from, fr, sizeof(fr), F_XS, CARD_W - 178); txt(fr, x + 172, ry + 18, F_XS, T.sub);
  }
}
bool robotLinkLost() { return awvSeen && millis() - awvHbAt > 2000; }
void robotLine(char* main, size_t n, char* sub, size_t n2) {
  sub[0] = 0;
  if (!awvSeen && rb.st == RB_NONE) { strncpy(main, "Robot not connected yet", n); strncpy(sub, "Waiting for the robot's first message", n2); return; }
  switch (rb.st) {
    case RB_COMING:    snprintf(main, n, "Coming for #%d", rb.order); snprintf(sub, n2, "Pickup for Table %d", rb.table); break;
    case RB_KITCHEN:   snprintf(main, n, "Loading #%d", rb.order); snprintf(sub, n2, "At the kitchen"); break;
    case RB_LEAVING: case RB_MOVING:
                       snprintf(main, n, "Delivering #%d -> T%d", rb.order, rb.table); snprintf(sub, n2, "On the way"); break;
    case RB_TABLE:     snprintf(main, n, "At Table %d with #%d", rb.table, rb.order); snprintf(sub, n2, "Waiting for the customer"); break;
    case RB_RETURNING: snprintf(main, n, "Returning to kitchen"); break;
    case RB_OBSTACLE:  snprintf(main, n, "Stopped: obstacle"); snprintf(sub, n2, "Resumes when the path is clear"); break;
    case RB_WAITING:   snprintf(main, n, "Waiting"); break;
    default:           snprintf(main, n, "Free at the kitchen"); break;
  }
}
void drawRobotInfo() {
  int x = CARD_X, y = CY + 98, w = CARD_W; char b[32];
  gfx->fillRoundRect(x, y, w, 4 * 22 + 4, 8, T.surface);
  const char* lab[4] = {"Next pickup", "Robot link", "Last update", "Paused by operator"};
  for (int i = 0; i < 4; i++) {
    int ry = y + 2 + i * 22; if (i) gfx->drawFastHLine(x + 8, ry, w - 16, T.line);
    txt(lab[i], x + 10, ry + 15, F_S, T.sub);
    uint16_t c = T.text;
    if (i == 0) { Order* o = nextPickup(); if (o) snprintf(b, sizeof(b), "#%d - T%d (ready)", o->id, o->table); else strcpy(b, "-"); }
    else if (i == 1) { if (!awvSeen) { strcpy(b, "Not connected"); c = T.sub; } else if (robotLinkLost()) { strcpy(b, "LOST"); c = T.danger; } else { strcpy(b, "Online"); c = T.ok; } }
    else if (i == 2) { if (rb.lastMsg) snprintf(b, sizeof(b), "%lus ago", (unsigned long)((millis() - rb.lastMsg) / 1000)); else strcpy(b, "-"); }
    else strcpy(b, rb.paused ? "Yes" : "No");
    txt(b, x + w - 10, ry + 15, F_SB, c, 2);
  }
}
void drawRobot() {
  int x = CARD_X, y = CY + 5, w = CARD_W; bool lost = robotLinkLost(); char m[40], s[44];
  gfx->fillRoundRect(x, y, w, 54, 8, T.surface); gfx->drawRoundRect(x, y, w, 54, 8, lost ? T.danger : T.line);
  drawFace(x + 8, y + 14, 44, 34, lost ? 2 : 0, lost ? R_RED : R_CYAN);
  if (lost) { strcpy(m, "Robot link lost"); strcpy(s, "No signal > 2 s - robot stopped safely"); }
  else robotLine(m, sizeof(m), s, sizeof(s));
  txt("Now", x + 62, y + 14, F_XS, T.sub);
  txt(m, x + 62, y + 32, F_SB, lost ? T.danger : T.text);
  txt(s, x + 62, y + 47, F_XS, T.sub);
  const char* lab[4] = {"MOVING", "WAITING", "OBSTACLE", "LINK LOST"};
  int on = -1;
  if (rb.st == RB_MOVING || rb.st == RB_COMING || rb.st == RB_LEAVING || rb.st == RB_RETURNING) on = 0;
  else if (rb.st == RB_IDLE || rb.st == RB_WAITING || rb.st == RB_KITCHEN || rb.st == RB_TABLE) on = 1;
  else if (rb.st == RB_OBSTACLE) on = 2;
  int cy = y + 60, cw = (w - 12) / 4;
  for (int i = 0; i < 4; i++) {
    int cx = x + i * (cw + 4); bool alarm = (i == 3 && lost), act = (i == on && !lost);
    gfx->fillRoundRect(cx, cy, cw, 26, 7, alarm ? T.danger : act ? R_BG : T.tint);
    txt(lab[i], cx + cw / 2, cy + 17, F_XSB, alarm ? WHITE16 : act ? R_CYAN : T.sub, 1);
  }
  drawRobotInfo();
}
void drawMenu() {
  if (!nMenu) { txt("No menu yet", CX + CW / 2, 120, F_M, T.text, 1); return; }
  int rows = (nMenu + 1) / 2, h = rows <= 5 ? 36 : 32, w = (CARD_W - 4) / 2;
  txt("Tap an item to mark it sold out", CARD_X + CARD_W / 2, CY + 14, F_XS, T.sub, 1);
  for (int i = 0; i < nMenu; i++) {
    int col = i / rows, row = i % rows, x = CARD_X + col * (w + 4), y = CY + 20 + row * (h + 3);
    bool out = menu[i].out;
    gfx->fillRoundRect(x, y, w, h, 7, out ? T.tint : T.surface); gfx->drawRoundRect(x, y, w, h, 7, out ? T.danger : T.line);
    gfx->fillRoundRect(x + 4, y + 5, 4, h - 10, 2, out ? T.danger : T.ok);
    char nm[24]; fitText(menu[i].name, nm, sizeof(nm), F_SB, w - 18);
    txt(nm, x + 13, y + h / 2 - 1, F_SB, out ? T.sub : T.text);
    txt(out ? "SOLD OUT" : "Available", x + 13, y + h - 6, F_XSB, out ? T.danger : T.ok);
    addHit(x, y, w, h, A_MENU, i);
  }
}
void drawSettings() {
  int x = CARD_X, w = CARD_W, y = CY + 4, cx = x + 86, cw = w - 92;
  gfx->fillRoundRect(x, y, w, 6 * 34, 8, T.surface);
  const char* labels[5] = {"Theme", "Brightness", "Late alert", "Sound", "Auto-Ready"};
  for (int k = 0; k < 6; k++) { int ry = y + k * 34; if (k) gfx->drawFastHLine(x + 8, ry, w - 16, T.line); if (k < 5) txt(labels[k], x + 8, ry + 21, F_SB, T.text); }
  static const char* th[] = {"Light", "Dark"}; static const char* lt[] = {"3m", "5m", "8m", "10m"};
  static const char* sn[] = {"Off", "Beep"}; static const char* ar[] = {"Off", "All ticked"};
  segs(cx, y + 5, cw, 24, th, 2, darkTheme, A_THEME);
  int by = y + 34 + 5;
  button(cx, by, 28, 24, "-", T.primary, WHITE16, A_BRI, -1);
  button(cx + cw - 28, by, 28, 24, "+", T.primary, WHITE16, A_BRI, +1);
  int bx0 = cx + 34, bw = (cw - 68 - 16) / 5;
  for (int i = 0; i < 5; i++) { int bh = 6 + i * 4; gfx->fillRoundRect(bx0 + i * (bw + 4), by + 22 - bh, bw, bh, 2, i <= bri ? T.primary : T.tint); }
  segs(cx, y + 68 + 5, cw, 24, lt, 4, lateIdx, A_LATE);
  segs(cx, y + 102 + 5, cw, 24, sn, 2, soundOn, A_SOUND);
  segs(cx, y + 136 + 5, cw, 24, ar, 2, autoReady, A_AUTO);
  int hw = (w - 24) / 2;
  button(x + 8, y + 170 + 4, hw, 26, "Recent orders", T.primary, WHITE16, A_RECENT, 0, true);
  button(x + 16 + hw, y + 170 + 4, hw, 26, "Calibrate touch", T.primary, WHITE16, A_CAL, 0, true);
}
void drawRecent() {
  int16_t ids[6]; int n = 0;
  for (int pass = 0; pass < 6; pass++) {   // newest first
    Order* best = nullptr;
    for (int i = 0; i < MAXO; i++) {
      Order& o = ord[i]; if (!o.id || o.st < K_READY) continue;
      bool used = false; for (int k = 0; k < n; k++) if (ids[k] == o.id) used = true;
      if (!used && (!best || o.tReady > best->tReady)) best = &o;
    }
    if (!best) break;
    ids[n++] = best->id;
  }
  int x = CARD_X, w = CARD_W, y = CY + 5; char b[24];
  if (!n) txt("Nothing has left the kitchen yet", CX + CW / 2, 110, F_SB, T.sub, 1);
  else gfx->fillRoundRect(x, y, w, n * 30, 8, T.surface);
  for (int k = 0; k < n; k++) {
    Order* o = findOrd(ids[k]); int ry = y + k * 30;
    if (k) gfx->drawFastHLine(x + 8, ry, w - 16, T.line);
    sprintf(b, "#%d", o->id); txt(b, x + 10, ry + 20, F_SB, T.text);
    sprintf(b, "T%d", o->table); chip(x + 46, ry + 8, b, T.tint, T.primaryDk);
    chip(x + 76, ry + 8, stName(o->st), stCol(o->st));
    snprintf(b, sizeof(b), "%lu min ago", (unsigned long)((millis() - o->tReady) / 60000)); txt(b, x + 166, ry + 19, F_XS, T.sub);
    if (o->st == K_READY) button(x + w - 62, ry + 4, 54, 22, "Recall", T.primary, WHITE16, A_RECALL, o->id, true);
  }
  button(x, SH - 28, 80, 24, "Back", T.sub, WHITE16, A_R_BACK, 0, true);
}

void drawNewOv() {
  Order* o = findOrd(ovId); if (!o) { ov = OV_NONE; needFull = true; return; }
  gfx->fillScreen(T.primary);
  txt("NEW ORDER", SW / 2, 40, F_SB, WHITE16, 1);
  char b[72], f[72]; sprintf(b, "%d", o->id);
  int nw = textW(b, F_BIG), hw = textW("#", F_XL) + 4, x0 = SW / 2 - (nw + hw) / 2;
  txt("#", x0, 100, F_XL, WHITE16); txt(b, x0 + hw, 100, F_BIG, WHITE16);
  sprintf(b, "Table %d", o->table); int tw = textW(b, F_M) + 24;
  gfx->fillRoundRect(SW / 2 - tw / 2, 112, tw, 26, 9, WHITE16); txt(b, SW / 2, 131, F_M, T.primaryDk, 1);
  itemsStr(*o, b, sizeof(b)); fitText(b, f, sizeof(f), F_S, 300); txt(f, SW / 2, 166, F_S, WHITE16, 1);
  if (o->note[0]) txt(o->note, SW / 2, 186, F_SB, WHITE16, 1);
  txt("tap to close", SW / 2, 222, F_XS, WHITE16, 1);
  addHit(0, 0, SW, SH, A_OV_CLOSE);
}
int expectedItems() { if (rb.expected > 0) return rb.expected; Order* o = findOrd(ovId); return o ? totalQty(*o) : 0; }
void ringArc(int cx, int cy, float frac, uint16_t c) {   // progress from 12 o'clock, clockwise
  if (frac <= 0) return;
  if (frac > 1) frac = 1;
  float end = 270 + 360 * frac;
  if (end <= 360) gfx->fillArc(cx, cy, 30, 22, 270, end, c);
  else { gfx->fillArc(cx, cy, 30, 22, 270, 360, c); gfx->fillArc(cx, cy, 30, 22, 0, end - 360, c); }
}
void drawLoadDyn() {
  int it = rb.items, ex = expectedItems(); char b[40];
  gfx->fillArc(57, 182, 30, 22, 0, 360, R_BAR);
  if (it > 0 && ex > 0) ringArc(57, 182, (float)it / ex, R_CYAN);
  gfx->fillCircle(57, 182, 21, R_BG);
  if (it >= 0) sprintf(b, "%d/%d", it, ex); else strcpy(b, "--");
  txt(b, 57, 184, F_MB, R_TXT, 1); txt("items", 57, 196, F_XS, R_SUB, 1);
  uint16_t bg, fg;
  if (it < 0) { bg = R_BAR; fg = R_SUB; strcpy(b, "Load cell not connected"); }
  else if (it < ex) { bg = R_WARN_BG; fg = R_WARN; snprintf(b, sizeof(b), "%d of %d items on the tray...", it, ex); }
  else { bg = R_GOOD_BG; fg = R_GOOD; snprintf(b, sizeof(b), "All %d items on the tray", it); }
  gfx->fillRoundRect(118, 158, 192, 22, 7, bg); txt(b, 126, 173, F_XSB, fg);
  bool ok = it < 0 || it >= ex;
  gfx->fillRoundRect(118, 188, 192, 38, 10, ok ? R_CYAN : R_BAR);
  txt("All loaded", 206, 212, F_M, ok ? R_BG : R_SUB, 1);
  tick(262, 202, ok ? R_BG : R_SUB);
  loadDirty = false;
}
void drawLoadOv() {
  Order* o = findOrd(ovId); char b[48], f[48];
  gfx->fillScreen(R_BG);
  gfx->fillCircle(12, 12, 3, R_CYAN); txt("ROBOT IS HERE", 20, 16, F_XSB, R_CYAN);
  drawFace(14, 40, 86, 70, 0, R_CYAN);
  txt("Load me up!", 57, 130, F_XS, R_SUB, 1);
  txt("LOAD ORDER", 118, 22, F_XS, R_SUB);
  sprintf(b, "#%d", ovId); txt(b, 118, 52, F_XL, R_TXT);
  sprintf(f, "TABLE %d", o ? o->table : rb.table); int tw = textW(f, F_SB) + 14, tx = 118 + textW(b, F_XL) + 8;
  gfx->fillRoundRect(tx, 34, tw, 20, 6, R_CYAN); txt(f, tx + tw / 2, 49, F_SB, R_BG, 1);
  if (o) { snprintf(f, sizeof(f), "CHECK THE FOOD - %d PIECES", pieces(*o)); txt(f, 118, 74, F_XSB, R_SUB); } else txt("CHECK THE FOOD", 118, 74, F_XSB, R_SUB);
  if (o) {
    int n = o->nItems < 4 ? o->nItems : 4;
    for (int i = 0; i < n; i++) { sprintf(b, "- %ux %s", o->items[i].qty, o->items[i].name); fitText(b, f, sizeof(f), F_S, 190); txt(f, 118, 92 + i * 16, F_S, R_TXT); }
    if (o->nItems > 4) { sprintf(b, "+%d more", o->nItems - 4); txt(b, 310, 140, F_XS, R_SUB, 2); }
    if (!o->nItems) txt("(no item list)", 118, 92, F_S, R_SUB);
  }
  addHit(118, 188, 192, 38, A_LOADED);
  drawLoadDyn();
  blinkAt = millis() + 3000; blinkClosed = false;
}
void drawLeaveDyn(int sec) {
  char b[4]; sprintf(b, "%d", 3 - sec);
  gfx->fillRect(118, 84, 90, 52, R_BG); txt(b, 118, 132, F_BIG, R_CYAN);
  gfx->fillRoundRect(10, 226, 300, 6, 3, R_BAR);
  int w = 300 * (sec + 1) / 3; gfx->fillRoundRect(10, 226, w > 300 ? 300 : w, 6, 3, R_CYAN);
}
void drawLeaveOv() {
  Order* o = findOrd(ovId); char b[40];
  gfx->fillScreen(R_BG);
  gfx->fillCircle(12, 12, 3, R_GOOD); txt("ALL SET", 20, 16, F_XSB, R_GOOD);
  drawFace(14, 46, 86, 70, 1, R_CYAN);
  int ex = expectedItems(), it = rb.items >= 0 ? rb.items : ex;
  sprintf(b, "%d/%d items", it, ex); int w1 = textW(b, F_XSB) + 22;
  gfx->fillRoundRect(118, 26, w1, 20, 7, R_GOOD_BG); tick(124, 32, R_GOOD); txt(b, 138, 40, F_XSB, R_GOOD);
  gfx->fillRoundRect(124 + w1, 26, 104, 20, 7, R_GOOD_BG); tick(130 + w1, 32, R_GOOD); txt("Cook checked", 144 + w1, 40, F_XSB, R_GOOD);
  txt("Leaving in", 118, 72, F_S, R_SUB);
  sprintf(b, "Off to Table %d", o ? o->table : rb.table); txt(b, 118, 172, F_M, R_TXT);
  drawLeaveDyn(0);
}
void drawProbOv() {
  Order* o = findOrd(prob.id); char b[72], f[72];
  gfx->fillScreen(R_RED_BG);
  gfx->fillCircle(12, 12, 3, R_RED); txt("CUSTOMER REPORT", 20, 16, F_XSB, R_RED);
  drawFace(14, 42, 86, 70, 2, R_RED);
  const char *title, *line;
  if (!strcmp(prob.reason, "MISSING")) { title = "ITEM MISSING"; line = "says something is missing."; }
  else if (!strcmp(prob.reason, "WRONG")) { title = "WRONG ORDER"; line = "says this isn't their order."; }
  else { title = "WRONG TABLE"; line = "says the robot never arrived."; }
  txt(title, 118, 40, F_M, R_RED);
  snprintf(b, sizeof(b), "Table %d %s", prob.table, line); fitText(b, f, sizeof(f), F_XS, 194); txt(f, 118, 58, F_XS, R_TXT);
  if (o) { char it[60]; itemsStr(*o, it, sizeof(it)); snprintf(b, sizeof(b), "Order #%d: %s", o->id, it); }
  else snprintf(b, sizeof(b), "Order #%d", prob.id);
  fitText(b, f, sizeof(f), F_XS, 194); txt(f, 118, 76, F_XS, R_TXT);
  if (prob.still == 1) { gfx->fillRoundRect(118, 86, 194, 20, 6, R_GOOD_BG); txt("Food still on the tray", 126, 100, F_XSB, R_GOOD); }
  else if (prob.still == 0) { gfx->fillRoundRect(118, 86, 194, 20, 6, R_WARN_BG); txt("Food was taken from the tray", 126, 100, F_XSB, R_WARN); }
  txt("Robot has stopped and is waiting.", 118, 124, F_XS, R_SUB);
  sprintf(b, "Send to Table %d", prob.table);
  gfx->fillRoundRect(10, 196, 124, 34, 9, R_CYAN); txt(b, 72, 217, F_SB, R_BG, 1); addHit(10, 196, 124, 34, A_P_SEND);
  gfx->drawRoundRect(140, 196, 84, 34, 9, R_RED); gfx->drawRoundRect(141, 197, 82, 32, 8, R_RED);
  txt("Bring back", 182, 217, F_SB, R_TXT, 1); addHit(140, 196, 84, 34, A_P_BACK);
  gfx->drawRoundRect(230, 196, 80, 34, 9, R_RED); gfx->drawRoundRect(231, 197, 78, 32, 8, R_RED);
  txt("Remake", 270, 217, F_SB, R_TXT, 1); addHit(230, 196, 80, 34, A_P_REMAKE);
}

void drawContent() {
  nHits = 0; visN = 0;
  gfx->fillRect(CX, CY, CW, CH, T.bg);
  switch (page) {
    case P_ORDERS: drawOrders(); break;   case P_DETAIL: drawDetail(); break;
    case P_PREP: drawPrep(); break;       case P_ROBOT: drawRobot(); break;
    case P_MENU: drawMenu(); break;       case P_SET: drawSettings(); break;
    default: drawRecent(); break;
  }
  needContent = false;
}
void drawAll() {
  nHits = 0; visN = 0;
  if (ov == OV_NEW) drawNewOv();
  else if (ov == OV_LOAD) drawLoadOv();
  else if (ov == OV_LEAVE) drawLeaveOv();
  else if (ov == OV_PROB) drawProbOv();
  if (ov == OV_NONE) { drawRail(); drawTop(); drawContent(); }
  needFull = needContent = needTop = needRail = false;
}
void dirtyAll() { if (ov == OV_NONE) { needContent = true; needTop = true; needRail = true; } }

void advance(Order& o) {
  if (o.st == K_PLACED) { o.st = K_PREP; o.tStart = millis(); }
  else if (o.st == K_PREP) { o.st = K_READY; o.tReady = millis(); }
  else return;
  publishOrder(o);
}
void startLeave() {
  ov = OV_LEAVE; leaveStart = millis(); lastLeaveSec = 0; leaveDoneId = ovId ? ovId : rb.order;
  if (!ovId) ovId = rb.order;
  needFull = true; beep(80, 2400);
}
void closeProblem(const char* action) {
  char p[64]; snprintf(p, sizeof(p), "{\"id\":%d,\"action\":\"%s\"}", prob.id, action);
  sendMsg("kitchen/action", p);
  Order* o = findOrd(prob.id);
  if (o) {
    if (!strcmp(action, "RESEND")) o->st = K_DELIVERING;
    else if (!strcmp(action, "RETURN")) o->st = K_READY;
    else {   // REMAKE: back to the top of Orders
      o->st = K_PLACED; o->prio = true; o->tIn = millis(); o->tStart = o->tReady = 0;
      for (int i = 0; i < o->nItems; i++) { o->items[i].done = false; o->items[i].pdone = 0; }
      publishOrder(*o);
    }
  }
  prob.id = 0; ov = OV_NONE; needFull = true;
}
void saveSettings() { prefs.putBool("dark", darkTheme); prefs.putUChar("bri", bri); prefs.putUChar("late", lateIdx); prefs.putBool("snd", soundOn); prefs.putBool("auto", autoReady); }
bool blPwm = false;
void setBright() {
  if (bri >= 4) { if (blPwm) { ledcDetach(BL_PIN); blPwm = false; } pinMode(BL_PIN, OUTPUT); digitalWrite(BL_PIN, HIGH); }
  else { if (!blPwm) { ledcAttach(BL_PIN, 20000, 8); blPwm = true; } ledcWrite(BL_PIN, BRI_DUTY[bri]); }
}
void onTap(int x, int y) {
  if (ov == OV_NEW) { ov = OV_NONE; needFull = true; return; }
  if (ov == OV_LEAVE) return;
  if (ov == OV_NONE && x < RAIL) {
    const uint8_t tabs[5] = {P_ORDERS, P_PREP, P_ROBOT, P_MENU, P_SET};
    int t = y / 48; if (t > 4) t = 4;
    page = tabs[t]; sel = 0; ordPg = 0; dirtyAll(); return;
  }
  for (int i = nHits - 1; i >= 0; i--) {
    Hit h = hits[i];
    if (x < h.x || x >= h.x + h.w || y < h.y || y >= h.y + h.h) continue;
    Order* o;
    switch (h.id) {
      case A_ROW_BTN: o = findOrd(h.arg); if (o && !o->pend) { advance(*o); if (o->st == K_PREP) beep(40, 2600); } break;
      case A_ROW_OPEN: sel = h.arg; dOff = 0; page = P_DETAIL; needTop = true; break;
      case A_D_UP: if (dOff) dOff--; break;
      case A_D_MORE: dOff++; break;
      case A_PG_UP: if (ordPg) ordPg--; break;
      case A_PG_DN: ordPg++; break;
      case A_D_MAIN: o = findOrd(sel); if (o) { advance(*o); if (o->st == K_READY) { page = P_ORDERS; needTop = true; } } break;
      case A_D_UNDO: o = findOrd(sel); if (o && o->st == K_PREP) { o->st = K_PLACED; o->tStart = 0; publishOrder(*o); } break;
      case A_D_BACK: page = P_ORDERS; needTop = true; break;
      case A_D_ITEM: o = findOrd(sel);
        if (o && h.arg / 16 < o->nItems) {
          Item& it = o->items[h.arg / 16]; int pt = h.arg % 16, np = partsOf(it); uint8_t all = (1 << np) - 1;
          if (!pt || !np) { it.done = !it.done; it.pdone = it.done ? all : 0; }   // whole item / combo
          else { it.pdone ^= 1 << (pt - 1); it.done = (it.pdone & all) == all; }   // one part of a combo
          if (autoReady && o->st == K_PREP && doneCount(*o) == o->nItems) { advance(*o); page = P_ORDERS; needTop = true; }
        } break;
      case A_MENU: {
        MenuItem& m = menu[h.arg]; m.out = !m.out;
        char p[64]; snprintf(p, sizeof(p), "{\"item\":\"%s\",\"out\":%s}", m.name, m.out ? "true" : "false");
        sendMsg("menu/soldout", p); break; }
      case A_THEME: darkTheme = h.arg; T = darkTheme ? DARK : LIGHT; saveSettings(); needFull = true; break;
      case A_BRI: bri = constrain((int)bri + h.arg, 0, 4); setBright(); saveSettings(); break;
      case A_LATE: lateIdx = h.arg; saveSettings(); break;
      case A_SOUND: soundOn = h.arg; saveSettings(); beep(60); break;
      case A_AUTO: autoReady = h.arg; saveSettings(); break;
      case A_RECENT: page = P_RECENT; needTop = true; break;
      case A_R_BACK: page = P_SET; needTop = true; break;
      case A_CAL: calibrate(); needFull = true; return;
      case A_RECALL: o = findOrd(h.arg); if (o && o->st == K_READY) { o->st = K_PREP; o->tReady = 0; publishOrder(*o); page = P_ORDERS; needTop = true; } break;
      case A_LOADED: {
        int ex = expectedItems(); if (rb.items >= 0 && rb.items < ex) { beep(150, 900); return; }
        char p[32]; snprintf(p, sizeof(p), "{\"id\":%d}", ovId); sendMsg("kitchen/loaded", p);
        startLeave(); return; }
      case A_P_SEND: closeProblem("RESEND"); return;
      case A_P_BACK: closeProblem("RETURN"); return;
      case A_P_REMAKE: closeProblem("REMAKE"); return;
      case A_OV_CLOSE: ov = OV_NONE; needFull = true; return;
      default: return;
    }
    needContent = true; needRail = true;
    return;
  }
}

void handleMsg(const char* topic, const char* p) {
  Serial.printf("<- %s %s\n", topic, p);
  if (!strcmp(topic, "orders/new")) {
    int id = jInt(p, "id", 0); if (id <= 0) return;
    Order* o = findOrd(id); bool isNew = !o;
    if (!o) { o = newSlot(); if (!o) { Serial.println("! order list full"); return; } memset(o, 0, sizeof(Order)); o->id = id; o->st = K_PLACED; o->tIn = millis(); }
    o->table = jInt(p, "table", o->table);
    char items[220]; if (jStr(p, "items", items, sizeof(items))) parseItems(*o, items);
    jStr(p, "note", o->note, sizeof(o->note));
    if (isNew) {
      beep(120, 2200); led(true, false, true, 600);
      if (ov == OV_NONE) { ov = OV_NEW; ovId = id; newUntil = millis() + 2000; needFull = true; }
      else needRail = true;
    }
    if (ov == OV_NONE) dirtyAll();
  }
  else if (!strcmp(topic, "order/state")) {
    int id = jInt(p, "id", 0); char s[14]; jStr(p, "state", s, sizeof(s)); int st = stFrom(s); if (st < 0) return;
    Order* o = findOrd(id);
    if (!o && st <= K_READY) {
      o = newSlot(); if (!o) return; memset(o, 0, sizeof(Order)); o->id = id; o->tIn = millis();
      o->table = jInt(p, "table", 0); char items[220]; if (jStr(p, "items", items, sizeof(items))) parseItems(*o, items);
    }
    if (!o) return;
    if (st == K_DELIVERED && o->st != K_DELIVERED) { statDelivered++; o->tDone = millis(); }
    if (st == K_READY && !o->tReady) o->tReady = millis();
    o->st = st; o->pend = false;
    dirtyAll();
  }
  else if (!strcmp(topic, "order/ack")) {
    Order* o = findOrd(jInt(p, "id", 0)); char s[14]; jStr(p, "state", s, sizeof(s));
    if (o && stFrom(s) == o->st) { o->pend = false; if (page == P_ORDERS) needContent = true; }
  }
  else if (!strcmp(topic, "order/problem")) {
    prob.id = jInt(p, "id", 0); prob.table = jInt(p, "table", 0); prob.still = jInt(p, "still", -1);
    if (!jStr(p, "reason", prob.reason, sizeof(prob.reason))) strcpy(prob.reason, "NOT_HERE");
    Order* o = findOrd(prob.id); if (o) { o->st = K_PROBLEM; if (!prob.table) prob.table = o->table; }
    ov = OV_PROB; needFull = true; beep(400, 900); led(true, false, false, 1500);
  }
  else if (!strcmp(topic, "awv/status")) {
    char s[14]; jStr(p, "state", s, sizeof(s));
    uint8_t ns = RB_IDLE;
    if (!strcmp(s, "COMING")) ns = RB_COMING; else if (!strcmp(s, "AT_KITCHEN")) ns = RB_KITCHEN;
    else if (!strcmp(s, "LEAVING")) ns = RB_LEAVING; else if (!strcmp(s, "MOVING")) ns = RB_MOVING;
    else if (!strcmp(s, "WAITING")) ns = RB_WAITING; else if (!strcmp(s, "OBSTACLE")) ns = RB_OBSTACLE;
    else if (!strcmp(s, "AT_TABLE")) ns = RB_TABLE; else if (!strcmp(s, "RETURNING")) ns = RB_RETURNING;
    uint8_t old = rb.st;
    rb.order = jInt(p, "order", rb.order); rb.table = jInt(p, "table", rb.table);
    rb.items = jInt(p, "items", -1); rb.expected = jInt(p, "expected", 0); rb.eta = jInt(p, "eta", -1);
    rb.paused = jInt(p, "paused", 0); rb.lastMsg = millis(); rb.st = ns; awvSeen = true;
    if (!awvHbAt) awvHbAt = millis();
    Order* o = findOrd(rb.order);
    if (o) {
      if (ns == RB_COMING && o->st == K_READY) o->st = K_ASSIGNED;
      if ((ns == RB_LEAVING || ns == RB_MOVING) && o->st >= K_READY && o->st < K_DELIVERING) o->st = K_DELIVERING;
    }
    if (ov != OV_PROB) {
      if (ns == RB_KITCHEN) {
        if (ov != OV_LOAD) { ov = OV_LOAD; ovId = rb.order; lastItems = rb.items; needFull = true; beep(150, 1800); }
        else { if (rb.items > lastItems) beep(60, 2600); lastItems = rb.items; loadDirty = true; }
      }
      else if (ns == RB_LEAVING && ov != OV_LEAVE && rb.order != leaveDoneId) { ovId = rb.order; startLeave(); }
      else if (ov == OV_LOAD && ns != RB_KITCHEN) { ov = OV_NONE; needFull = true; }
    }
    if (old != ns) { needTop = true; needRail = true; if (page == P_ROBOT) needContent = true; }
  }
  else if (!strcmp(topic, "gw/time")) { strncpy(clockTxt, p, 5); clockTxt[5] = 0; needTop = true; }
  else if (!strcmp(topic, "menu/list")) {
    nMenu = 0; const char* s = p;
    while (*s && nMenu < MAXMENU) {
      const char* c = strchr(s, ','); size_t len = c ? (size_t)(c - s) : strlen(s);
      MenuItem& m = menu[nMenu]; m.out = false; m.nParts = 0;
      if (len && s[len - 1] == '!') { m.out = true; len--; }
      if (len > sizeof(m.name) - 1) len = sizeof(m.name) - 1;
      memcpy(m.name, s, len); m.name[len] = 0;
      if (m.name[0]) nMenu++;
      s = c ? c + 1 : s + strlen(s);
    }
    if (page == P_MENU) needContent = true;
  }
  else if (!strcmp(topic, "menu/parts")) {
    char buf[120]; strncpy(buf, p, sizeof(buf) - 1); buf[sizeof(buf) - 1] = 0;
    char* save = nullptr; char* tok = strtok_r(buf, "|", &save); if (!tok) return;
    MenuItem* m = menuFind(tok); if (!m) return;
    m->nParts = 0;
    while ((tok = strtok_r(nullptr, "|", &save)) && m->nParts < 4) { strncpy(m->parts[m->nParts], tok, 15); m->parts[m->nParts][15] = 0; m->nParts++; }
    if (page == P_DETAIL || page == P_PREP) needContent = true;
  }
}

void demoHelp() {
  Serial.println("Test keys: n new order | c robot coming | k robot at kitchen | i +1 item on tray");
  Serial.println("           g robot leaves | t robot at table | d delivered | p customer: wrong table");
  Serial.println("           m missing item report | o obstacle | w waiting | h robot heartbeat on/off | v invert colours | ? help");
}
void demoKey(char c) {
  static int demoId = 100; char p[200];
  Order* r = findOrd(rb.order); if (!r) r = nextPickup();
  int rid = r ? r->id : rb.order, rt = r ? r->table : rb.table;
  switch (c) {
    case 'n': {
      const char* sets[4] = {"Burger:1,Water:2", "Pasta:1,Salad:1", "Burger:2,Fries:1,Juice:1", "Fries:1"};
      snprintf(p, sizeof(p), "{\"id\":%d,\"table\":%d,\"items\":\"%s\",\"note\":\"%s\"}", demoId++, 1 + (int)random(2), sets[random(4)], random(3) == 0 ? "no onions" : "");
      handleMsg("orders/new", p); break; }
    case 'c': if (!r) { Serial.println("Mark an order READY first"); break; }
      snprintf(p, sizeof(p), "{\"state\":\"COMING\",\"order\":%d,\"table\":%d,\"eta\":8}", rid, rt); handleMsg("awv/status", p); break;
    case 'k': snprintf(p, sizeof(p), "{\"state\":\"AT_KITCHEN\",\"order\":%d,\"table\":%d,\"items\":0}", rid, rt); handleMsg("awv/status", p); break;
    case 'i': snprintf(p, sizeof(p), "{\"state\":\"AT_KITCHEN\",\"order\":%d,\"table\":%d,\"items\":%d}", rid, rt, rb.items < 0 ? 1 : rb.items + 1); handleMsg("awv/status", p); break;
    case 'g': snprintf(p, sizeof(p), "{\"state\":\"LEAVING\",\"order\":%d,\"table\":%d}", rid, rt); handleMsg("awv/status", p); break;
    case 't': snprintf(p, sizeof(p), "{\"state\":\"AT_TABLE\",\"order\":%d,\"table\":%d}", rid, rt); handleMsg("awv/status", p); break;
    case 'd': snprintf(p, sizeof(p), "{\"id\":%d,\"state\":\"DELIVERED\"}", rid); handleMsg("order/state", p);
              snprintf(p, sizeof(p), "{\"state\":\"RETURNING\",\"order\":%d,\"table\":%d}", rid, rt); handleMsg("awv/status", p); break;
    case 'p': snprintf(p, sizeof(p), "{\"id\":%d,\"table\":%d,\"reason\":\"NOT_HERE\",\"still\":1}", rid, rt); handleMsg("order/problem", p); break;
    case 'm': snprintf(p, sizeof(p), "{\"id\":%d,\"table\":%d,\"reason\":\"MISSING\",\"still\":0}", rid, rt); handleMsg("order/problem", p); break;
    case 'o': snprintf(p, sizeof(p), "{\"state\":\"OBSTACLE\",\"order\":%d,\"table\":%d}", rid, rt); handleMsg("awv/status", p); break;
    case 'w': snprintf(p, sizeof(p), "{\"state\":\"WAITING\",\"order\":%d,\"table\":%d}", rid, rt); handleMsg("awv/status", p); break;
    case 'h': demoRobot = !demoRobot; Serial.println(demoRobot ? "robot heartbeat ON" : "robot heartbeat OFF (link lost in 2 s)"); break;
    case 'v': { static bool inv = SCREEN_INV; inv = !inv; gfx->invertDisplay(inv); Serial.printf("invert %d (set SCREEN_INV to keep it)\n", inv); break; }
    case '?': demoHelp(); break;
  }
}

void splash(const char* msg) {
  gfx->fillScreen(LIGHT.primary);
  drawFace(SW / 2 - 40, 46, 80, 64, 0, WHITE16);
  txt("Kitchen", SW / 2, 160, F_XL, WHITE16, 1);
  txt("Byte & Bite", SW / 2, 182, F_SB, WHITE16, 1);
  txt(msg, SW / 2, 222, F_XS, WHITE16, 1);
}
void setup() {
  Serial.begin(115200); delay(200);
  Serial.println("Kitchen display v4 starting");
  pinMode(27, OUTPUT); digitalWrite(27, HIGH);
  pinMode(T_CS, OUTPUT); digitalWrite(T_CS, HIGH);
  pinMode(T_CLK, OUTPUT); digitalWrite(T_CLK, LOW); pinMode(T_MOSI, OUTPUT); pinMode(T_MISO, INPUT); pinMode(T_IRQ, INPUT);
  if (LED_R >= 0) { pinMode(LED_R, OUTPUT); pinMode(LED_G, OUTPUT); pinMode(LED_B, OUTPUT); led(false, false, false, 0); }
  if (SPK_PIN >= 0) { ledcAttach(SPK_PIN, 2000, 8); ledcWriteTone(SPK_PIN, 0); }

  prefs.begin("kitchen4", false);
  darkTheme = prefs.getBool("dark", false); bri = min((int)prefs.getUChar("bri", 4), 4);
  lateIdx = min((int)prefs.getUChar("late", 1), 3); soundOn = prefs.getBool("snd", true); autoReady = prefs.getBool("auto", false);
  T = darkTheme ? DARK : LIGHT; setBright();

  gfx->begin(SPI_HZ);
  if (USE_WAKE) { wake->begin(SPI_HZ); bus->beginWrite(); bus->writeC8D8(0x3A, 0x55); bus->endWrite(); }
  gfx->setRotation(SCREEN_ROT);
  gfx->invertDisplay(SCREEN_INV);
  digitalWrite(T_CS, LOW); tRd(0x90); digitalWrite(T_CS, HIGH);   // touch chip: IRQ on
  splash("Starting...");

  tapQ = xQueueCreate(8, sizeof(TapXY));
  inQ  = xQueueCreate(12, sizeof(Msg));
  outQ = xQueueCreate(12, sizeof(Msg));
  touchPause = true;
  xTaskCreatePinnedToCore(touchTask, "touch", 3072, nullptr, 2, nullptr, 0);
  bool penDown = digitalRead(T_IRQ) == LOW;
  if (penDown || prefs.getBytes("cal3", &cal, sizeof(cal)) != sizeof(cal)) { while (digitalRead(T_IRQ) == LOW) delay(10); delay(300); calibrate(); }
  pauseTouch(false);

  nMenu = 0;

  splash("Connecting to RestaurantNet...");
  WiFi.mode(WIFI_STA); WiFi.begin(SSID, PASS);
  const char* topics[8] = {"orders/new", "order/state", "order/ack", "order/problem", "awv/status", "gw/time", "menu/list", "menu/parts"};
  for (int i = 0; i < 8; i++) mqtt.subscribe(topics[i], onMqtt);
  mqtt.subscribe("awv/hb", onMqtt);
  mqtt.subscribe("gw/hb", onMqtt);
  smq::begin(smq::ID_KITCHEN);
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);
  delay(400);
  needFull = true;
  demoHelp();
}

void loop() {
  uint32_t now = millis();
  Msg m; int k = 0;
  while (k < 4 && xQueueReceive(inQ, &m, 0) == pdTRUE) { handleMsg(m.topic, m.payload); k++; }
  bool on = netOnline;
  if (on != wasOnline) { wasOnline = on; Serial.println(on ? "MQTT connected" : "MQTT disconnected"); if (on) sendMsg("kitchen/hello", "{\"v\":5}"); if (ov == OV_NONE) needTop = true; }

  static uint32_t hbAt = 0;
  if (on && now - hbAt >= 1000) { hbAt = now; Msg h; strcpy(h.topic, "kitchen/hb"); strcpy(h.payload, "1"); xQueueSend(outQ, &h, 0); }

  // 2) taps
  int x, y; if (getTap(x, y)) { Serial.printf("tap %d,%d\n", x, y); onTap(x, y); }

  // 3) test keys
  if (Serial.available()) { char c = Serial.read(); if (c > ' ') demoKey(c); }
  if (demoRobot) { awvHbAt = now; awvSeen = true; }

  // 4) timers for pop-ups, sound, LED, resend
  if (ov == OV_NEW && now > newUntil) { ov = OV_NONE; needFull = true; }
  if (ov == OV_LEAVE) {
    int sec = (now - leaveStart) / 1000;
    if (sec >= 3) {
      Order* o = findOrd(ovId); if (o && o->st < K_DELIVERING) o->st = K_DELIVERING;
      ov = OV_NONE; ovId = 0; needFull = true;
    } else if (sec != lastLeaveSec) { lastLeaveSec = sec; drawLeaveDyn(sec); beep(80, 2400); }
  }
  if (ov == OV_LOAD && loadDirty) drawLoadDyn();
  if (ov == OV_LOAD && now > blinkAt) {   // robot blinks
    blinkClosed = !blinkClosed; drawEyes(14, 40, 86, 70, blinkClosed ? 3 : 0, R_CYAN);
    blinkAt = now + (blinkClosed ? 150 : 3000);
  }
  if (beepUntil && now > beepUntil) { if (SPK_PIN >= 0) ledcWriteTone(SPK_PIN, 0); beepUntil = 0; }
  if (ledUntil && now > ledUntil) { led(false, false, false, 0); ledUntil = 0; }
  if (NEED_ACK) for (int i = 0; i < MAXO; i++) if (ord[i].id && ord[i].pend && now - ord[i].pendAt > 2000) publishOrder(ord[i]);

  // 5) robot link watch
  bool lost = robotLinkLost();
  if (lost != linkLostShown) { linkLostShown = lost; if (lost) beep(300, 900); if (ov == OV_NONE) { needRail = true; needTop = true; if (page == P_ROBOT) needContent = true; } }

  // 6) drawing — only what changed
  if (needFull) drawAll();
  else if (ov == OV_NONE) { if (needContent) drawContent(); if (needTop) drawTop(); if (needRail) drawRail(); }

  // 7) small live updates
  static uint32_t lastSec = 0, lastPulse = 0;
  if (ov == OV_NONE && now - lastSec >= 1000) {
    lastSec = now;
    if (page == P_ORDERS) {
      for (int i = 0; i < visN; i++) {
        Order* o = findOrd(visIds[i]); if (!o) continue;
        uint32_t el = now - o->tIn, lim = LATE_MIN[lateIdx] * 60000UL;
        if ((el >= lim && el < lim + 1100) || (el >= 180000UL && el < 181100UL)) { needContent = true; break; }   // colour changes
        drawRowTimer(i, *o);
      }
    } else if (page == P_ROBOT) drawRobotInfo();
  }
  if (ov == OV_NONE && page == P_ORDERS && now - lastPulse >= 600) {   // late rows pulse their border
    lastPulse = now; pulseOn = !pulseOn;
    for (int i = 0; i < visN; i++) { Order* o = findOrd(visIds[i]); if (o && isLate(*o)) gfx->drawRoundRect(CARD_X, rowY(i), CARD_W, 49, 8, pulseOn ? T.danger : T.line); }
  }
  delay(2);
}
