// =====================================================================================
// Byte & Bite · Edge gateway
// =====================================================================================
// Wi-Fi access point "RestaurantNet" (192.168.4.1), MQTT broker, order manager and web server.
//   /t/1, /t/2  table ordering pages     /op  operator dashboard     /test  test page
// Gives the AWV one delivery at a time (oldest READY order first); orders survive a reset.
//
// Files:     Gateway.ino · web_assets.h (pages + photos) · secure_mqtt.h
// Libraries: PicoMQTT (mlesniew)
// Board:     ESP32 Dev Module · Partition "Huge APP (3MB No OTA)" if the sketch is too big
//
// MQTT topics
//  gateway -> kitchen : orders/new · order/state · order/ack · order/problem · menu/list · menu/parts · gw/hb · gw/time
//  kitchen -> gateway : order/status · kitchen/loaded · kitchen/action · menu/soldout · kitchen/hello · kitchen/hb
//  gateway -> AWV     : awv/task · awv/go · awv/done · awv/cmd (HOLD | RETURN | STOP | RESUME)
//  AWV -> gateway     : awv/status · awv/hb
// =====================================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <DNSServer.h>
#include <esp_system.h>
#include "web_assets.h"   // PAGE_GZ, OP_GZ, IMG_DATA[], IMG_LEN[]
#include "secure_mqtt.h"   // AES-128-GCM for every MQTT message

// ---------------------------- settings you may change ----------------------------------
const char* SSID = "RestaurantNet";
const char* PASS = "YOUR_WIFI_PASSWORD";   // >= 8 characters, same on kitchen + robot
const int N_TABLES = 2;
const int ON_TIME_MIN = 12;
const int WIFI_CHANNEL = 6;   // 2.4 GHz channel
const int WIFI_MAX_CLIENTS = 10;

struct MenuDef { const char* name; const char* desc; const char* emoji; const char* cat; const char* parts; uint8_t pieces; };
MenuDef MENU[] = {
  { "Breakfast delight", "Bread, egg skewer, orange juice",                "🍞", "Combos",   "Bread|Egg skewer|Orange juice",                 3 },
  { "Friday Afternoon",  "2 meat skewers, lime soda",                      "🍢", "Combos",   "2 Meat skewers|Lime soda",                      3 },
  { "Egg Delicacy",      "Egg toast, fried egg, chicken wing, apple soda", "🍳", "Combos",   "Egg toast|Fried egg|Chicken wing|Apple soda",   4 },
  { "Pro - Bro",         "Grilled chicken, corn, Gatorade",                "🍗", "Combos",   "Grilled chicken|Corn|Gatorade",                 3 },
  { "Bao Combo",         "Pink bao, shrimp toast, pink lemonade",          "🥟", "Combos",   "Pink bao|Shrimp toast|Pink lemonade",           3 },
  { "Berry Scoop",       "Strawberry ice cream",                           "🍓", "Desserts", "", 1 },
  { "Strawberry Tart",   "Fruit tart with strawberry",                     "🥧", "Desserts", "", 1 },
  { "Happy Waffle",      "Waffle with icing",                              "🧇", "Desserts", "", 1 },
  { "Heart Pudding",     "Strawberry cream pudding",                       "💗", "Desserts", "", 1 },
  { "Ice Cream",         "Strawberry cone with sprinkles",                 "🍦", "Desserts", "", 1 },
};
const int N_MENU = sizeof(MENU) / sizeof(MENU[0]);
static_assert(N_MENU <= 12, "max 12 menu items");

// ---------------------------- types (keep at the top) ----------------------------------
enum GSt : uint8_t { G_PLACED, G_PREP, G_READY, G_ASSIGNED, G_DELIVERING, G_ARRIVED, G_DELIVERED, G_PROBLEM };
const char* GNAME[] = {"PLACED", "PREPARING", "READY", "ASSIGNED", "DELIVERING", "ARRIVED", "DELIVERED", "PROBLEM"};
const char* PROBNAME[] = {"", "WRONG", "MISSING", "NOT_HERE"};
struct GItem  { uint8_t mi, qty; };   // menu index + quantity
struct GOrder { int16_t id; uint8_t table, st, nItems, prob; GItem items[8]; char note[24];
                uint32_t tPlaced, tStart, tReady, tLeave, tDone; };
struct LogRec { uint32_t at;
                int16_t id; uint8_t table, prob, flags, q[6];   // q = quantity per menu item, 2 per byte
                uint16_t w, c, r, d; };
struct RobotInfo { char st[12]; int16_t order; int8_t table, items, bat; uint32_t hbAt, msgAt; int16_t task; uint32_t taskAt; };
struct InMsg { char topic[24]; char payload[300]; };
struct OpEv { uint32_t ms, seq; char type; char txt[47]; };

// ---------------------------- objects + state -----------------------------------------
WebServer web(80);
PicoMQTT::Server mqtt;   // MQTT broker on port 1883
DNSServer dns;
Preferences prefs;

const int MAXG = 20;
GOrder ords[MAXG];   // id 0 = free
int nextId = 1;
bool soldOut[12] = {false};
RobotInfo robot = { "NONE", 0, 0, -1, -1, 0, 0, 0, 0 };
bool fakeRobot = false;
bool dirty = false;
uint32_t lastHb = 0, lastSave = 0, lastTime = 0, lastDispatch = 0, kitchenHbAt = 0;
int clockBase = -1; uint32_t clockAt = 0;   // minutes of day, from the customers' phones
uint32_t epochBase = 0, epochAt = 0;   // unix time from a phone or the operator page

const int MAXLOG = 60;
LogRec olog[MAXLOG]; uint8_t logN = 0, logPos = 0; uint16_t logVer = 1;

InMsg inbox[12]; uint8_t inHead = 0, inTail = 0;   // MQTT messages wait here until loop()
char logBuf[30][64]; uint8_t lbPos = 0, lbCount = 0;
const int MAXEV = 50; OpEv evs[MAXEV]; uint8_t evPos = 0; uint32_t evSeq = 0;
char orderKeys[8][12]; int16_t orderKeyId[8]; uint8_t orderKeyPos = 0;   // so a retried order is not placed twice

void logEvT(char type, const char* fmt, ...) {
  char msg[52]; va_list ap; va_start(ap, fmt); vsnprintf(msg, sizeof(msg), fmt, ap); va_end(ap);
  uint32_t s = millis() / 1000;
  if (clockBase >= 0) { int m = (clockBase + (millis() - clockAt) / 60000) % 1440; snprintf(logBuf[lbPos], 64, "%02d:%02d:%02lu %s", m / 60, m % 60, (unsigned long)(s % 60), msg); }
  else snprintf(logBuf[lbPos], 64, "+%lus %s", (unsigned long)s, msg);
  Serial.println(logBuf[lbPos]);
  lbPos = (lbPos + 1) % 30; if (lbCount < 30) lbCount++;
  OpEv& e = evs[evPos]; e.ms = millis(); e.seq = ++evSeq; e.type = type;
  strncpy(e.txt, msg, sizeof(e.txt) - 1); e.txt[sizeof(e.txt) - 1] = 0;
  evPos = (evPos + 1) % MAXEV;
}
#define logEv(...) logEvT('s', __VA_ARGS__)

bool jFind(const char* s, const char* key, const char** val) {
  char pat[24]; snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(s, pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  p++; while (*p == ' ') p++; *val = p; return true;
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
String jsonEsc(const char* s) { String o; for (; *s; s++) { if (*s == '"' || *s == '\\') o += '\\'; o += *s; } return o; }

GOrder* findOrd(int id) { if (id <= 0) return nullptr; for (int i = 0; i < MAXG; i++) if (ords[i].id == id) return &ords[i]; return nullptr; }
GOrder* newSlot() {
  for (int i = 0; i < MAXG; i++) if (!ords[i].id) return &ords[i];
  GOrder* old = nullptr;   // full: reuse the oldest delivered order
  for (int i = 0; i < MAXG; i++) if (ords[i].st == G_DELIVERED && (!old || ords[i].tDone < old->tDone)) old = &ords[i];
  return old;
}
String itemsCanon(const GOrder& o) {   // "Bao Combo:1,Ice Cream:2" for the kitchen
  String s; for (int i = 0; i < o.nItems; i++) { if (i) s += ','; s += MENU[o.items[i].mi].name; s += ':'; s += o.items[i].qty; } return s;
}
String itemsNice(const GOrder& o) {   // "1× Bao Combo, 2× Ice Cream" for the phone
  String s; for (int i = 0; i < o.nItems; i++) { if (i) s += ", "; s += o.items[i].qty; s += "× "; s += MENU[o.items[i].mi].name; } return s;
}
String qtyDigits(const GOrder& o) {
  String s; for (int m = 0; m < N_MENU; m++) { int q = 0; for (int i = 0; i < o.nItems; i++) if (o.items[i].mi == m) q += o.items[i].qty; s += (char)('0' + (q > 9 ? 9 : q)); } return s;
}
int menuIndex(const char* name) { for (int i = 0; i < N_MENU; i++) if (!strcmp(MENU[i].name, name)) return i; return -1; }
bool robotOnline() { return robot.hbAt && millis() - robot.hbAt < 2000; }
bool kitchenOnline() { return kitchenHbAt && millis() - kitchenHbAt < 3000; }
int totalQty(const GOrder& o) { int q = 0; for (int i = 0; i < o.nItems; i++) q += o.items[i].qty; return q; }
int totalPieces(const GOrder& o) { int q = 0; for (int i = 0; i < o.nItems; i++) q += o.items[i].qty * MENU[o.items[i].mi].pieces; return q; }   // what goes on the tray
uint32_t epochNow() { return epochBase ? epochBase + (millis() - epochAt) / 1000 : 0; }

void pub(const char* topic, const String& payload) {   // encrypt, then publish
  static char sealed[600];
  if (smq::seal(topic, payload.c_str(), sealed, sizeof(sealed))) mqtt.publish(topic, sealed);
  else Serial.printf("! could not encrypt %s (too long?)\n", topic);
}
void publishState(const GOrder& o) {
  if (o.st == G_PROBLEM) return;
  const char* st = o.st == G_ARRIVED ? "DELIVERING" : GNAME[o.st];
  String p = "{\"id\":" + String(o.id) + ",\"state\":\"" + st + "\",\"table\":" + String(o.table) +
             ",\"items\":\"" + itemsCanon(o) + "\"}";
  pub("order/state", p);
}
void publishMenu() {   // "Name,Name!,..."  ('!' = sold out)
  String s; for (int i = 0; i < N_MENU; i++) { if (i) s += ','; s += MENU[i].name; if (soldOut[i]) s += '!'; }
  pub("menu/list", s);
}
void publishParts() {
  for (int i = 0; i < N_MENU; i++) if (MENU[i].parts[0]) pub("menu/parts", String(MENU[i].name) + "|" + MENU[i].parts);
}

// ---------------------------- delivered-order log (dashboard statistics) --------------
uint16_t secs(uint32_t a, uint32_t b) { if (!a || !b || b < a) return 0; uint32_t s = (b - a) / 1000; return s > 65000 ? 65000 : s; }
void saveLog() { prefs.putBytes("olog", olog, sizeof(olog)); prefs.putUChar("logN", logN); prefs.putUChar("logP", logPos); }
void logDelivered(const GOrder& o) {
  LogRec& r = olog[logPos]; memset(&r, 0, sizeof(r));
  r.id = o.id; r.table = o.table; r.prob = o.prob;
  uint32_t e = epochNow();
  if (e && o.tPlaced) r.at = e - (millis() - o.tPlaced) / 1000;
  else { r.at = o.tPlaced / 1000; r.flags = 1; }   // clock not known yet: fixed later
  uint32_t st = o.tStart ? o.tStart : o.tPlaced, rd = o.tReady ? o.tReady : st, lv = o.tLeave ? o.tLeave : rd;
  r.w = secs(o.tPlaced, st); r.c = secs(st, rd); r.r = secs(rd, lv); r.d = secs(lv, o.tDone);
  for (int i = 0; i < o.nItems; i++) { int m = o.items[i].mi; int q = ((r.q[m / 2] >> (4 * (m & 1))) & 15) + o.items[i].qty; if (q > 15) q = 15;
    r.q[m / 2] = (r.q[m / 2] & ~(15 << (4 * (m & 1)))) | (q << (4 * (m & 1))); }
  logPos = (logPos + 1) % MAXLOG; if (logN < MAXLOG) logN++;
  logVer++; saveLog();
}
void setClock(uint32_t e) {
  bool first = !epochBase;
  epochBase = e; epochAt = millis();
  if (!first) return;
  bool ch = false;
  for (int i = 0; i < logN; i++) if (olog[i].flags & 1) { olog[i].at = e - (millis() / 1000 - olog[i].at); olog[i].flags &= ~1; ch = true; }
  if (ch) { logVer++; saveLog(); }
}

void setState(GOrder& o, uint8_t st, bool tellKitchen = true) {
  if (o.st == st) return;
  o.st = st; dirty = true;
  uint32_t now = millis();
  if (st == G_PREP && !o.tStart) o.tStart = now;
  if (st == G_READY) o.tReady = now;
  if (st == G_DELIVERING && !o.tLeave) o.tLeave = now;
  if (st == G_DELIVERED) o.tDone = now;
  switch (st) {
    case G_PLACED:     logEvT('o', "#%d back to the kitchen", o.id); break;
    case G_PREP:       logEvT('o', "#%d kitchen started", o.id); break;
    case G_READY:      logEvT('o', "#%d ready for pickup", o.id); break;
    case G_ASSIGNED:   logEvT('r', "#%d robot assigned -> T%d", o.id, o.table); break;
    case G_DELIVERING: logEvT('r', "#%d robot left the kitchen -> T%d", o.id, o.table); break;
    case G_ARRIVED:    logEvT('r', "#%d robot arrived at T%d", o.id, o.table); break;
    case G_DELIVERED:  logEvT('o', "#%d delivered, customer confirmed", o.id); break;
    default: break;
  }
  if (st == G_DELIVERED) logDelivered(o);
  if (tellKitchen) publishState(o);
}

// ---------------------------- saving (survives a gateway reset) -----------------------
void saveNow() { prefs.putInt("next", nextId); prefs.putBytes("ords3", ords, sizeof(ords)); prefs.putBytes("sold3", soldOut, sizeof(soldOut)); dirty = false; lastSave = millis(); }
void loadSaved() {
  nextId = prefs.getInt("next", 1);
  if (prefs.getBytes("ords3", ords, sizeof(ords)) != sizeof(ords)) memset(ords, 0, sizeof(ords));
  prefs.getBytes("sold3", soldOut, sizeof(soldOut));
  if (prefs.getBytes("olog", olog, sizeof(olog)) == sizeof(olog)) { logN = prefs.getUChar("logN", 0); logPos = prefs.getUChar("logP", 0); }
  else { memset(olog, 0, sizeof(olog)); logN = logPos = 0; }
  if (logN > MAXLOG) logN = MAXLOG;
  if (logPos >= MAXLOG) logPos = 0;
  for (int i = 0; i < logN; i++) if (olog[i].flags & 1) { olog[i].at = 0; olog[i].flags &= ~1; }   // old boot, time unknown
  int open = 0;
  for (int i = 0; i < MAXG; i++) if (ords[i].id) {
    bool bad = ords[i].nItems > 8; for (int k = 0; k < ords[i].nItems && !bad; k++) if (ords[i].items[k].mi >= N_MENU) bad = true;
    if (bad) { memset(&ords[i], 0, sizeof(GOrder)); continue; }   // menu changed: drop it
    uint32_t now = millis();   // old clock values mean nothing now
    ords[i].tPlaced = now; ords[i].tStart = ords[i].tStart ? now : 0; ords[i].tReady = ords[i].tReady ? now : 0;
    ords[i].tLeave = ords[i].tLeave ? now : 0; ords[i].tDone = ords[i].tDone ? now : 0;
    if (ords[i].st == G_ASSIGNED) ords[i].st = G_READY;   // robot will be asked again
    if (ords[i].st != G_DELIVERED) open++;
  }
  Serial.printf("Restored %d open orders, %d logged deliveries, next order number %d\n", open, logN, nextId);
}

void dispatch() {
  if (robot.task || !(robotOnline() || fakeRobot)) return;
  GOrder* best = nullptr;
  for (int i = 0; i < MAXG; i++) if (ords[i].id && ords[i].st == G_READY && (!best || ords[i].tReady < best->tReady)) best = &ords[i];
  if (!best) return;
  robot.task = best->id; robot.taskAt = millis();
  String p = "{\"order\":" + String(best->id) + ",\"table\":" + String(best->table) + ",\"items\":" + String(totalPieces(*best)) + "}";
  pub("awv/task", p);
  setState(*best, G_ASSIGNED);
}

void robotWatchdog() {
  static uint32_t t = 0; if (millis() - t < 1500) return; t = millis();
  if (fakeRobot || !robotOnline() || !robot.order || millis() - robot.msgAt > 2500) return;
  GOrder* o = findOrd(robot.order); if (!o) return;
  if (!strcmp(robot.st, "AT_KITCHEN") && o->st == G_DELIVERING)   // cook tapped All loaded, AWV still waiting
    pub("awv/go", String("{\"order\":") + o->id + ",\"table\":" + o->table + "}");
  else if (!strcmp(robot.st, "AT_TABLE") && o->st == G_DELIVERED)
    pub("awv/done", "{\"order\":" + String(o->id) + "}");
}

void handleIn(const char* topic, const char* p) {
  if (!strcmp(topic, "order/status")) {   // kitchen: PLACED / PREPARING / READY
    GOrder* o = findOrd(jInt(p, "id", 0)); if (!o) return;
    char s[14]; jStr(p, "state", s, sizeof(s));
    uint8_t st = !strcmp(s, "READY") ? G_READY : !strcmp(s, "PREPARING") ? G_PREP : G_PLACED;
    if (st == G_PLACED && o->st >= G_ASSIGNED && robot.task == o->id) { pub("awv/cmd", "RETURN"); robot.task = 0; }   // remake
    setState(*o, st, false);
    pub("order/ack", String("{\"id\":") + o->id + ",\"state\":\"" + GNAME[st] + "\"}");
    if (st == G_READY) dispatch();
  }
  else if (!strcmp(topic, "kitchen/loaded")) {   // cook tapped "All loaded"
    GOrder* o = findOrd(jInt(p, "id", 0)); if (!o) return;
    pub("awv/go", String("{\"order\":") + o->id + ",\"table\":" + o->table + "}");
    setState(*o, G_DELIVERING);
  }
  else if (!strcmp(topic, "kitchen/action")) {   // answer to a customer report
    GOrder* o = findOrd(jInt(p, "id", 0)); if (!o) return;
    char a[10]; jStr(p, "action", a, sizeof(a));
    logEvT('p', "#%d kitchen chose %s", o->id, a);
    if (!strcmp(a, "RESEND")) { pub("awv/go", String("{\"order\":") + o->id + ",\"table\":" + o->table + "}"); o->tLeave = 0; setState(*o, G_DELIVERING); }
    else if (!strcmp(a, "RETURN")) { pub("awv/cmd", "RETURN"); robot.task = 0; setState(*o, G_READY); }
    else { pub("awv/cmd", "RETURN"); robot.task = 0; setState(*o, G_PLACED, false); }   // REMAKE
  }
  else if (!strcmp(topic, "menu/soldout")) {
    char n[24]; jStr(p, "item", n, sizeof(n)); int i = menuIndex(n);
    if (i >= 0) { soldOut[i] = jInt(p, "out", 0); dirty = true; logEv("%s %s", n, soldOut[i] ? "sold out" : "available"); }
  }
  else if (!strcmp(topic, "kitchen/hello")) {   // kitchen (re)connected: send everything again
    kitchenHbAt = millis();
    publishMenu(); publishParts();
    for (int i = 0; i < MAXG; i++) if (ords[i].id && ords[i].st != G_DELIVERED) publishState(ords[i]);
    logEv("kitchen screen connected");
  }
  else if (!strcmp(topic, "awv/status")) {   // robot reports what it is doing
    char s[12]; jStr(p, "state", s, sizeof(s));
    int id = jInt(p, "order", robot.order);
    robot.order = id; robot.items = jInt(p, "items", -1); robot.table = jInt(p, "table", robot.table);
    robot.bat = jInt(p, "bat", robot.bat); robot.msgAt = millis();
    if (strcmp(s, robot.st)) logEvT('r', "robot %s%s", s, id ? (String(" #") + id).c_str() : "");
    strncpy(robot.st, s, sizeof(robot.st) - 1);
    GOrder* o = findOrd(id);
    if (o) {
      if (!strcmp(s, "COMING") && o->st == G_READY) setState(*o, G_ASSIGNED);
      if ((!strcmp(s, "LEAVING") || !strcmp(s, "MOVING")) && o->st >= G_READY && o->st < G_DELIVERING) setState(*o, G_DELIVERING);
      if (!strcmp(s, "AT_TABLE") && o->st >= G_ASSIGNED && o->st <= G_DELIVERING) setState(*o, G_ARRIVED);
    }
    if (strcmp(s, "IDLE") && id > 0) robot.task = id;   // AWV is busy with this order
    if (!strcmp(s, "IDLE") && millis() - robot.taskAt > 3000) {
      if (robot.task) { GOrder* t = findOrd(robot.task); if (t && t->st == G_ASSIGNED) { setState(*t, G_READY, false); logEv("AWV missed the task - sending it again"); } }
      robot.task = 0; robot.order = 0; robot.table = 0;
    }
  }
}

// MQTT callback: only copies the message, real work happens in loop()
void onMqtt(const char* topic, const char* raw) {
  static char payload[300]; uint8_t from = 0;
  int r = smq::open(topic, raw, payload, sizeof(payload), &from, !smq::isHeartbeat(topic));   // decrypt + check
  if (r != smq::OK) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 2000) { lastWarn = millis(); logEvT('p', "security: rejected %s (%s)", topic, smq::reason(r)); }
    return;
  }
  if (from == smq::ID_GATEWAY) return;   // our own message coming back from the broker
  if (!strcmp(topic, "awv/hb")) { robot.hbAt = millis(); return; }
  if (!strcmp(topic, "kitchen/hb")) { kitchenHbAt = millis(); return; }
  if (!strcmp(topic, "gw/hb") || !strcmp(topic, "gw/time") || !strncmp(topic, "order/state", 11) || !strcmp(topic, "order/ack") ||
      !strcmp(topic, "menu/list") || !strcmp(topic, "menu/parts") || !strcmp(topic, "orders/new") || !strcmp(topic, "order/problem") || (!strncmp(topic, "awv/", 4) && strcmp(topic, "awv/status"))) return;   // our own messages
  Serial.printf("MQTT %s -> %s\n", topic, payload);
  uint8_t next = (inHead + 1) % 12; if (next == inTail) { Serial.println("! inbox full"); return; }
  strncpy(inbox[inHead].topic, topic, sizeof(inbox[0].topic) - 1); inbox[inHead].topic[sizeof(inbox[0].topic) - 1] = 0;
  strncpy(inbox[inHead].payload, payload, sizeof(inbox[0].payload) - 1); inbox[inHead].payload[sizeof(inbox[0].payload) - 1] = 0;
  inHead = next;
}

// ---------------------------- fake robot (test page) ----------------------------------
void fakeAction(const String& a) {
  GOrder* o = findOrd(robot.task ? robot.task : robot.order);
  int id = o ? o->id : 0, t = o ? o->table : 0, n = o ? totalPieces(*o) : 0;
  int items = robot.items < 0 ? 0 : robot.items;
  String st = "IDLE";
  if (a == "coming") st = "COMING";
  else if (a == "kitchen") { st = "AT_KITCHEN"; items = 0; }
  else if (a == "item") { st = "AT_KITCHEN"; items++; }
  else if (a == "leave") st = "LEAVING";
  else if (a == "table") st = "AT_TABLE";
  else if (a == "taken") { st = "AT_TABLE"; items = 0; }
  else if (a == "return") st = "RETURNING";
  String p = "{\"state\":\"" + st + "\",\"order\":" + id + ",\"table\":" + t + ",\"items\":" + items + ",\"expected\":" + n + "}";
  if (a == "table") p = "{\"state\":\"AT_TABLE\",\"order\":" + String(id) + ",\"table\":" + t + ",\"items\":" + n + "}";
  pub("awv/status", p);   // the kitchen screen sees it
  handleIn("awv/status", p.c_str());   // and the gateway acts on it
}

void sendJson(const String& s) { web.sendHeader("Cache-Control", "no-store"); web.send(200, "application/json; charset=utf-8", s); }
void logReq() { Serial.printf("WEB %s\n", web.uri().c_str()); }
void sendGz(const uint8_t* data, size_t len) {
  web.sendHeader("Content-Encoding", "gzip");
  web.sendHeader("Cache-Control", "no-store");
  web.send_P(200, "text/html; charset=utf-8", (const char*)data, len);
}
void servePage() { logReq(); sendGz(PAGE_GZ, sizeof(PAGE_GZ)); }
void serveImg() {   // /img/3.jpg  (phones keep it for a week)
  String u = web.uri(); int n = u.substring(5).toInt();
  if (n < 0 || n >= IMG_COUNT || n >= N_MENU || !u.endsWith(".jpg")) { web.send(404, "text/plain", "no photo"); return; }
  web.sendHeader("Cache-Control", "max-age=604800");
  web.send_P(200, "image/jpeg", (const char*)IMG_DATA[n], IMG_LEN[n]);
}
int argT() { int t = web.arg("t").toInt(); return (t >= 1 && t <= N_TABLES) ? t : 0; }

void apiMenu() {
  logReq();
  String s = "{\"items\":[";
  for (int i = 0; i < N_MENU; i++) {
    if (i) s += ',';
    s += "{\"i\":" + String(i) + ",\"n\":\"" + jsonEsc(MENU[i].name) + "\",\"d\":\"" + jsonEsc(MENU[i].desc) + "\",\"e\":\"" + MENU[i].emoji +
         "\",\"c\":\"" + MENU[i].cat + "\",\"out\":" + (soldOut[i] ? "1" : "0") + "}";
  }
  sendJson(s + "]}");
}
void apiOrder() {
  logReq();
  int t = argT(); if (!t) { sendJson("{\"err\":\"Unknown table\"}"); return; }
  String key = web.arg("k");
  if (key.length()) for (int i = 0; i < 8; i++) if (orderKeyId[i] && key == orderKeys[i]) { sendJson("{\"id\":" + String(orderKeyId[i]) + "}"); return; }   // retry of the same order
  String items = web.arg("items"), note = web.arg("note");
  GOrder tmp; memset(&tmp, 0, sizeof(tmp));
  int start = 0;
  while (start < (int)items.length() && tmp.nItems < 8) {   // "Bao Combo:1,Ice Cream:2"
    int c = items.indexOf(',', start); if (c < 0) c = items.length();
    String tok = items.substring(start, c); start = c + 1;
    int colon = tok.indexOf(':'); String nm = colon < 0 ? tok : tok.substring(0, colon);
    int q = colon < 0 ? 1 : tok.substring(colon + 1).toInt(); q = constrain(q, 1, 9);
    int mi = menuIndex(nm.c_str());
    if (mi < 0) continue;
    if (soldOut[mi]) { sendJson("{\"err\":\"Sorry, " + nm + " just sold out\",\"menu\":1}"); return; }
    tmp.items[tmp.nItems].mi = mi; tmp.items[tmp.nItems].qty = q; tmp.nItems++;
  }
  if (!tmp.nItems) { sendJson("{\"err\":\"Your order is empty\"}"); return; }
  GOrder* o = newSlot(); if (!o) { sendJson("{\"err\":\"The kitchen is full, please wait a moment\"}"); return; }
  note.replace("\"", " "); note.replace("\\", " "); note.replace(",", " ");
  tmp.id = nextId++; tmp.table = t; tmp.st = G_PLACED; tmp.tPlaced = millis();
  strncpy(tmp.note, note.c_str(), sizeof(tmp.note) - 1);
  *o = tmp; dirty = true;
  if (key.length()) { strncpy(orderKeys[orderKeyPos], key.c_str(), 11); orderKeys[orderKeyPos][11] = 0; orderKeyId[orderKeyPos] = o->id; orderKeyPos = (orderKeyPos + 1) % 8; }
  String p = "{\"id\":" + String(o->id) + ",\"table\":" + t + ",\"items\":\"" + itemsCanon(*o) + "\",\"note\":\"" + o->note + "\"}";
  pub("orders/new", p);
  logEvT('o', "#%d new order T%d (%d pieces)", o->id, t, totalPieces(*o));
  sendJson("{\"id\":" + String(o->id) + "}");
}
void apiStatus() {
  GOrder* o = findOrd(web.arg("id").toInt());
  if (!o || o->table != argT()) { sendJson("{\"err\":\"not found\"}"); return; }   // table lock
  sendJson(String("{\"st\":\"") + GNAME[o->st] + "\",\"items\":\"" + itemsNice(*o) + "\",\"note\":\"" + jsonEsc(o->note) + "\"}");
}
void apiConfirm() {
  GOrder* o = findOrd(web.arg("id").toInt()); String r = web.arg("r");
  if (!o || o->table != argT()) { sendJson("{\"ok\":0,\"msg\":\"This order belongs to another table\"}"); return; }   // table lock
  if (r == "OK" && o->st == G_DELIVERED) { sendJson("{\"ok\":1}"); return; }   // repeated tap / retry
  if (r != "OK" && o->st == G_PROBLEM) { sendJson("{\"ok\":1}"); return; }
  if (o->st != G_ARRIVED && o->st != G_DELIVERING) { sendJson("{\"ok\":0,\"msg\":\"The robot hasn't arrived yet\"}"); return; }
  if (r == "OK") {
    bool robotHere = !strcmp(robot.st, "AT_TABLE") && robot.order == o->id;
    if (robotHere && robot.items > 0) { sendJson("{\"ok\":0,\"msg\":\"Please take your food from the robot first\"}"); return; }   // MH-02
    setState(*o, G_DELIVERED);
    pub("awv/done", "{\"order\":" + String(o->id) + "}");
    if (robot.task == o->id) robot.task = 0;
    saveNow(); sendJson("{\"ok\":1}");
    return;
  }
  uint8_t pc = r == "WRONG" ? 1 : r == "MISSING" ? 2 : r == "NOT_HERE" ? 3 : 0;
  if (!pc) { sendJson("{\"ok\":0,\"msg\":\"Unknown reason\"}"); return; }
  int still = !strcmp(robot.st, "AT_TABLE") && robot.order == o->id && robot.items >= 0 ? (robot.items > 0 ? 1 : 0) : -1;
  o->prob = pc;
  setState(*o, G_PROBLEM, false);
  pub("awv/cmd", "HOLD");   // robot stops and waits for the kitchen
  pub("order/problem", "{\"id\":" + String(o->id) + ",\"table\":" + o->table + ",\"reason\":\"" + r + "\",\"still\":" + still + "}");
  logEvT('p', "#%d customer reported: %s", o->id, r.c_str());
  saveNow(); sendJson("{\"ok\":1}");
}
void apiTime() {
  int m = web.arg("m").toInt();
  if (m >= 0 && m < 1440 && web.hasArg("m")) { clockBase = m; clockAt = millis(); }
  uint32_t e = strtoul(web.arg("e").c_str(), nullptr, 10); if (e > 1700000000UL) setClock(e);
  sendJson("{\"ok\":1}");
}

void serveOp() { logReq(); sendGz(OP_GZ, sizeof(OP_GZ)); }
void apiOp() {   // polled every 2 s by the dashboard
  uint32_t e = strtoul(web.arg("now").c_str(), nullptr, 10); if (e > 1700000000UL) setClock(e);
  uint32_t since = strtoul(web.arg("since").c_str(), nullptr, 10), now = millis();
  String s; s.reserve(3000);
  s = "{\"tgt\":" + String(ON_TIME_MIN) + ",\"lv\":" + logVer;
  s += ",\"k\":{\"on\":" + String(kitchenOnline() ? 1 : 0) + ",\"age\":" + String(kitchenHbAt ? (long)(now - kitchenHbAt) : -1L) + "}";
  s += ",\"r\":{\"on\":" + String(robotOnline() ? 1 : 0) + ",\"fake\":" + (fakeRobot ? 1 : 0) + ",\"st\":\"" + robot.st + "\",\"o\":" + robot.order +
       ",\"t\":" + robot.table + ",\"it\":" + robot.items + ",\"bat\":" + robot.bat + ",\"age\":" + String(robot.hbAt ? (long)(now - robot.hbAt) : -1L) + "}";
  s += ",\"menu\":[";
  for (int i = 0; i < N_MENU; i++) { if (i) s += ','; s += "[\"" + jsonEsc(MENU[i].name) + "\",\"" + MENU[i].emoji + "\"," + (soldOut[i] ? "1" : "0") + "]"; }
  s += "],\"open\":[";
  bool first = true;
  for (int i = 0; i < MAXG; i++) {
    GOrder& o = ords[i]; if (!o.id || o.st == G_DELIVERED) continue;
    if (!first) s += ','; first = false;
    s += "[" + String(o.id) + "," + o.table + ",\"" + GNAME[o.st] + "\",\"" + qtyDigits(o) + "\"," + String((long)(now - o.tPlaced)) + "," +
         String(o.tStart ? (long)(now - o.tStart) : -1L) + "," + String(o.tReady ? (long)(now - o.tReady) : -1L) + "," + o.prob + "]";
  }
  s += "],\"ev\":[";
  first = true;
  for (int k = 0; k < MAXEV; k++) {   // oldest first
    OpEv& v = evs[(evPos + k) % MAXEV]; if (!v.seq || v.seq <= since) continue;
    if (!first) s += ','; first = false;
    s += "[" + String(v.seq) + "," + String((long)(now - v.ms)) + ",\"" + v.type + "\",\"" + jsonEsc(v.txt) + "\"]";
  }
  sendJson(s + "]}");
}
void apiOpLog() {   // the delivered-order log, oldest first
  String s; s.reserve(logN * 50 + 20); s = "{\"log\":[";
  for (int k = 0; k < logN; k++) {
    LogRec& r = olog[(logPos + MAXLOG - logN + k) % MAXLOG];
    uint32_t at = (r.flags & 1) ? 0 : r.at;
    String q; for (int m = 0; m < N_MENU; m++) q += (char)('0' + min(9, (r.q[m / 2] >> (4 * (m & 1))) & 15));
    if (k) s += ',';
    s += "[" + String(at) + "," + r.id + "," + r.table + "," + r.prob + "," + r.w + "," + r.c + "," + r.r + "," + r.d + ",\"" + q + "\"]";
  }
  sendJson(s + "]}");
}
void apiOpCmd() {
  String c = web.arg("c");
  if (c != "HOLD" && c != "RETURN" && c != "STOP" && c != "RESUME") { sendJson("{\"ok\":0}"); return; }
  pub("awv/cmd", c); logEvT('r', "operator sent %s to the robot", c.c_str());
  if (c == "RETURN") robot.task = 0;
  sendJson("{\"ok\":1}");
}
void apiOpClear() {   // remove a stuck order everywhere
  GOrder* o = findOrd(web.arg("id").toInt()); if (!o) { sendJson("{\"ok\":0}"); return; }
  int id = o->id;
  if (robot.task == id) { pub("awv/cmd", "RETURN"); robot.task = 0; }
  pub("order/state", "{\"id\":" + String(id) + ",\"state\":\"DELIVERED\",\"table\":" + o->table + "}");   // kitchen drops it
  memset(o, 0, sizeof(GOrder)); dirty = true;
  logEv("#%d cleared by the operator", id);
  sendJson("{\"ok\":1}");
}
void apiOpSold() {
  int i = web.arg("i").toInt(); if (i < 0 || i >= N_MENU) { sendJson("{\"ok\":0}"); return; }
  soldOut[i] = web.arg("out").toInt() != 0; dirty = true;
  publishMenu();   // kitchen screen + phones see it
  logEv("%s %s (operator)", MENU[i].name, soldOut[i] ? "sold out" : "available");
  sendJson("{\"ok\":1}");
}
void apiOpReset() {
  memset(olog, 0, sizeof(olog)); logN = logPos = 0; logVer++; saveLog();
  logEv("statistics reset by the operator");
  sendJson("{\"ok\":1}");
}

void pageHome() {
  String s = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
             "<style>body{font-family:system-ui;background:#fff6fa;text-align:center;padding:40px 16px;color:#3a1c2c}"
             "a{display:block;max-width:300px;margin:14px auto;padding:18px;border-radius:14px;background:#ec407a;color:#fff;font-size:20px;font-weight:700;text-decoration:none}"
             "a.op{background:#fff;color:#c2185b;border:2px solid #ec407a;font-size:16px}</style>"
             "<title>Byte &amp; Bite</title><h2>🍽 Welcome to Byte &amp; Bite!</h2><p>Which table are you at?</p>";
  for (int t = 1; t <= N_TABLES; t++) s += "<a href='/t/" + String(t) + "'>Table " + t + "</a>";
  s += "<a class=op href='/op'>Operator dashboard</a>";
  web.send(200, "text/html; charset=utf-8", s);
}
void pageTest() {
  String s = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><meta http-equiv=refresh content=3>"
             "<style>body{font-family:system-ui;padding:12px;max-width:640px;margin:auto}a.b{display:inline-block;margin:3px;padding:8px 12px;border-radius:9px;background:#5c6bc0;color:#fff;text-decoration:none}"
             "td,th{padding:4px 8px;border-bottom:1px solid #ddd;text-align:left}</style><h2>Gateway test page</h2>";
  s += "<p>Robot: <b>" + String(robotOnline() ? "online" : fakeRobot ? "FAKE" : "offline") + "</b> · state " + robot.st +
       " · task #" + robot.task + " · items " + robot.items + " · Kitchen: <b>" + (kitchenOnline() ? "online" : "offline") + "</b> · Rejected (security): <b>" + String((unsigned long)smq::S.rejected) + "</b></p>";
  s += String("<p><a class=b href='/fake?a=") + (fakeRobot ? "off'>Fake robot OFF" : "on'>Fake robot ON") + "</a></p>";
  if (fakeRobot) {
    const char* acts[][2] = {{"coming", "1 Coming"}, {"kitchen", "2 At kitchen"}, {"item", "3 +1 item"}, {"leave", "4 Leave"},
                             {"table", "5 At table"}, {"taken", "6 Food taken"}, {"return", "7 Return"}, {"idle", "8 Idle"}};
    s += "<p>";
    for (auto& a : acts) s += String("<a class=b href='/fake?a=") + a[0] + "'>" + a[1] + "</a>";
    s += "</p>";
  }
  s += "<table><tr><th>#</th><th>Table</th><th>State</th><th>Items</th></tr>";
  for (int i = 0; i < MAXG; i++) if (ords[i].id && ords[i].st != G_DELIVERED)
    s += "<tr><td>" + String(ords[i].id) + "</td><td>T" + ords[i].table + "</td><td>" + GNAME[ords[i].st] + "</td><td>" + itemsNice(ords[i]) + "</td></tr>";
  s += "</table><p><a href='/log'>Event log</a> · <a href='/op'>Operator dashboard</a> · <a href='/t/1'>Table 1</a> · <a href='/t/2'>Table 2</a></p>";
  web.send(200, "text/html; charset=utf-8", s);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.printf("\nGateway v3 boot, reset reason %d (1 = power on, 4/5/6/7 = crash or watchdog)\n", (int)esp_reset_reason());
  prefs.begin("gw", false);
  loadSaved();

    // ---------------------------- stronger Wi-Fi access point ----------------------------
  WiFi.mode(WIFI_AP);

  // Keep the Gateway's existing IP address.
  IPAddress localIP(192, 168, 4, 1);
  IPAddress gatewayIP(192, 168, 4, 1);
  IPAddress subnetMask(255, 255, 255, 0);

  bool ipOK = WiFi.softAPConfig(localIP, gatewayIP, subnetMask);

  // Start the AP on the selected 2.4 GHz channel.
  bool apOK = WiFi.softAP(
    SSID,
    PASS,
    WIFI_CHANNEL,
    0,
    WIFI_MAX_CLIENTS
  );

  if (apOK) {
    // Increase Wi-Fi transmission power.
    bool powerOK = WiFi.setTxPower(WIFI_POWER_19_5dBm);

    // Disable Wi-Fi power saving for a more responsive connection.
    bool sleepOK = WiFi.setSleep(false);

    Serial.println("\n========== GATEWAY WI-FI ==========");
    Serial.printf("AP: %s\n", SSID);
    Serial.printf("IP: %s\n", WiFi.softAPIP().toString().c_str());
    Serial.printf("Channel: %d\n", WIFI_CHANNEL);
    Serial.printf("Maximum clients: %d\n", WIFI_MAX_CLIENTS);
    Serial.printf("IP configuration: %s\n", ipOK ? "OK" : "FAILED");
    Serial.printf("TX power setting: %s\n", powerOK ? "OK" : "FAILED");
    Serial.printf("Wi-Fi sleep disabled: %s\n", sleepOK ? "OK" : "FAILED");
    Serial.println("===================================");
  } else {
    Serial.println("ERROR: Gateway Wi-Fi AP failed to start!");
  }

  dns.start(53, "*", WiFi.softAPIP());

  web.on("/", pageHome);
  for (int t = 1; t <= N_TABLES; t++) web.on(("/t/" + String(t)).c_str(), servePage);
  for (int i = 0; i < N_MENU && i < IMG_COUNT; i++) web.on(("/img/" + String(i) + ".jpg").c_str(), serveImg);
  web.on("/api/menu", apiMenu);
  web.on("/api/order", apiOrder);
  web.on("/api/status", apiStatus);
  web.on("/api/confirm", apiConfirm);
  web.on("/api/time", apiTime);
  web.on("/op", serveOp);
  web.on("/api/op", apiOp);
  web.on("/api/op/log", apiOpLog);
  web.on("/api/op/cmd", apiOpCmd);
  web.on("/api/op/clear", apiOpClear);
  web.on("/api/op/sold", apiOpSold);
  web.on("/api/op/reset", apiOpReset);
  web.on("/test", pageTest);
  web.on("/hello", []() { logReq(); web.send(200, "text/plain", "Gateway web server OK"); });
  web.on("/generate_204", []() { web.send(204); });   // Android
  web.on("/gen_204", []() { web.send(204); });   // Android
  web.on("/hotspot-detect.html", []() { web.send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>"); });   // iPhone
  web.on("/library/test/success.html", []() { web.send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>"); });
  web.on("/connecttest.txt", []() { web.send(200, "text/plain", "Microsoft Connect Test"); });   // Windows laptop
  web.on("/ncsi.txt", []() { web.send(200, "text/plain", "Microsoft NCSI"); });
  web.on("/fake", []() {
    String a = web.arg("a");
    if (a == "on") fakeRobot = true; else if (a == "off") fakeRobot = false; else if (fakeRobot) fakeAction(a);
    web.sendHeader("Location", "/test"); web.send(303);
  });
  web.on("/status", []() {
    String s = "Rejected MQTT messages (security): " + String((unsigned long)smq::S.rejected) + "\nAWV link: " + String(robotOnline() ? "OK" : "LOST") + "\nRobot state: " + robot.st + "\nTask: #" + robot.task +
               "\nKitchen: " + (kitchenOnline() ? "online" : "offline") + "\n";
    web.send(200, "text/plain", s);
  });
  web.on("/log", []() {
    String s; for (int i = 0; i < lbCount; i++) { s += logBuf[(lbPos + 30 - lbCount + i) % 30]; s += '\n'; }
    web.send(200, "text/plain; charset=utf-8", s);
  });
  web.onNotFound([]() { web.sendHeader("Location", "/"); web.send(302); });
  web.begin();

  smq::begin(smq::ID_GATEWAY);   // key + message counters (before MQTT starts)
  mqtt.subscribe("#", onMqtt);
  mqtt.begin();
  logEv("gateway started");
}

void loop() {
  dns.processNextRequest();
  web.handleClient();
  mqtt.loop();
  while (inTail != inHead) { handleIn(inbox[inTail].topic, inbox[inTail].payload); inTail = (inTail + 1) % 12; }

  uint32_t now = millis();
  if (now - lastHb >= 500) {
    lastHb = now; pub("gw/hb", String(now));
    if (fakeRobot) { robot.hbAt = now; pub("awv/hb", "1"); }
  }
  if (now - lastDispatch >= 500) { lastDispatch = now; dispatch(); }
  robotWatchdog();
  if (clockBase >= 0 && now - lastTime >= 20000) {
    lastTime = now; int m = (clockBase + (now - clockAt) / 60000) % 1440;
    char b[6]; snprintf(b, sizeof(b), "%02d:%02d", m / 60, m % 60); pub("gw/time", b);
  }
  if (dirty && now - lastSave > 2000) saveNow();
}
