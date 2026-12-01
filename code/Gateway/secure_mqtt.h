// =====================================================================================
// secure_mqtt.h · Byte & Bite · encrypted + authenticated MQTT messages (AES-128-GCM)
// =====================================================================================
// Put an IDENTICAL copy of this file in the gateway, kitchen and AWV sketch folders.
//
// What it does to every MQTT message:
//   - ENCRYPTS the payload with AES-128-GCM and our secret key  -> confidentiality
//   - adds a 16-byte authentication TAG                          -> integrity + authenticity
//       (any changed bit, a wrong key, or a message moved to another topic -> rejected)
//   - adds the SENDER ID and a COUNTER that only goes up         -> replay protection
//       (a recorded old message sent again is rejected)
//   Plain-text messages are rejected too.
//
// Wire format (text, so it travels through PicoMQTT as a normal string):
//   "#" + base64( version(1) | sender(1) | counter(4) | ciphertext(n) | tag(16) )
//   AES-GCM nonce (12 bytes) = sender | 0 0 0 | counter (4) | 0 0 0 0  -> never repeats
//   Authenticated (not encrypted) extra data = version | sender | counter | topic
//
// Uses mbedTLS, which is built into the ESP32 Arduino core (hardware AES). No extra library.
//
// The KEY below must be the same on all devices. Change it before your demo
// (any 16 random bytes) and keep it out of public repositories.
// =====================================================================================
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "mbedtls/gcm.h"
#include "mbedtls/base64.h"

namespace smq {

// ---- shared secret key (16 bytes = 128 bits) ----
static const uint8_t KEY[16] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,   // put your own 16 random bytes here,
                                 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // the SAME on all 3 boards

enum Sender : uint8_t { ID_GATEWAY = 1, ID_KITCHEN = 2, ID_AWV = 3 };
enum Result : int8_t  { OK = 0, NOT_ENCRYPTED = -1, BAD_FORMAT = -2, BAD_TAG = -3, REPLAY = -4, TOO_LONG = -5, UNKNOWN_SENDER = -6 };
static const uint8_t VERSION = 1;
static const uint32_t BLOCK = 4096;        // counter values reserved in flash at a time

struct State {
  uint8_t me = 0;
  uint32_t txNext = 1, txLimit = 0;        // our send counter
  uint32_t rxLast[4] = {0, 0, 0, 0};       // highest counter accepted from each sender
  uint32_t rejected = 0;                   // how many bad messages so far
  bool ready = false;
  Preferences nv;
  mbedtls_gcm_context gcm;
};
static State S;

inline const char* reason(int r) {
  switch (r) {
    case NOT_ENCRYPTED: return "not encrypted";
    case BAD_FORMAT:    return "bad format";
    case BAD_TAG:       return "bad tag (forged, changed or wrong key)";
    case REPLAY:        return "replayed old message";
    case TOO_LONG:      return "too long";
    case UNKNOWN_SENDER:return "unknown sender";
    default:            return "ok";
  }
}

// Call once in setup(), before MQTT starts.  me = ID_GATEWAY / ID_KITCHEN / ID_AWV
inline void begin(uint8_t me) {
  S.me = me;
  S.nv.begin("smq", false);
  uint32_t base = S.nv.getUInt("tx", 0);   // never reuse a counter, even after a reset
  S.txNext = base + 1; S.txLimit = base + BLOCK;
  S.nv.putUInt("tx", S.txLimit);
  for (int i = 1; i < 4; i++) { char k[4] = {'r', 'x', (char)('0' + i), 0}; S.rxLast[i] = S.nv.getUInt(k, 0); }
  mbedtls_gcm_init(&S.gcm);
  mbedtls_gcm_setkey(&S.gcm, MBEDTLS_CIPHER_ID_AES, KEY, 128);
  S.ready = true;
}

inline void makeNonce(uint8_t sender, uint32_t ctr, uint8_t iv[12]) {
  memset(iv, 0, 12); iv[0] = sender;
  iv[4] = ctr >> 24; iv[5] = ctr >> 16; iv[6] = ctr >> 8; iv[7] = ctr;
}
// extra data that is checked but not hidden: header + topic (so a message can't be moved to another topic)
inline size_t makeAad(const uint8_t hdr[6], const char* topic, uint8_t* aad, size_t cap) {
  size_t tl = strlen(topic); if (tl > cap - 6) tl = cap - 6;
  memcpy(aad, hdr, 6); memcpy(aad + 6, topic, tl); return 6 + tl;
}

// Encrypt: plain text -> "#base64..." in out. Returns false if it doesn't fit.
inline bool seal(const char* topic, const char* plain, char* out, size_t outCap) {
  if (!S.ready) return false;
  size_t n = strlen(plain);
  uint8_t buf[6 + 400 + 16];
  if (n > 400) return false;
  uint32_t ctr = S.txNext++;
  if (S.txNext > S.txLimit) { S.txLimit += BLOCK; S.nv.putUInt("tx", S.txLimit); }   // reserve the next block
  uint8_t* hdr = buf; hdr[0] = VERSION; hdr[1] = S.me; hdr[2] = ctr >> 24; hdr[3] = ctr >> 16; hdr[4] = ctr >> 8; hdr[5] = ctr;
  uint8_t iv[12]; makeNonce(S.me, ctr, iv);
  uint8_t aad[6 + 32]; size_t al = makeAad(hdr, topic, aad, sizeof(aad));
  if (mbedtls_gcm_crypt_and_tag(&S.gcm, MBEDTLS_GCM_ENCRYPT, n, iv, 12, aad, al,
                                (const uint8_t*)plain, buf + 6, 16, buf + 6 + n) != 0) return false;
  size_t olen = 0;
  if (outCap < 2) return false;
  out[0] = '#';
  if (mbedtls_base64_encode((uint8_t*)out + 1, outCap - 2, &olen, buf, 6 + n + 16) != 0) return false;
  out[1 + olen] = 0;
  return true;
}

// Decrypt + check. Returns OK (and the plain text in out, sender in *from) or a negative Result.
// remember = true -> the accepted counter is also saved in flash (use it for important messages,
// not for heartbeats), so even after a reset an old message can't be replayed.
inline int open(const char* topic, const char* msg, char* out, size_t outCap, uint8_t* from, bool remember) {
  if (!S.ready) return BAD_FORMAT;
  if (msg[0] != '#') { S.rejected++; return NOT_ENCRYPTED; }
  uint8_t buf[6 + 400 + 16]; size_t blen = 0;
  if (mbedtls_base64_decode(buf, sizeof(buf), &blen, (const uint8_t*)msg + 1, strlen(msg + 1)) != 0 || blen < 6 + 16 || buf[0] != VERSION) { S.rejected++; return BAD_FORMAT; }
  uint8_t sender = buf[1];
  if (sender < 1 || sender > 3) { S.rejected++; return UNKNOWN_SENDER; }
  uint32_t ctr = ((uint32_t)buf[2] << 24) | ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 8) | buf[5];
  size_t n = blen - 6 - 16;
  if (n + 1 > outCap) { S.rejected++; return TOO_LONG; }
  uint8_t iv[12]; makeNonce(sender, ctr, iv);
  uint8_t aad[6 + 32]; size_t al = makeAad(buf, topic, aad, sizeof(aad));
  if (mbedtls_gcm_auth_decrypt(&S.gcm, n, iv, 12, aad, al, buf + 6 + n, 16, buf + 6, (uint8_t*)out) != 0) { S.rejected++; return BAD_TAG; }
  if (sender != S.me) {                    // our own messages echoed back by the broker are not counted
    if (ctr <= S.rxLast[sender]) { S.rejected++; return REPLAY; }
    S.rxLast[sender] = ctr;
    if (remember) { char k[4] = {'r', 'x', (char)('0' + sender), 0}; S.nv.putUInt(k, ctr); }
  }
  out[n] = 0;
  if (from) *from = sender;
  return OK;
}

inline bool isHeartbeat(const char* topic) { size_t l = strlen(topic); return l >= 3 && !strcmp(topic + l - 3, "/hb"); }

}  // namespace smq
