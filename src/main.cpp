#include <Arduino.h>
#if defined(ESP8266)
#include <Esp.h>
#endif
#include <cmath>
#include <cstring>
#include <EEPROM.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WiFiClient.h>
#include <user_interface.h>

#include "tcs3200.h"

#ifndef POND_MONITOR_SENSOR_TEST_AP
#define POND_MONITOR_SENSOR_TEST_AP 0
#endif
/** 1 = after 30s sampling, GET latest row + POST ammonia. 0 = Wi-Fi + UI + sampling only (no server). */
#ifndef POND_MONITOR_POST_AMMONIA
#define POND_MONITOR_POST_AMMONIA 1
#endif
/** 1 = no 10s wait / 30s boot sampling (avoids WDT); /api/sensor uses readSampleFast like SoftAP. */
#ifndef POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
#define POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC 0
#endif
/** Valid zone-match samples to collect; the last sample becomes the latched reading (POST to PHP). platformio: -DPOND_LATCH_SAMPLE_COUNT=… */
#ifndef POND_LATCH_SAMPLE_COUNT
#define POND_LATCH_SAMPLE_COUNT 600
#endif
#if POND_LATCH_SAMPLE_COUNT < 1 || POND_LATCH_SAMPLE_COUNT > 2000
#error POND_LATCH_SAMPLE_COUNT must be between 1 and 2000
#endif

#if POND_MONITOR_SENSOR_TEST_AP
#include <DNSServer.h>
static DNSServer s_apDns;
#endif

#if !POND_MONITOR_SENSOR_TEST_AP
#include "backend_config.h"
#include "wifi_secrets.h"

static int s_lastStaDiscReason = -1;

static void wifiResetLastDiscReason() { s_lastStaDiscReason = -1; }

/**
 * Raw `wifi_station_get_connect_status()` — not the same as Arduino `WiFi.status()`.
 * Arduino maps STATION_CONNECTING to WL_DISCONNECTED, so status=7 often means "still handshaking".
 */
static const char* wifiSdkStaStatusStr(station_status_t st) {
  switch (st) {
    case STATION_IDLE:
      return "IDLE";
    case STATION_CONNECTING:
      return "CONNECTING";
    case STATION_WRONG_PASSWORD:
      return "WRONG_PASSWORD";
    case STATION_NO_AP_FOUND:
      return "NO_AP_FOUND";
    case STATION_CONNECT_FAIL:
      return "CONNECT_FAIL";
    case STATION_GOT_IP:
      return "GOT_IP";
    default:
      return "UNKNOWN";
  }
}

static const char* wifiSdkConnectingHint(station_status_t st) {
  if (st == STATION_CONNECTING)
    return " (Arduino shows disconnected for CONNECTING — often stuck WPA2: PMF/WPA3/cipher)";
  return "";
}

/** Last SDK WiFi disconnect reason (from STAMODE_DISCONNECTED); -1 if none since reset. */
static const char* wifiDiscReasonHint(int r) {
  if (r < 0) return "no disconnect event yet";
  switch (r) {
    case WIFI_DISCONNECT_REASON_4WAY_HANDSHAKE_TIMEOUT:
      return "4-way handshake timeout — usually wrong Wi-Fi password, or AP is WPA3-only / not WPA2-PSK";
    case WIFI_DISCONNECT_REASON_MIC_FAILURE:
      return "MIC / group key — try exact password; check for WPA3-only or PMF=Required on AP";
    case WIFI_DISCONNECT_REASON_CIPHER_SUITE_REJECTED:
    case WIFI_DISCONNECT_REASON_PAIRWISE_CIPHER_INVALID:
    case WIFI_DISCONNECT_REASON_GROUP_CIPHER_INVALID:
      return "cipher rejected — set AP to WPA2-AES (CCMP), PMF/802.11w Off or Optional, not WPA3-only";
    case WIFI_DISCONNECT_REASON_AUTH_FAIL:
      return "auth fail — password or WPA mode mismatch";
    case WIFI_DISCONNECT_REASON_ASSOC_FAIL:
      return "association fail — MAC filter, airtime, or AP rejecting this radio";
    case WIFI_DISCONNECT_REASON_NO_AP_FOUND:
      return "no AP / scan miss on join";
    case WIFI_DISCONNECT_REASON_BEACON_TIMEOUT:
      return "beacon lost / out of range";
    case WIFI_DISCONNECT_REASON_HANDSHAKE_TIMEOUT:
      return "handshake timeout — crowded channel or AP timeout";
    default:
      return "see WiFiDisconnectReason in ESP8266WiFiType.h";
  }
}

/** After BSSID-locked attempts, clear bssid_set so loop() reconnect is not stuck on one MAC. */
static void wifiClearBssidAndRebegin() {
  wifiResetLastDiscReason();
  WiFi.disconnect(false, true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setPhyMode(WIFI_PHY_MODE_11N);
  WiFi.begin(WIFI_SSID, WIFI_PASS, 0, static_cast<const uint8_t*>(nullptr), true);
}
#endif

// Seachem Ammonia Alert: ~0.5 in (13 mm), parallel to sensor.
// NodeMCU-style labels → GPIO: OUT=D5, S0=D1, S1=D2, S2=D6, S3=D7
constexpr uint8_t PIN_OUT = 14;   // D5
constexpr uint8_t PIN_S0 = 5;     // D1
constexpr uint8_t PIN_S1 = 4;     // D2
constexpr uint8_t PIN_S2 = 12;    // D6
constexpr uint8_t PIN_S3 = 13;    // D7

// Black/white + four Ammonia Alert zone references (raw Hz per channel).
constexpr uint32_t kCalMagic = 0x434C4233;  // CLB3
constexpr int kEepromSize = 256;
constexpr uint32_t kMinClearSpan = 30;

struct CalStore {
  uint32_t magic;
  uint8_t black_done;
  uint8_t white_done;
  uint8_t zone_flags;
  uint8_t pad0;
  uint32_t black_r;
  uint32_t black_g;
  uint32_t black_b;
  uint32_t black_c;
  uint32_t white_r;
  uint32_t white_g;
  uint32_t white_b;
  uint32_t white_c;
  uint32_t z_r[4];
  uint32_t z_g[4];
  uint32_t z_b[4];
  uint32_t z_c[4];
};

struct Sample {
  uint32_t r;
  uint32_t g;
  uint32_t b;
  uint32_t clear_hz;
};

TCS3200 sensor(PIN_S0, PIN_S1, PIN_S2, PIN_S3, PIN_OUT);
ESP8266WebServer server(80);

// Non-blocking TCS3200 interrupt counter for boot ammonia sampling.
volatile uint32_t g_tcsRiseCount = 0;
static bool g_tcsCounterAttached = false;
static unsigned long g_tcsCounterStartMs = 0;

void ICACHE_RAM_ATTR tcsOutRiseISR() { g_tcsRiseCount++; }

static void tcsSetFilterByIndex(uint8_t idx) {
  switch (idx) {
    case 0: digitalWrite(PIN_S2, LOW);  digitalWrite(PIN_S3, LOW);  break; // RED
    case 1: digitalWrite(PIN_S2, HIGH); digitalWrite(PIN_S3, HIGH); break; // GREEN
    case 2: digitalWrite(PIN_S2, LOW);  digitalWrite(PIN_S3, HIGH); break; // BLUE
    case 3:
    default: digitalWrite(PIN_S2, HIGH); digitalWrite(PIN_S3, LOW); break; // CLEAR
  }
}

static void tcsCounterStart(uint8_t idx) {
  tcsSetFilterByIndex(idx);
  delay(3);
  yield();
  noInterrupts(); g_tcsRiseCount = 0; interrupts();
  g_tcsCounterStartMs = millis();
  if (!g_tcsCounterAttached) {
    attachInterrupt(digitalPinToInterrupt(PIN_OUT), tcsOutRiseISR, RISING);
    g_tcsCounterAttached = true;
  }
}

static uint32_t tcsCounterFinishHz() {
  unsigned long elapsed = millis() - g_tcsCounterStartMs;
  if (elapsed < 1) elapsed = 1;
  noInterrupts(); const uint32_t edges = g_tcsRiseCount; g_tcsRiseCount = 0; interrupts();
  return (edges * 1000UL) / elapsed;
}

static void tcsCounterStop() {
  if (g_tcsCounterAttached) {
    detachInterrupt(digitalPinToInterrupt(PIN_OUT));
    g_tcsCounterAttached = false;
  }
}

/** Let the web UI poll `/api/sensor` while long ammonia-sync work runs in `loop()`. */
static void pumpWebServer(uint8_t rounds) {
  for (uint8_t i = 0; i < rounds; ++i) {
    server.handleClient();
    yield();
  }
}

static CalStore g_cal{};

static bool calibrationValid() {
  if (g_cal.magic != kCalMagic || !g_cal.black_done || !g_cal.white_done) return false;
  if (g_cal.white_c <= g_cal.black_c + kMinClearSpan) return false;
  if (g_cal.white_r <= g_cal.black_r + 1) return false;
  if (g_cal.white_g <= g_cal.black_g + 1) return false;
  if (g_cal.white_b <= g_cal.black_b + 1) return false;
  return true;
}

static uint8_t zoneCount() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (g_cal.zone_flags & (1u << i)) n++;
  }
  return n;
}

static void loadCalibration() {
  EEPROM.begin(kEepromSize);
  EEPROM.get(0, g_cal);
  if (g_cal.magic != kCalMagic) {
    g_cal = CalStore{};
  }
}

static bool commitCal() {
  g_cal.magic = kCalMagic;
  EEPROM.put(0, g_cal);
  return EEPROM.commit();
}

#if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_POST_AMMONIA && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
static_assert(sizeof(CalStore) <= 120, "EEPROM: move kEepromPendingAmmoniaOffset if CalStore grows");
constexpr int      kEepromPendingAmmoniaOffset = 128;
constexpr uint32_t kPendingAmmoniaMagic = 0x4E4E4E4Eu;  // "NNN" marker for valid pending slot

struct PendingAmmoniaEeprom {
  uint32_t magic;
  uint32_t ammonia_bits;
  uint8_t  valid;
  uint8_t  reserved[3];
};

static void pendingAmmoniaSavePpmToFlash(float ppm) {
  PendingAmmoniaEeprom st{};
  st.magic = kPendingAmmoniaMagic;
  st.valid = 1;
  memcpy(&st.ammonia_bits, &ppm, sizeof(float));
  EEPROM.begin(kEepromSize);
  EEPROM.put(kEepromPendingAmmoniaOffset, st);
  EEPROM.commit();
  Serial.printf("[EEPROM] pending ammonia %.3f — saved for later upload\n", static_cast<double>(ppm));
}

static void pendingAmmoniaClearFlash() {
  PendingAmmoniaEeprom st{};
  EEPROM.begin(kEepromSize);
  EEPROM.put(kEepromPendingAmmoniaOffset, st);
  EEPROM.commit();
}

static bool pendingAmmoniaReadPpmFromFlash(float& out) {
  PendingAmmoniaEeprom st{};
  EEPROM.begin(kEepromSize);
  EEPROM.get(kEepromPendingAmmoniaOffset, st);
  if (st.magic != kPendingAmmoniaMagic || st.valid != 1) return false;
  float ppm = 0.0f;
  memcpy(&ppm, &st.ammonia_bits, sizeof(float));
  if (ppm < 0.0f || ppm > 10.0f) return false;
  out = ppm;
  return true;
}
#endif

static bool saveBlack(const Sample& s) {
  g_cal.black_r = s.r;
  g_cal.black_g = s.g;
  g_cal.black_b = s.b;
  g_cal.black_c = s.clear_hz;
  g_cal.black_done = 1;
  return commitCal();
}

static bool saveWhite(const Sample& s) {
  g_cal.white_r = s.r;
  g_cal.white_g = s.g;
  g_cal.white_b = s.b;
  g_cal.white_c = s.clear_hz;
  g_cal.white_done = 1;
  return commitCal();
}

static void clearCalibration() {
  g_cal = CalStore{};
  EEPROM.put(0, g_cal);
  EEPROM.commit();
}

static Sample readSample() {
  Sample s;
  s.r = sensor.readChannel(TCS3200::CH_RED);
  yield();
  s.g = sensor.readChannel(TCS3200::CH_GREEN);
  yield();
  s.b = sensor.readChannel(TCS3200::CH_BLUE);
  yield();
  s.clear_hz = sensor.readChannel(TCS3200::CH_CLEAR);
  return s;
}

/** Fast path for /api/sensor — shorter blocking so the Wi-Fi stack keeps running on ESP8266. */
static Sample readSampleFast() {
  Sample s;
  s.r = sensor.readChannelFast(TCS3200::CH_RED);
  yield();
  s.g = sensor.readChannelFast(TCS3200::CH_GREEN);
  yield();
  s.b = sensor.readChannelFast(TCS3200::CH_BLUE);
  yield();
  s.clear_hz = sensor.readChannelFast(TCS3200::CH_CLEAR);
  return s;
}

static uint32_t normPermille(uint32_t raw, uint32_t blk, uint32_t wht) {
  if (wht <= blk) return 0;
  const uint32_t span = wht - blk;
  if (raw <= blk) return 0;
  if (raw >= wht) return 1000;
  return ((raw - blk) * 1000UL) / span;
}

/** Squared distance in normalized ‰ space (R,G,B,C). Requires valid B/W calibration. */
static uint32_t dist2ToZone(uint32_t nr, uint32_t ng, uint32_t nb, uint32_t nc, uint8_t z) {
  const uint32_t zr = normPermille(g_cal.z_r[z], g_cal.black_r, g_cal.white_r);
  const uint32_t zg = normPermille(g_cal.z_g[z], g_cal.black_g, g_cal.white_g);
  const uint32_t zb = normPermille(g_cal.z_b[z], g_cal.black_b, g_cal.white_b);
  const uint32_t zc = normPermille(g_cal.z_c[z], g_cal.black_c, g_cal.white_c);
  const int32_t dr = (int32_t)nr - (int32_t)zr;
  const int32_t dg = (int32_t)ng - (int32_t)zg;
  const int32_t db = (int32_t)nb - (int32_t)zb;
  const int32_t dc = (int32_t)nc - (int32_t)zc;
  return (uint32_t)(dr * dr) + (uint32_t)(dg * dg) + (uint32_t)(db * db) + (uint32_t)(dc * dc);
}

// Seachem Ammonia Alert chart reference (ppm) for Z0–Z3 — keep UI labels in sync.
constexpr float kChartZonePpm[4] = {0.02f, 0.05f, 0.2f, 0.5f};
// Z0 bottom  SAFE  — bright yellow (&lt; kChartZonePpm[0] ppm)  design ref sRGB #ffed6e (255,237,110)
// Z1 left    ALERT — sage green (kChartZonePpm[1] ppm)  design ref sRGB #9fb89b (159,184,155)
// Z2 top     ALARM — light cyan   (kChartZonePpm[2] ppm)  design ref sRGB #87d2ea (135,210,234)
// Z3 right   TOXIC — deep blue   (kChartZonePpm[3] ppm)  design ref sRGB #4d5eaa (77,94,170)
static const char* zoneName(uint8_t z) {
  switch (z) {
    case 0:
      return "safe";
    case 1:
      return "alert";
    case 2:
      return "alarm";
    case 3:
      return "toxic";
    default:
      return "?";
  }
}

/** Nearest calibrated zone in normalized RGBC space; `bestZ` = -1 if none. */
static void evalZoneMatch(const Sample& s, int& bestZ, uint32_t& bestD2) {
  bestZ = -1;
  bestD2 = 0xFFFFFFFFUL;
  if (!calibrationValid() || zoneCount() == 0) return;
  const uint32_t rp = normPermille(s.r, g_cal.black_r, g_cal.white_r);
  const uint32_t gp = normPermille(s.g, g_cal.black_g, g_cal.white_g);
  const uint32_t bp = normPermille(s.b, g_cal.black_b, g_cal.white_b);
  const uint32_t cp = normPermille(s.clear_hz, g_cal.black_c, g_cal.white_c);
  for (uint8_t z = 0; z < 4; z++) {
    if (!(g_cal.zone_flags & (1u << z))) continue;
    const uint32_t d2 = dist2ToZone(rp, gp, bp, cp, z);
    if (d2 < bestD2) {
      bestD2 = d2;
      bestZ = static_cast<int>(z);
    }
  }
}

/** PPM sent to the server: chart anchors SAFE 0.02, ALERT 0.05, ALARM 0.2, TOXIC 0.5 ppm. */
static bool ammoniaPpmForBackend(int bestZ, float& outPpm) {
  if (bestZ < 0 || bestZ > 3) return false;
  outPpm = kChartZonePpm[bestZ];
  return true;
}

#if !POND_MONITOR_SENSOR_TEST_AP
enum : uint8_t {
  kDbSyncIdle = 0,
  kDbSyncFetch,
  kDbSyncSample,
  kDbSyncPost,
  kDbSyncOk,
  kDbSyncErr,
  kDbSyncWait,
};
static uint8_t  g_dbSyncPhase = kDbSyncIdle;
static uint16_t g_dbSyncSecsLeft = 0;
static char     g_dbSyncMsg[140] = "";
static char     g_dbSyncLastSuccess[140] = "";

static int      g_finalZone = -1;
static uint32_t g_finalDist2 = 0;
static float    g_finalAmmoniaPpm = -1.0f;
static int      g_latestRowId = -1;
static char     g_finalColorName[16] = "";

enum BootSyncState : uint8_t {
  kBootWaitWifi = 0,
  kBootWait10s,
  kBootSampling,
  kBootGetLatest,
  kBootPostAmmonia,
  kBootDone,
  kBootFailed
};

static BootSyncState g_bootSyncState = kBootWaitWifi;

static unsigned long g_bootWaitStartMs = 0;
static unsigned long g_sampleStartMs = 0;
static unsigned long g_lastSampleMs = 0;

static Sample g_lastColorSample{};
static bool g_lastColorSampleValid = false;
// Keep true so /api/sensor always returns cached data and never blocks on TCS3200.
static bool g_bootAmmoniaSyncActive = true;

// Ultra-light background channel sampler state.
static Sample g_workColorSample{};
static uint8_t g_sampleChannelIndex = 0;
static unsigned long g_lastChannelReadMs = 0;
static unsigned long g_bootSamplingLogAt = 0;

static const char* dbSyncPhaseJson(uint8_t p) {
  switch (p) {
    case kDbSyncFetch:
      return "fetching";
    case kDbSyncSample:
      return "sampling";
    case kDbSyncPost:
      return "posting";
    case kDbSyncOk:
      return "ok";
    case kDbSyncErr:
      return "error";
    case kDbSyncWait:
      return "waiting";
    default:
      return "idle";
  }
}

static void setDbSync(uint8_t phase, uint16_t secsLeft, const char* msg) {
  g_dbSyncPhase = phase;
  g_dbSyncSecsLeft = secsLeft;
  if (msg) {
    strncpy(g_dbSyncMsg, msg, sizeof(g_dbSyncMsg) - 1);
    g_dbSyncMsg[sizeof(g_dbSyncMsg) - 1] = '\0';
  } else {
    g_dbSyncMsg[0] = '\0';
  }
}

#if POND_MONITOR_POST_AMMONIA && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
static void postAmmoniaToBackendAfterLock();
#endif

#if POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
static bool      g_readingLocked = false;
static uint16_t  g_latchSampleCount = 0;
static int8_t    g_lastSampleZone = -1;
static Sample    g_lockedDisplaySample{};
#if POND_MONITOR_POST_AMMONIA
/** One POST to PHP per latch; cleared when user resumes so the next run can post once. */
static bool    g_stabilityAmmoniaPostDone = false;
/** Run ammonia POST next loop iteration so [LATCH] returns before blocking HTTP — avoids ESP8266 soft WDT. */
static volatile bool g_deferredAmmoniaPostAfterLatch = false;
#endif

static void readingUnlockStability() {
  g_readingLocked = false;
  g_latchSampleCount = 0;
  g_lastSampleZone = -1;
  g_finalZone = -1;
  g_finalDist2 = 0;
  g_finalAmmoniaPpm = -1.0f;
  g_finalColorName[0] = '\0';
  g_latestRowId = -1;
  g_dbSyncLastSuccess[0] = '\0';
#if POND_MONITOR_POST_AMMONIA
  g_stabilityAmmoniaPostDone = false;
  g_deferredAmmoniaPostAfterLatch = false;
#endif
  setDbSync(kDbSyncIdle, 0, "Live sensing on — sampling for database upload.");
}

/** Background refresh: after POND_LATCH_SAMPLE_COUNT valid zone classifications, latch the last one and POST ammonia. */
static void pondRefreshSensorCacheIfDue() {
  if (g_readingLocked) return;

  static unsigned long s_nextMs = 0;
  const unsigned long now = millis();
  if (s_nextMs != 0 && now < s_nextMs) return;
  s_nextMs = now + 450UL;

  g_lastColorSample = readSampleFast();
  g_lastColorSampleValid = true;
#if defined(ESP8266)
  ESP.wdtFeed();
#endif

  if (!calibrationValid() || zoneCount() < 1) {
    g_latchSampleCount = 0;
    g_lastSampleZone = -1;
    return;
  }

  int          z = -1;
  uint32_t     d2 = 0xFFFFFFFFUL;
  evalZoneMatch(g_lastColorSample, z, d2);
  if (z < 0) {
    return;
  }

  g_lastSampleZone = static_cast<int8_t>(z);
  g_latchSampleCount++;

  if (g_latchSampleCount < static_cast<uint16_t>(POND_LATCH_SAMPLE_COUNT)) return;

  g_readingLocked = true;
  g_lockedDisplaySample = g_lastColorSample;
  g_finalZone = z;
  g_finalDist2 = d2;
  {
    float ppmF = 0.0f;
    if (ammoniaPpmForBackend(z, ppmF)) g_finalAmmoniaPpm = ppmF;
  }
  strncpy(g_finalColorName, zoneName(static_cast<uint8_t>(z)), sizeof(g_finalColorName) - 1);
  g_finalColorName[sizeof(g_finalColorName) - 1] = '\0';
  Serial.printf(
      "[LATCH] final from sample #%u: Z%d (%s)\n",
      static_cast<unsigned>(POND_LATCH_SAMPLE_COUNT),
      z,
      g_finalColorName);
#if POND_MONITOR_POST_AMMONIA
  g_deferredAmmoniaPostAfterLatch = true;
#else
  setDbSync(kDbSyncOk, 0, "Final reading locked — sensing paused. Clear lock to resume.");
#endif
}

static void handleReadingUnlock() {
  readingUnlockStability();
  server.send(200, "application/json", "{\"ok\":true}");
}
#else
static void pondRefreshSensorCacheIfDue() {}
#endif
#endif

static String dominantName(uint32_t r, uint32_t g, uint32_t b, uint32_t clear) {
  if (clear < 5) return String(F("dark"));
  uint32_t maxv = r;
  String name = F("red");
  if (g > maxv) {
    maxv = g;
    name = F("green");
  }
  if (b > maxv) {
    maxv = b;
    name = F("blue");
  }
  if (maxv * 3 < clear) return String(F("neutral"));
  return name;
}

static const char kRootPage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Pond monitor</title>
<style>
  :root { font-family: system-ui, sans-serif; background:#0f1419; color:#e6edf3; }
  body { max-width:720px; margin:2rem auto; padding:0 1rem; }
  h1 { font-size:1.35rem; margin-bottom:0.5rem; }
  .card { background:#161b22; border:1px solid #30363d; border-radius:12px; padding:1rem 1.25rem; margin:1rem 0; }
  .swatch { width:100%; height:120px; border-radius:10px; border:1px solid #30363d; margin:0.75rem 0; }
  .row { display:grid; grid-template-columns:repeat(2,1fr); gap:0.5rem 1rem; font-size:0.95rem; }
  .k { color:#8b949e; }
  .err { color:#f85149; }
  .ok { color:#3fb950; }
  .btn { background:#21262d; border:1px solid #30363d; color:#e6edf3; border-radius:8px; padding:0.45rem 0.75rem; margin:0.25rem 0.35rem 0 0; cursor:pointer; font:inherit; font-size:0.85rem; }
  .btn:hover { background:#30363d; }
  footer { margin-top:2rem; font-size:0.8rem; color:#8b949e; }
  ol.steps { font-size:0.9rem; color:#c9d1d9; padding-left:1.2rem; }
  .zonegrid { display:flex; flex-wrap:wrap; gap:0.35rem; align-items:center; }
  .ammonia-wrap { margin:1rem 0; }
  .bigread { font-size:clamp(1.75rem, 5vw, 2.25rem); font-weight:700; text-align:center; padding:1.1rem 1rem; border-radius:14px; letter-spacing:0.12em; border:2px solid transparent; }
  .bigread.safe { background:#1a3d0f; color:#c9f5c3; border-color:#3d7a2e; }
  .bigread.alert { background:#2d3d28; color:#d4e8cf; border-color:#5a7a50; }
  .bigread.alarm { background:#0f3545; color:#b8ecfc; border-color:#2a8aad; }
  .bigread.toxic { background:#1a1540; color:#d4d0f5; border-color:#4d3d8a; }
  .bigread.unknown { background:#21262d; color:#8b949e; border-color:#30363d; letter-spacing:0.06em; }
  .db-sync-panel { margin-top:1rem;padding-top:0.85rem;border-top:1px solid #30363d;background:rgba(94,179,247,0.06);border-radius:10px;padding:0.85rem 1rem; }
  .db-sync-panel .k.title { color:#5eb3f7;font-weight:600;margin-bottom:0.5rem; }
  #dbSyncTimer { color:#f0a84e; min-height:1.4rem; }
  #dbSyncSuccess { background:rgba(63,185,80,0.12);padding:0.5rem 0.65rem;border-radius:8px;border:1px solid rgba(63,185,80,0.35); }
</style>
</head>
<body>
  <h1>Pond monitor</h1>
  REPLACE_NET_HINT
  <div class="ammonia-wrap">
    <div id="ammoniaRead" class="bigread unknown">—</div>
    <p id="ammoniaSub" class="k" style="text-align:center;margin:0.35rem 0 0;font-size:0.9rem"></p>
  </div>
  <p class="k" style="margin-top:0">Badge ~0.5 in (13 mm), parallel — same light for B/W and zone captures.</p>
  <p id="status">Loading…</p>
  <p id="calLine" class="k"></p>
  <p id="zoneLine" class="k"></p>
  <p>
    <button type="button" class="btn" id="btnBlack">1. BLACK</button>
    <button type="button" class="btn" id="btnWhite">2. WHITE</button>
    <button type="button" class="btn" id="btnReset">Clear all</button>
  </p>
  <div class="card">
    <div class="k" style="margin-bottom:0.5rem">3. Capture each quadrant when the center disk matches (reference chart)</div>
    <div class="zonegrid">
      <button type="button" class="btn" data-z="0">Z0 SAFE #ffed6e &lt;0.02</button>
      <button type="button" class="btn" data-z="1">Z1 ALERT #9fb89b 0.05</button>
      <button type="button" class="btn" data-z="2">Z2 ALARM #87d2ea 0.2</button>
      <button type="button" class="btn" data-z="3">Z3 TOXIC #4d5eaa 0.5</button>
    </div>
  </div>
  <p id="calMsg" class="k" style="min-height:1.25rem"></p>
  <div class="card">
    <div class="swatch" id="swatch" style="background:#222"></div>
    <div class="row">
      <div><span class="k">Nearest zone</span><br><strong id="nz">—</strong></div>
      <div><span class="k">dist²</span><br><strong id="d2">—</strong></div>
      <div><span class="k">Dominant</span><br><strong id="dom">—</strong></div>
      <div><span class="k">Clear (Hz)</span><br><strong id="c">—</strong></div>
      <div><span class="k">Red (Hz)</span><br><strong id="r">—</strong></div>
      <div><span class="k">Green (Hz)</span><br><strong id="g">—</strong></div>
      <div><span class="k">Blue (Hz)</span><br><strong id="b">—</strong></div>
      <div><span class="k">RGB raw est.</span><br><strong id="rgb">—</strong></div>
      <div><span class="k">‰ B/W</span><br><strong id="vs">—</strong></div>
    </div>
    <div id="pondDbSync" class="db-sync-panel">
      <div class="k title">Pond database — ammonia sync</div>
      <div id="dbSyncStatus" class="k" style="min-height:1.2rem">—</div>
      <div id="dbSyncTimer" style="font-size:1.35rem;font-weight:700;margin:0.4rem 0 0;letter-spacing:0.04em"></div>
      <div id="dbSyncHint" class="k" style="font-size:0.8rem;margin-top:0.35rem">If one-shot 30s boot sync is enabled in firmware, it runs after Wi-Fi; this build may use live chart match instead (see “Ammonia chart match” below).</div>
      <div id="dbSyncSuccess" class="ok" style="margin-top:0.5rem;font-size:0.92rem;min-height:1.2rem;display:none"></div>
      <p id="stabilityBlock" class="k" style="font-size:0.9rem;margin-top:0.5rem;min-height:1.2rem;white-space:pre-wrap">—</p>
      <button type="button" class="btn" id="btnUnlockFinal" style="display:none">Resume live sensing</button>
      <div id="finalReadingBox" class="card" style="margin-top:0.75rem;display:none">
  <div class="k" id="finalBoxTitle">Latched final (last of N samples)</div>
  <div style="font-size:1.15rem;font-weight:700;margin-top:0.35rem">
    <span id="finalColor">—</span> ·
    <span id="finalPpm">—</span> ppm (chart)
  </div>
  <div class="k" style="font-size:0.85rem;margin-top:0.25rem">
    DB row: <span id="finalRow">—</span> · dist²: <span id="finalDist">—</span>
  </div>
</div>
    </div>
  </div>
  <div class="card">
    <div class="k" style="margin-bottom:0.5rem">Notes</div>
    <ol class="steps">
      <li>Do BLACK and WHITE first (same LED + shroud as production).</li>
      <li>Capture Z0–Z3 when the center disk matches the ring: SAFE (yellow), ALERT (green), ALARM (cyan), TOXIC (dark blue).</li>
      <li>Nearest zone = smallest distance in normalized R,G,B,C space.</li>
    </ol>
    <p class="k" style="margin:0.5rem 0 0">CALIBRATION.txt</p>
  </div>
  <footer>Auto-refresh ~0.75s · ESP8266 + TCS3200</footer>
<script>
const elStatus = document.getElementById('status');
const finalBox = document.getElementById('finalReadingBox');
const finalColor = document.getElementById('finalColor');
const finalPpm = document.getElementById('finalPpm');
const finalRow = document.getElementById('finalRow');
const finalDist = document.getElementById('finalDist');
const stabilityBlock = document.getElementById('stabilityBlock');
const btnUnlockFinal = document.getElementById('btnUnlockFinal');
const ZL = ['SAFE','ALERT','ALARM','TOXIC'];
function updateStability(j) {
  if (j.stability_target == null || j.stability_target === undefined) {
    stabilityBlock.textContent = '';
    btnUnlockFinal.style.display = 'none';
    return;
  }
  if (j.reading_locked) {
    stabilityBlock.textContent = 'Sensing paused — final reading latched. Use button below to resume.';
    btnUnlockFinal.style.display = 'inline-block';
  } else {
    btnUnlockFinal.style.display = 'none';
    const t = j.stability_target | 0;
    const c = j.stability_count | 0;
    const z = (j.stability_zone != null && j.stability_zone >= 0) ? ZL[j.stability_zone] : '—';
    if (!j.calibrated || (j.zones_captured | 0) < 1) {
      stabilityBlock.textContent = 'Latch: need B/W and zones. Collecting ' + t + ' valid chart reads; last one is sent to the database.';
    } else {
      stabilityBlock.textContent = 'Samples ' + c + ' / ' + t + ' (nearest zone now: ' + z + ') — final reading = last sample, then POST to server.';
    }
  }
}
btnUnlockFinal.onclick = async () => {
  try {
    const r = await fetch('/api/reading/unlock', { method: 'POST' });
    if (!r.ok) { stabilityBlock.textContent = 'Could not clear lock (HTTP ' + r.status + ').'; return; }
    const j = await r.json();
    if (j.ok) await tick();
  } catch (e) { console.error(e); }
};
async function tick() {
  const el = elStatus;
  try {
    const res = await fetch('/api/sensor');
    if (!res.ok) throw new Error('HTTP ' + res.status);
    const j = await res.json();
    el.textContent = 'OK';
    el.className = '';
    const ar = document.getElementById('ammoniaRead');
    const asub = document.getElementById('ammoniaSub');
    ar.className = 'bigread';
    const rd = j.ammonia_reading || 'UNKNOWN';
    if (rd === 'SAFE') ar.classList.add('safe');
    else if (rd === 'ALERT') ar.classList.add('alert');
    else if (rd === 'ALARM') ar.classList.add('alarm');
    else if (rd === 'TOXIC') ar.classList.add('toxic');
    else ar.classList.add('unknown');
    ar.textContent = (rd === 'UNKNOWN') ? '—' : rd;
    if (rd === 'UNKNOWN') {
      if (!j.calibrated) asub.textContent = 'Do BLACK and WHITE calibration first.';
      else if ((j.zones_captured | 0) < 1) asub.textContent = 'Capture zone colors Z0–Z3 (chart match).';
      else asub.textContent = 'No zone match — adjust light, distance, or recalibrate zones.';
    } else {
      let ref = '';
      if (j.alert_zone_index === 0) ref = 'Chart ref: <0.02 ppm. ';
      else if (j.chart_ref_ppm != null) ref = 'Chart ref: ' + j.chart_ref_ppm + ' ppm. ';
      asub.textContent = ref + 'Nearest chart color (sensor estimate — verify with the physical card).';
    }
    document.getElementById('dom').textContent = j.dominant;
    document.getElementById('r').textContent = j.red_hz;
    document.getElementById('g').textContent = j.green_hz;
    document.getElementById('b').textContent = j.blue_hz;
    document.getElementById('c').textContent = j.clear_hz;
    document.getElementById('rgb').textContent = 'rgb(' + j.r8 + ',' + j.g8 + ',' + j.b8 + ')';
    if (j.calibrated) {
      document.getElementById('swatch').style.background = 'rgb(' + j.r8_cal + ',' + j.g8_cal + ',' + j.b8_cal + ')';
    } else {
      document.getElementById('swatch').style.background = 'rgb(' + j.r8 + ',' + j.g8 + ',' + j.b8 + ')';
    }
    const cal = document.getElementById('calLine');
    if (j.calibrated) {
      cal.textContent = 'B/W OK — R‰ ' + j.red_permille + '  G‰ ' + j.green_permille + '  B‰ ' + j.blue_permille + '  C‰ ' + j.clear_permille;
      cal.className = 'ok';
      document.getElementById('vs').textContent = 'R' + j.red_permille + ' G' + j.green_permille + ' B' + j.blue_permille + ' C' + j.clear_permille;
    } else {
      cal.textContent = 'Need BLACK then WHITE. Black=' + (j.black_saved ? 'yes' : 'no') + '  White=' + (j.white_saved ? 'yes' : 'no');
      cal.className = 'k';
      document.getElementById('vs').textContent = '—';
    }
    document.getElementById('zoneLine').textContent = 'Zones saved: ' + j.zones_captured + ' / 4';
    if (j.alert_zone_index >= 0) {
      document.getElementById('nz').textContent = j.alert_zone_name + ' (Z' + j.alert_zone_index + ')';
      document.getElementById('d2').textContent = j.alert_dist2;
    } else {
      document.getElementById('nz').textContent = j.zones_captured ? 'no match' : 'calibrate zones';
      document.getElementById('d2').textContent = '—';
    }
    const dbs = document.getElementById('dbSyncStatus');
    const dbt = document.getElementById('dbSyncTimer');
    const dbok = document.getElementById('dbSyncSuccess');
    const ph = j.db_sync_phase || 'off';
    const sec = j.db_sync_seconds_left | 0;
    const dmsg = j.db_sync_message || '';
    const lastOk = j.db_sync_last_success || '';
    dbt.textContent = '';
    if (ph === 'off') {
      dbs.textContent = 'Not configured (sensor AP / no backend).';
      dbs.className = 'k';
    } else if (ph === 'idle') {
      dbs.textContent = dmsg || 'Idle — ammonia sync runs once after power-on (reset to run again).';
      dbs.className = 'k';
    } else if (ph === 'waiting') {
      dbs.textContent = dmsg || 'Waiting before sampling…';
      dbs.className = 'k';
      if (sec > 0) dbt.textContent = sec + ' s';
    } else if (ph === 'fetching') {
      dbs.textContent = dmsg || 'Fetching latest pond row from server…';
      dbs.className = 'k';
    } else if (ph === 'sampling') {
      dbs.textContent = dmsg || 'Sampling badge color for ammonia…';
      dbs.className = 'k';
      if (sec > 0) dbt.textContent = sec + ' s';
    } else if (ph === 'posting') {
      dbs.textContent = dmsg || 'Posting ammonia to database…';
      dbs.className = 'k';
    } else if (ph === 'ok') {
      dbs.textContent = dmsg || 'Saved.';
      dbs.className = 'ok';
    } else if (ph === 'error') {
      dbs.textContent = dmsg || 'Sync error.';
      dbs.className = 'err';
    } else {
      dbs.textContent = dmsg || ph;
      dbs.className = 'k';
    }
    const hint = document.getElementById('dbSyncHint');
    if (ph === 'waiting' || ph === 'sampling' || ph === 'fetching' || ph === 'posting') {
      hint.style.display = '';
    } else {
      hint.style.display = 'none';
    }
    if (lastOk) {
      dbok.textContent = 'Last successful post: ' + lastOk;
      dbok.style.display = 'block';
    } else {
      dbok.textContent = '';
      dbok.style.display = 'none';
    }
    updateStability(j);
    if (j.final_zone != null && j.final_zone >= 0) {
      finalBox.style.display = 'block';
      finalColor.textContent = (j.final_zone_name || 'zone') + ' Z' + j.final_zone;
      finalPpm.textContent = Number(j.final_ammonia_ppm || 0).toFixed(2);
      finalRow.textContent = (j.latest_row_id != null && j.latest_row_id > 0) ? String(j.latest_row_id) : '—';
      finalDist.textContent = (typeof j.final_dist2 === 'number') ? j.final_dist2 : '—';
    } else {
      finalBox.style.display = 'none';
    }
  } catch (e) {
    el.textContent = 'Error: ' + e;
    el.className = 'err';
  }
}
async function postCal(url, okMsg) {
  const msg = document.getElementById('calMsg');
  msg.textContent = 'Saving…';
  try {
    const res = await fetch(url, { method: 'POST' });
    const j = await res.json();
    msg.textContent = j.ok ? okMsg : ('Error: ' + (j.error || res.status));
    msg.className = j.ok ? 'ok' : 'err';
    tick();
  } catch (e) {
    msg.textContent = String(e);
    msg.className = 'err';
  }
}
document.getElementById('btnBlack').onclick = () => postCal('/api/calibrate/black', 'Black captured.');
document.getElementById('btnWhite').onclick = () => postCal('/api/calibrate/white', 'White captured.');
document.getElementById('btnReset').onclick = async () => {
  const msg = document.getElementById('calMsg');
  msg.textContent = 'Clearing…';
  try {
    const res = await fetch('/api/calibrate/reset', { method: 'POST' });
    const j = await res.json();
    msg.textContent = j.ok ? 'Cleared.' : ('Error: ' + (j.error || res.status));
    msg.className = j.ok ? 'ok' : 'err';
    tick();
  } catch (e) {
    msg.textContent = String(e);
    msg.className = 'err';
  }
};
document.querySelectorAll('button[data-z]').forEach((btn) => {
  btn.onclick = () => postCal('/api/calibrate/zone/' + btn.getAttribute('data-z'), 'Zone ' + btn.getAttribute('data-z') + ' saved.');
});
tick();
setInterval(tick, 750);
</script>
</body>
</html>
)rawliteral";

/** Split kRootPage at the `REPLACE_NET_HINT` line — never build a multi‑kB String (heap exhaust on ESP8266). */
static bool findRootPageSplit(size_t& outHeadBytes, size_t& outTailStart) {
  static const char PAT[] = "  REPLACE_NET_HINT";
  const size_t       patN = sizeof(PAT) - 1;
  const size_t       plen = strlen_P(kRootPage);
  for (size_t i = 0; i + patN <= plen; ++i) {
    bool ok = true;
    for (size_t j = 0; j < patN; ++j) {
      if (pgm_read_byte(reinterpret_cast<const uint8_t*>(kRootPage) + i + j) != static_cast<uint8_t>(PAT[j])) {
        ok = false;
        break;
      }
    }
    if (!ok) continue;
    outHeadBytes = i;
    size_t t = i + patN;
    while (t < plen) {
      const uint8_t b = pgm_read_byte(reinterpret_cast<const uint8_t*>(kRootPage) + t);
      if (b != '\r' && b != '\n') break;
      ++t;
    }
    outTailStart = t;
    return true;
  }
  return false;
}

static void handleRoot() {
  size_t headN = 0;
  size_t tailStart = 0;
  if (!findRootPageSplit(headN, tailStart)) {
    server.send(500, "text/plain", "page template error");
    return;
  }
  const size_t plen = strlen_P(kRootPage);
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/html; charset=utf-8", "");
  server.sendContent_P(kRootPage, headN);
  yield();
#if POND_MONITOR_SENSOR_TEST_AP
  server.sendContent_P(PSTR("<p class=\"k\">Sensor test (no home Wi-Fi): connect to network <strong>PondMonitor-Test</strong> "
                            "(password <code>pond12345</code>), then open <strong>http://192.168.4.1</strong></p>"));
#else
  server.sendContent_P(PSTR("<p class=\"k\">Open this page from any device on the same Wi-Fi as the module.</p>"));
#endif
  yield();
  server.sendContent_P(kRootPage + tailStart, plen - tailStart);
}

/** Minimal JSON string escape so browser JSON.parse never fails on quotes/control chars. */
static void appendJsonEscaped(String& out, const char* s) {
  out += '"';
  if (s) {
    for (const char* p = s; *p; ++p) {
      const unsigned char c = static_cast<unsigned char>(*p);
      if (c < 0x20) continue;
      if (c == '"' || c == '\\') out += '\\';
      out += static_cast<char>(c);
    }
  }
  out += '"';
}

static void handleApi() {
  Sample s;
  bool sLocked = false;

#if !POND_MONITOR_SENSOR_TEST_AP
#  if POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  if (g_readingLocked) {
    s = g_lockedDisplaySample;
    sLocked = true;
  } else
#  endif
  if (g_lastColorSampleValid) {
    s = g_lastColorSample;
  } else {
    s.r = 0;
    s.g = 0;
    s.b = 0;
    s.clear_hz = 1;
  }
#else
  s = readSampleFast();
#endif

  const uint32_t cw = s.clear_hz < 1 ? 1 : s.clear_hz;
  const uint8_t r8 = static_cast<uint8_t>(min(255UL, s.r * 255UL / cw));
  const uint8_t g8 = static_cast<uint8_t>(min(255UL, s.g * 255UL / cw));
  const uint8_t b8 = static_cast<uint8_t>(min(255UL, s.b * 255UL / cw));

  const bool cal = calibrationValid();
  uint32_t rp = 0, gp = 0, bp = 0, cp = 0;
  uint8_t r8c = r8, g8c = g8, b8c = b8;
  String dom;

  if (cal) {
    rp = normPermille(s.r, g_cal.black_r, g_cal.white_r);
    gp = normPermille(s.g, g_cal.black_g, g_cal.white_g);
    bp = normPermille(s.b, g_cal.black_b, g_cal.white_b);
    cp = normPermille(s.clear_hz, g_cal.black_c, g_cal.white_c);
    r8c = static_cast<uint8_t>((rp * 255UL) / 1000UL);
    g8c = static_cast<uint8_t>((gp * 255UL) / 1000UL);
    b8c = static_cast<uint8_t>((bp * 255UL) / 1000UL);
    dom = dominantName(rp, gp, bp, cp);
  } else {
    dom = dominantName(s.r, s.g, s.b, s.clear_hz);
  }

  int bestZ = -1;
  uint32_t bestD2 = 0xFFFFFFFFUL;
  evalZoneMatch(s, bestZ, bestD2);
#if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  if (sLocked) {
    bestZ = g_finalZone;
    bestD2 = g_finalDist2;
  }
#endif

  String json = "{";
  json += "\"red_hz\":" + String(s.r) + ",";
  json += "\"green_hz\":" + String(s.g) + ",";
  json += "\"blue_hz\":" + String(s.b) + ",";
  json += "\"clear_hz\":" + String(s.clear_hz) + ",";
  json += "\"r8\":" + String(r8) + ",";
  json += "\"g8\":" + String(g8) + ",";
  json += "\"b8\":" + String(b8) + ",";
  json += "\"r8_cal\":" + String(r8c) + ",";
  json += "\"g8_cal\":" + String(g8c) + ",";
  json += "\"b8_cal\":" + String(b8c) + ",";
  json += "\"dominant\":";
  appendJsonEscaped(json, dom.c_str());
  json += ",";
  json += "\"badge_distance_in\":0.5,";
  json += "\"chart_zone_ppm\":[";
  json += String(kChartZonePpm[0], 2) + "," + String(kChartZonePpm[1], 2) + "," + String(kChartZonePpm[2], 2) + "," +
          String(kChartZonePpm[3], 2) + "],";
  json += "\"calibrated\":" + String(cal ? "true" : "false") + ",";
  json += "\"black_saved\":" + String(g_cal.black_done ? "true" : "false") + ",";
  json += "\"white_saved\":" + String(g_cal.white_done ? "true" : "false") + ",";
  json += "\"zones_captured\":" + String(zoneCount()) + ",";
  json += "\"zone_flags\":" + String(g_cal.zone_flags) + ",";
  if (cal) {
    json += "\"black_red_hz\":" + String(g_cal.black_r) + ",";
    json += "\"black_green_hz\":" + String(g_cal.black_g) + ",";
    json += "\"black_blue_hz\":" + String(g_cal.black_b) + ",";
    json += "\"black_clear_hz\":" + String(g_cal.black_c) + ",";
    json += "\"white_red_hz\":" + String(g_cal.white_r) + ",";
    json += "\"white_green_hz\":" + String(g_cal.white_g) + ",";
    json += "\"white_blue_hz\":" + String(g_cal.white_b) + ",";
    json += "\"white_clear_hz\":" + String(g_cal.white_c) + ",";
  } else {
    json += "\"black_red_hz\":0,\"black_green_hz\":0,\"black_blue_hz\":0,\"black_clear_hz\":0,";
    json += "\"white_red_hz\":0,\"white_green_hz\":0,\"white_blue_hz\":0,\"white_clear_hz\":0,";
  }
  json += "\"red_permille\":" + String(rp) + ",";
  json += "\"green_permille\":" + String(gp) + ",";
  json += "\"blue_permille\":" + String(bp) + ",";
  json += "\"clear_permille\":" + String(cp) + ",";
  String ammoniaReading = "UNKNOWN";
  if (bestZ >= 0) {
    static const char* const kLbl[4] = {"SAFE", "ALERT", "ALARM", "TOXIC"};
    ammoniaReading = kLbl[bestZ];
  }
  json += "\"ammonia_reading\":";
  appendJsonEscaped(json, ammoniaReading.c_str());
  json += ",";
  if (bestZ >= 0) {
    json += "\"chart_ref_ppm\":" + String(kChartZonePpm[bestZ], 2) + ",";
    json += "\"alert_zone_index\":" + String(bestZ) + ",";
    json += "\"alert_zone_name\":";
    appendJsonEscaped(json, zoneName(static_cast<uint8_t>(bestZ)));
    json += ",";
    json += "\"alert_dist2\":" + String(bestD2);
  } else {
    json += "\"alert_zone_index\":-1,";
    json += "\"alert_zone_name\":\"\",";
    json += "\"alert_dist2\":0";
  }
  #if !POND_MONITOR_SENSOR_TEST_AP
  json += ",\"db_sync_phase\":\"" + String(dbSyncPhaseJson(g_dbSyncPhase)) + "\",\"db_sync_seconds_left\":" + String(g_dbSyncSecsLeft) +
          ",\"db_sync_message\":";
  appendJsonEscaped(json, g_dbSyncMsg);
  json += ",\"db_sync_last_success\":";
  appendJsonEscaped(json, g_dbSyncLastSuccess);

  json += ",\"final_zone\":" + String(g_finalZone);
  json += ",\"final_zone_name\":";
  appendJsonEscaped(json, g_finalColorName);
  json += ",\"final_ammonia_ppm\":" + String(g_finalAmmoniaPpm, 2);
  json += ",\"final_dist2\":" + String(g_finalDist2);
  json += ",\"latest_row_id\":" + String(g_latestRowId);
#  if POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  json += ",\"reading_locked\":" + String(g_readingLocked ? "true" : "false");
  json += ",\"stability_count\":" + String(static_cast<unsigned>(g_latchSampleCount));
  json += ",\"stability_target\":" + String(POND_LATCH_SAMPLE_COUNT);
  json += ",\"stability_zone\":" + String(static_cast<int>(g_lastSampleZone));
#  endif
#  if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_POST_AMMONIA && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  {
    float pp = 0.0f;
    const bool q = pendingAmmoniaReadPpmFromFlash(pp);
    json += ",\"pending_post_queued\":" + String(q ? "true" : "false");
    if (q) json += ",\"pending_post_ppm\":" + String(static_cast<double>(pp), 2);
  }
#  endif
#else
  json += ",\"db_sync_phase\":\"off\",\"db_sync_seconds_left\":0,\"db_sync_message\":\"\",\"db_sync_last_success\":\"\"";
#endif
  json += "}";

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.send(200, "application/json", json);
}

static void handleCalBlack() {
  const Sample s = readSample();
  if (!saveBlack(s)) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"eeprom\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

static void handleCalWhite() {
  const Sample s = readSample();
  if (!g_cal.black_done) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"black_first\"}");
    return;
  }
  if (s.clear_hz <= g_cal.black_c + kMinClearSpan) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"white_too_dark\"}");
    return;
  }
  if (s.r <= g_cal.black_r + 1 || s.g <= g_cal.black_g + 1 || s.b <= g_cal.black_b + 1) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"white_not_above_black\"}");
    return;
  }
  if (!saveWhite(s)) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"eeprom\"}");
    return;
  }
  if (!calibrationValid()) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"invalid_span\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

static void handleCalZone() {
  if (!calibrationValid()) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"bw_first\"}");
    return;
  }
  String u = server.uri();
  int z = -1;
  if (u.endsWith("/0"))
    z = 0;
  else if (u.endsWith("/1"))
    z = 1;
  else if (u.endsWith("/2"))
    z = 2;
  else if (u.endsWith("/3"))
    z = 3;
  if (z < 0) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"bad_zone\"}");
    return;
  }
  const Sample s = readSample();
  g_cal.z_r[z] = s.r;
  g_cal.z_g[z] = s.g;
  g_cal.z_b[z] = s.b;
  g_cal.z_c[z] = s.clear_hz;
  g_cal.zone_flags |= static_cast<uint8_t>(1u << z);
  if (!commitCal()) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"eeprom\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

static void handleCalReset() {
  clearCalibration();
#if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  readingUnlockStability();
#  if POND_MONITOR_POST_AMMONIA
  pendingAmmoniaClearFlash();
#  endif
#endif
  server.send(200, "application/json", "{\"ok\":true}");
}

#if !POND_MONITOR_SENSOR_TEST_AP
static void maintainWiFi();

static void drainHttpBody(HTTPClient& http) {
  WiFiClient* stream = http.getStreamPtr();
  if (!stream) return;
  unsigned long watchdog = millis();
  uint32_t drained = 0;
  while (http.connected() || stream->available()) {
    while (stream->available()) {
      (void)stream->read();
      watchdog = millis();
      if ((++drained & 0x3FFu) == 0u) {
        yield();
        pumpWebServer(2);
      }
    }
    if (!http.connected()) break;
    delay(2);
    pumpWebServer(2);
    if (millis() - watchdog > 20000) break;
  }
}

static bool readHttpResponsePrefix(HTTPClient& http, char* buf, size_t cap, size_t& outLen) {
  WiFiClient* stream = http.getStreamPtr();
  if (!stream || cap < 2) return false;
  outLen = 0;
  unsigned long idle = millis();
  while (outLen < cap - 1) {
    if (stream->available()) {
      const int c = stream->read();
      if (c < 0) break;
      buf[outLen++] = static_cast<char>(static_cast<unsigned char>(c));
#if defined(ESP8266)
      if ((outLen & 127u) == 0u) {
        yield();
        ESP.wdtFeed();
      }
#endif
      idle = millis();
      continue;
    }
    if (!http.connected()) break;
    if (millis() - idle > 4000) break;
    delay(1);
    pumpWebServer(2);
  }
  buf[outLen] = '\0';
  return outLen > 0;
}

/** Find numeric `id` in the same object as a `"pond_id"` key (before or after that key within ~400 chars). */
static int findIdNearPondField(const char* buf, const char* pondFieldPos) {
  int bestBack = -1;
  const char* lo = pondFieldPos - 400;
  if (lo < buf) lo = buf;
  for (const char* q = lo; q < pondFieldPos;) {
    const char* ik = strstr(q, "\"id\"");
    if (!ik || ik >= pondFieldPos) break;
    const char* ic = strchr(ik + 4, ':');
    if (ic && ic < pondFieldPos) {
      const char* t = ic + 1;
      while (*t == ' ' || *t == '\t') t++;
      const int c = atoi(t);
      if (c > 0) bestBack = c;
    }
    q = ik + 4;
  }
  if (bestBack > 0) return bestBack;
  const char* limit = pondFieldPos + 400;
  for (const char* q = pondFieldPos; q < limit && *q;) {
    const char* ik = strstr(q, "\"id\"");
    if (!ik || ik >= limit) break;
    const char* ic = strchr(ik + 4, ':');
    if (!ic || ic >= limit) break;
    const char* t = ic + 1;
    while (*t == ' ' || *t == '\t') t++;
    const int c = atoi(t);
    if (c > 0) return c;
    q = ik + 4;
  }
  return -1;
}

/** First `data[]` entry with matching `pond_id` (not always `data[0]` if API mixes ponds). */
static bool parseDataRowIdForPond(const char* buf, int expectPondId, int& outId) {
  const char* p = buf;
  while ((p = strstr(p, "\"pond_id\"")) != nullptr) {
    const char* colon = strchr(p + 9, ':');
    if (!colon) {
      ++p;
      continue;
    }
    const char* t = colon + 1;
    while (*t == ' ' || *t == '\t') t++;
    if (atoi(t) != expectPondId) {
      p += 9;
      continue;
    }
    const int id = findIdNearPondField(buf, p);
    if (id > 0) {
      outId = id;
      return true;
    }
    p += 9;
  }
  return false;
}

/* Not in stack frame: HTTPClient plus WiFiClient use most of the ESP8266 loop task stack (~4KB);
 * a 4096-byte array here was corrupting memory and triggering soft WDT (rst cause 4) right after latch. */
static char s_backendReadingsResponseBuf[4096];

static bool fetchLatestReadingRowId(int& outId) {
  pumpWebServer(4);
  WiFiClient client;
  client.setTimeout(8000);
  HTTPClient http;

  if (!http.begin(client, String(BACKEND_READINGS_GET_URL))) {
    Serial.println(F("[HTTP] begin() failed for GET readings"));
    return false;
  }

  http.setTimeout(8000);

#if defined(ESP8266)
  yield();
  ESP.wdtFeed();
#endif
  const int code = http.GET();
#if defined(ESP8266)
  yield();
  ESP.wdtFeed();
#endif

  if (code != 200) {
    Serial.printf("[HTTP] GET readings code %d\n", code);
    if (code > 0) drainHttpBody(http);
    http.end();
    return false;
  }

  constexpr size_t kReadCap = sizeof(s_backendReadingsResponseBuf);
  char* const      buf     = s_backendReadingsResponseBuf;
  size_t           n       = 0;

  if (!readHttpResponsePrefix(http, buf, kReadCap, n)) {
    drainHttpBody(http);
    http.end();
    Serial.println(F("[HTTP] empty GET readings body"));
    return false;
  }

  drainHttpBody(http);
  http.end();

  /* Skip HTTP headers; JSON key order varies — locate numeric "id": N inside data[] (first row = latest). */
  const char* body = strstr(buf, "\r\n\r\n");
  body = body ? body + 4 : buf;

  const char* dataKey = strstr(body, "\"data\"");
  const char* search  = dataKey ? dataKey : body;

  const char* numStart = nullptr;
  for (const char* p = search; p != nullptr && *p != '\0';) {
    const char* hit = strstr(p, "\"id\"");
    if (!hit) break;
    const char* q = hit + 4;
    while (*q == ' ' || *q == '\t' || *q == '\n' || *q == '\r') q++;
    if (*q != ':') {
      p = hit + 1;
      continue;
    }
    q++;
    while (*q == ' ' || *q == '\t' || *q == '\n' || *q == '\r') q++;
    if (*q == '"') q++;
    if (*q >= '0' && *q <= '9') {
      numStart = q;
      break;
    }
    p = hit + 1;
  }

  if (!numStart) {
    Serial.println(F("[HTTP] GET parse failed: no numeric \"id\" after \"data\""));
    Serial.print(F("[HTTP] body head: "));
    for (size_t i = 0; i < min(n, (size_t)250); i++) {
      const char c = buf[i];
      Serial.print((c >= 32 && c <= 126) ? c : '.');
    }
    Serial.println();
    return false;
  }

  outId = atoi(numStart);

  if (outId <= 0) {
    Serial.println(F("[HTTP] GET parse failed: invalid id value."));
    return false;
  }

  Serial.printf("[HTTP] latest DB row id=%d (parsed from GET for %s)\n", outId, BACKEND_POND_NAME);
  return true;
}

/** Accept `"success": true` or `"success":true` in JSON body. */
static bool jsonBodyReportsSuccess(const String& resp) {
  const int p = resp.indexOf("\"success\"");
  if (p < 0) return false;
  const int t = resp.indexOf("true", static_cast<unsigned>(p));
  if (t < 0) return false;
  return (t - p) < 120;
}

#if POND_MONITOR_POST_AMMONIA
/** Ammonia JSON number text: nearest hundredth + always two fractional digits ("0", "12.05"). */
static void formatAmmoniaPostDecimal(char* dst, size_t dstLen, float ppm) {
  if (dstLen < 16) {
    if (dstLen >= 1) dst[0] = '\0';
    return;
  }
  const double q = std::round(static_cast<double>(ppm) * 100.0);
  snprintf(dst, dstLen, "%.2f", q / 100.0);
}
#endif

#if POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
#if POND_MONITOR_POST_AMMONIA
static bool httpPostAmmoniaPpmToBackend(float ppm) {
  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0u, 0u, 0u, 0u)) return false;
  int rowId = -1;
  if (!fetchLatestReadingRowId(rowId) || rowId <= 0) {
    Serial.println(F("[HTTP] ammonia POST skipped — could not GET latest row id"));
    return false;
  }
  g_latestRowId = rowId;
  pumpWebServer(4);
  WiFiClient     client;
  client.setTimeout(15000);
  HTTPClient     http;
  if (!http.begin(client, String(BACKEND_AMMONIA_POST_URL))) {
    Serial.println(F("[HTTP] begin() failed for ammonia POST"));
    return false;
  }
  http.setTimeout(15000);
  http.addHeader(F("Content-Type"), F("application/json"));
  char          aq[24];
  formatAmmoniaPostDecimal(aq, sizeof(aq), ppm);
  char body[160];
  /* PHP: non-empty `id` triggers UPDATE of that row; only ammonia is sent besides pond_name. */
  snprintf(body, sizeof(body), "{\"pond_name\":\"%s\",\"id\":%d,\"ammonia\":\"%s\"}", BACKEND_POND_NAME, rowId, aq);
  Serial.print(F("[HTTP] POST ammonia "));
  Serial.println(body);
#if defined(ESP8266)
  yield();
  ESP.wdtFeed();
#endif
  const int  httpCode = http.POST(String(body));
#if defined(ESP8266)
  yield();
  ESP.wdtFeed();
#endif
  String       resp;
  if (httpCode > 0) {
    resp = http.getString();
    if (resp.length() > 300) resp = resp.substring(0, 300);
  }
  http.end();
  pumpWebServer(4);
  if (httpCode < 200 || httpCode >= 300 || !jsonBodyReportsSuccess(resp)) {
    Serial.printf("[HTTP] ammonia POST fail code=%d: %s\n", httpCode, resp.c_str());
    return false;
  }
  Serial.printf("[HTTP] ammonia POST success HTTP %d\n", httpCode);
  return true;
}

static void postAmmoniaToBackendAfterLock() {
  if (g_stabilityAmmoniaPostDone) return;
  if (g_finalAmmoniaPpm < 0) return;
  g_stabilityAmmoniaPostDone = true;

  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0u, 0u, 0u, 0u)) {
    pendingAmmoniaSavePpmToFlash(g_finalAmmoniaPpm);
    setDbSync(
        kDbSyncErr,
        0,
        "No Wi-Fi — value saved; will post when connection returns. Resume to clear lock for new sample.");
    Serial.println(F("[STABILITY] no Wi-Fi: ammonia stored in flash for later upload"));
    pumpWebServer(2);
    return;
  }
  if (httpPostAmmoniaPpmToBackend(g_finalAmmoniaPpm)) {
    pendingAmmoniaClearFlash();
    snprintf(
        g_dbSyncLastSuccess,
        sizeof(g_dbSyncLastSuccess),
        "Ammonia %.2f ppm posted for %s (server latest row updated).",
        static_cast<double>(g_finalAmmoniaPpm),
        BACKEND_POND_NAME);
    setDbSync(kDbSyncOk, 0, "Final reading locked; database ammonia updated. Resume to sample again.");
  } else {
    pendingAmmoniaSavePpmToFlash(g_finalAmmoniaPpm);
    setDbSync(
        kDbSyncErr,
        0,
        "Server POST failed — value saved in flash; will retry when online.");
  }
  pumpWebServer(2);
}

static void tryPostPendingAmmoniaFromFlash() {
  float ppm = 0.0f;
  if (!pendingAmmoniaReadPpmFromFlash(ppm)) return;
  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0u, 0u, 0u, 0u)) return;
  static unsigned long s_throttle;
  if (s_throttle != 0U && (millis() - s_throttle) < 15000UL) return;
  s_throttle = millis();
  if (httpPostAmmoniaPpmToBackend(ppm)) {
    pendingAmmoniaClearFlash();
    s_throttle = 0;
    snprintf(
        g_dbSyncLastSuccess,
        sizeof(g_dbSyncLastSuccess),
        "Queued %.2f ppm (from flash) posted for %s.",
        static_cast<double>(ppm),
        BACKEND_POND_NAME);
    setDbSync(kDbSyncOk, 0, "Offline-saved ammonia uploaded to server.");
    Serial.println(F("[HTTP] flash-queued ammonia posted"));
    pumpWebServer(2);
  }
}
#endif
#endif

/**
 * Once per power-on (Wi-Fi up): 30 s color sampling → last zone → ppm, then GET latest row from
 * BACKEND_READINGS_GET_URL, then POST only `ammonia` for that row. PHP should accept `{"id","pond_id","ammonia"}`.
 */
 /**
 * Once per power-on:
 * Wi-Fi connected → wait 10 s → sample color for 30 s → get latest API row → update ammonia only.
 */
/**
 * Once per power-on:
 * Wi-Fi connected -> wait 10 s -> sample color for 30 s -> get latest API row -> update ammonia only.
 */
 static void maybeBootPostAmmoniaReading() {
  static bool s_finished = false;

  if (s_finished) return;

#if POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  s_finished = true;
  g_bootAmmoniaSyncActive = false;
  g_bootSyncState = kBootDone;
  // Do not clear g_final* here: handleClient() may have run before this; handleApi() owns live chart match.
  setDbSync(kDbSyncIdle, 0, "Live sensor — boot 10s/30s sampling skipped.");
  return;
#endif

  const bool netOk =
      (WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0u, 0u, 0u, 0u));

  if (!netOk) {
    if (g_bootSyncState == kBootWaitWifi) return;
    if (g_bootSyncState == kBootGetLatest || g_bootSyncState == kBootPostAmmonia) {
      setDbSync(kDbSyncIdle, 0, "Wi-Fi or IP lost — sync paused until reconnected.");
      return;
    }
    // kBootWait10s: never block here — countdown uses millis only; STA glitches were freezing UI
    // at "<1 s" forever. kBootSampling also continues without Wi-Fi until GET/POST.
  }

  const unsigned long now = millis();

  switch (g_bootSyncState) {
    case kBootWaitWifi: {
      g_bootAmmoniaSyncActive = true;
    
      g_lastColorSample.r = 0;
      g_lastColorSample.g = 0;
      g_lastColorSample.b = 0;
      g_lastColorSample.clear_hz = 1;
      g_lastColorSampleValid = true;
    
      g_bootWaitStartMs = now;
      g_bootSyncState = kBootWait10s;
    
      Serial.println(F("[BOOT] Wi-Fi ready. Pond Monitor is accessible. Waiting 10 seconds before sampling..."));
      setDbSync(kDbSyncWait, 10, "Pond Monitor ready. Waiting 10 s before ammonia sampling...");
      return;
    }


    case kBootWait10s: {
      const unsigned long elapsed = now - g_bootWaitStartMs;

      if (elapsed < BACKEND_BOOT_WAIT_MS) {
        const unsigned long rem_ms = BACKEND_BOOT_WAIT_MS - elapsed;
        const uint16_t ring_secs =
            rem_ms >= 1000UL ? static_cast<uint16_t>((rem_ms + 999UL) / 1000UL) : 0;
        char line[120];
        if (rem_ms >= 1000UL) {
          const unsigned t = static_cast<unsigned>(rem_ms / 100UL);
          snprintf(line, sizeof(line), "Waiting before sampling… %u.%u s left", t / 10, t % 10);
        } else {
          snprintf(line, sizeof(line), "Waiting before sampling… <1 s (%lu ms)", rem_ms);
        }
        setDbSync(kDbSyncWait, ring_secs, line);
        return;
      }

      if (!calibrationValid() || zoneCount() == 0) {
        setDbSync(kDbSyncErr, 0, "Need B/W + zone calibration before ammonia sync.");
        Serial.println(F("[BOOT] Calibration missing. Ammonia sync skipped."));
        g_bootSyncState = kBootFailed;
        g_bootAmmoniaSyncActive = false;
        s_finished = true;
        return;
      }

      pumpWebServer(16);
#if defined(ESP8266)
      ESP.wdtFeed();
#endif

      g_sampleStartMs = now;
      g_lastSampleMs = 0;
      g_lastChannelReadMs = 0;
      g_sampleChannelIndex = 0;

      g_workColorSample.r = 0;
      g_workColorSample.g = 0;
      g_workColorSample.b = 0;
      g_workColorSample.clear_hz = 1;

      g_lastColorSample.r = 0;
      g_lastColorSample.g = 0;
      g_lastColorSample.b = 0;
      g_lastColorSample.clear_hz = 1;
      g_lastColorSampleValid = true;

      g_finalZone = -1;
      g_finalAmmoniaPpm = -1.0f;
      g_finalColorName[0] = '\0';

      g_bootSyncState = kBootSampling;
      g_bootSamplingLogAt = 0;

      tcsCounterStart(0);
      Serial.println(F("[BOOT] Starting 30-second interrupt-based color sampling..."));
      Serial.println(F("[BOOT] measuring RED for 1 second..."));
      setDbSync(kDbSyncSample, 30, "Sampling ammonia badge for 30 s...");
      return;
    }

    case kBootSampling: {
      pumpWebServer(16);
#if defined(ESP8266)
      ESP.wdtFeed();
#endif
      const unsigned long elapsed = now - g_sampleStartMs;

      if (elapsed < BACKEND_COLOR_SAMPLE_MS) {
        const unsigned long rem = (BACKEND_COLOR_SAMPLE_MS - elapsed + 999UL) / 1000UL;
        g_dbSyncSecsLeft = static_cast<uint16_t>(rem);
        snprintf(
            g_dbSyncMsg,
            sizeof(g_dbSyncMsg),
            "Sampling… %lus left — live R%lu G%lu B%lu C%lu Hz",
            rem,
            static_cast<unsigned long>(g_lastColorSample.r),
            static_cast<unsigned long>(g_lastColorSample.g),
            static_cast<unsigned long>(g_lastColorSample.b),
            static_cast<unsigned long>(g_lastColorSample.clear_hz)
        );

        if (g_bootSamplingLogAt == 0) g_bootSamplingLogAt = now;
        if (now - g_bootSamplingLogAt >= 10000UL) {
          g_bootSamplingLogAt = now;
#if defined(ESP8266)
          Serial.printf(
              "[BOOT] sampling… ~%lus left  heap=%u  R%lu G%lu B%lu C%lu Hz\n",
              rem,
              static_cast<unsigned>(ESP.getFreeHeap()),
              static_cast<unsigned long>(g_lastColorSample.r),
              static_cast<unsigned long>(g_lastColorSample.g),
              static_cast<unsigned long>(g_lastColorSample.b),
              static_cast<unsigned long>(g_lastColorSample.clear_hz));
#else
          Serial.printf("[BOOT] sampling… ~%lus left\n", rem);
#endif
        }

        if (g_lastChannelReadMs == 0 || now - g_lastChannelReadMs >= BACKEND_CHANNEL_INTERVAL_MS) {
          g_lastChannelReadMs = now;

          const uint32_t hz = tcsCounterFinishHz();

          switch (g_sampleChannelIndex) {
            case 0:
              g_workColorSample.r = hz;
              Serial.printf("[BOOT] RED=%lu Hz\n", static_cast<unsigned long>(hz));
              break;
            case 1:
              g_workColorSample.g = hz;
              Serial.printf("[BOOT] GREEN=%lu Hz\n", static_cast<unsigned long>(hz));
              break;
            case 2:
              g_workColorSample.b = hz;
              Serial.printf("[BOOT] BLUE=%lu Hz\n", static_cast<unsigned long>(hz));
              break;
            case 3:
            default:
              g_workColorSample.clear_hz = hz < 1 ? 1 : hz;
              Serial.printf("[BOOT] CLEAR=%lu Hz\n", static_cast<unsigned long>(g_workColorSample.clear_hz));

              g_lastColorSample = g_workColorSample;
              g_lastColorSampleValid = true;

              {
                int z = -1;
                uint32_t d2 = 0;
                evalZoneMatch(g_lastColorSample, z, d2);
                if (z >= 0) {
                  float ppm = 0;
                  if (ammoniaPpmForBackend(z, ppm)) {
                    g_finalZone = z;
                    g_finalDist2 = d2;
                    g_finalAmmoniaPpm = ppm;
                    strncpy(g_finalColorName, zoneName(static_cast<uint8_t>(z)), sizeof(g_finalColorName) - 1);
                    g_finalColorName[sizeof(g_finalColorName) - 1] = '\0';
                  }
                }
              }
              break;
          }

          g_sampleChannelIndex++;
          if (g_sampleChannelIndex > 3) g_sampleChannelIndex = 0;

          static const char* const kChanNames[4] = {"RED", "GREEN", "BLUE", "CLEAR"};
          Serial.printf("[BOOT] measuring %s for 1 second...\n", kChanNames[g_sampleChannelIndex]);
          tcsCounterStart(g_sampleChannelIndex);

          pumpWebServer(8);
          delay(0);
          yield();
#if defined(ESP8266)
          ESP.wdtFeed();
#endif
        }
        return;
      }

      tcsCounterStop();

      if (g_finalZone < 0 || g_finalAmmoniaPpm < 0) {
        setDbSync(kDbSyncErr, 0, "No valid color zone after 30 s sampling.");
        Serial.println(F("[BOOT] No valid color zone after sampling."));
        g_bootSyncState = kBootFailed;
        g_bootAmmoniaSyncActive = false;
        s_finished = true;
        return;
      }

      Serial.printf(
          "[BOOT] Final color reading: %s Z%d = %.2f ppm\n",
          g_finalColorName,
          g_finalZone,
          static_cast<double>(g_finalAmmoniaPpm)
      );

#if POND_MONITOR_POST_AMMONIA
      g_bootSyncState = kBootGetLatest;
      setDbSync(kDbSyncFetch, 0, "Getting latest database reading...");
#else
      snprintf(
          g_dbSyncLastSuccess,
          sizeof(g_dbSyncLastSuccess),
          "Final %s Z%d = %.2f ppm (not sent — backend disabled).",
          g_finalColorName,
          g_finalZone,
          static_cast<double>(g_finalAmmoniaPpm));
      setDbSync(kDbSyncIdle, 0, "Backend GET/POST off — Wi-Fi and sampling only.");
      Serial.println(F("[BOOT] POND_MONITOR_POST_AMMONIA=0: skipping server GET/POST."));
      g_bootSyncState = kBootDone;
      g_bootAmmoniaSyncActive = false;
      s_finished = true;
#endif
      return;
    }

    case kBootGetLatest: {
      int rowId = -1;

      if (!fetchLatestReadingRowId(rowId)) {
        setDbSync(kDbSyncErr, 0, "Could not get latest database row.");
        Serial.println(F("[BOOT] Failed to get latest database row."));
        g_bootSyncState = kBootFailed;
        g_bootAmmoniaSyncActive = false;
        s_finished = true;
        return;
      }

      g_latestRowId = rowId;

      Serial.printf("[BOOT] Latest database row id=%d. Updating ammonia only...\n", g_latestRowId);

      g_bootSyncState = kBootPostAmmonia;
      setDbSync(kDbSyncPost, 0, "Updating ammonia only...");
      return;
    }

    case kBootPostAmmonia: {
      bool updateOk = false;
      int httpCode = -999;
      String resp = "";

      pumpWebServer(4);
      WiFiClient client;
      client.setTimeout(8000);
      HTTPClient http;

      if (http.begin(client, String(BACKEND_AMMONIA_POST_URL))) {
        http.setTimeout(8000);
        http.addHeader(F("Content-Type"), F("application/json"));

        char aq[24];
        formatAmmoniaPostDecimal(aq, sizeof(aq), g_finalAmmoniaPpm);
        char body[160];

        if (g_latestRowId <= 0) {
          Serial.println(F("[HTTP] boot POST skipped — no latest row id"));
          http.end();
        } else {
          snprintf(body, sizeof(body), "{\"pond_name\":\"%s\",\"id\":%d,\"ammonia\":\"%s\"}", BACKEND_POND_NAME, g_latestRowId, aq);

          Serial.print(F("[HTTP] POST ammonia JSON: "));
          Serial.println(body);

          httpCode = http.POST(body);

          if (httpCode > 0) {
            resp = http.getString();
            if (resp.length() > 220) resp = resp.substring(0, 220);

            Serial.printf("[HTTP] ammonia POST -> %d %s\n", httpCode, resp.c_str());

            if (httpCode >= 200 && httpCode < 300 && jsonBodyReportsSuccess(resp)) {
              updateOk = true;
            }
          } else {
            Serial.printf("[HTTP] POST error: %s\n", HTTPClient::errorToString(httpCode).c_str());
          }

          http.end();
        }
      }

      if (updateOk) {
        snprintf(
            g_dbSyncLastSuccess,
            sizeof(g_dbSyncLastSuccess),
            "Final %s Z%d = %.2f ppm -> latest %s row updated.",
            g_finalColorName,
            g_finalZone,
            static_cast<double>(g_finalAmmoniaPpm),
            BACKEND_POND_NAME
        );

        setDbSync(kDbSyncOk, 0, "Ammonia updated on server.");
        Serial.println(F("[BOOT] Ammonia update successful."));
        g_bootSyncState = kBootDone;
        g_bootAmmoniaSyncActive = false;
        s_finished = true;
        return;
      }

      snprintf(
          g_dbSyncMsg,
          sizeof(g_dbSyncMsg),
          "Ammonia update failed. HTTP %d.",
          httpCode
      );

      g_dbSyncPhase = kDbSyncErr;
      Serial.println(F("[BOOT] Ammonia update failed."));
      g_bootSyncState = kBootFailed;
      g_bootAmmoniaSyncActive = false;
      s_finished = true;
      return;
    }

    case kBootDone:
    case kBootFailed:
    default:
    g_bootAmmoniaSyncActive = false;
      s_finished = true;
      return;
  }
}

/** After a successful POST, show green status briefly then return to idle (last success text stays). */
static void tickDbSyncUi() {
  static unsigned long s_clearOkAt = 0;
  if (g_dbSyncPhase == kDbSyncOk) {
    if (s_clearOkAt == 0) s_clearOkAt = millis() + 15000;
    if (static_cast<long>(millis() - s_clearOkAt) >= 0) {
      setDbSync(kDbSyncIdle, 0, "");
      s_clearOkAt = 0;
    }
  } else {
    s_clearOkAt = 0;
  }
}

static const char* wifiEncTypeNote(uint8_t enc) {
  switch (enc) {
    case ENC_TYPE_CCMP:
      return "WPA2-PSK (CCMP)";
    case ENC_TYPE_TKIP:
      return "WPA-PSK (TKIP)";
    case ENC_TYPE_AUTO:
      return "WPA+WPA2 mixed (normal)";
    case ENC_TYPE_NONE:
      return "open";
    case ENC_TYPE_WEP:
      return "WEP";
    default:
      return "?";
  }
}

static void wifiPrintJoinProgress(unsigned long t0, const char* where);

/** Same as early setup(): sleep off, autoreconnect, hostname — call after `WIFI_MODE_STA`. */
static void wifiApplyStaBaseSettings() {
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.hostname("tcs3200");
  /* ISP Smart WiFi / some Wi-Fi 6 APs stall WPA2 in 11g CONNECTING; 11n usually works for THESIS-class APs. */
  WiFi.setPhyMode(WIFI_PHY_MODE_11N);
}

/** Power-cycle only (no `begin`) — clears stuck ST state before scan + BSSID join. */
static void wifiRadioOnlyReset() {
  Serial.println(F("[WiFi] radio power cycle (unstick stack before scan)"));
  wifiResetLastDiscReason();
  WiFi.mode(WIFI_OFF);
  delay(200);
  WiFi.mode(WIFI_STA);
  wifiApplyStaBaseSettings();
}

/** Wait for STATION_GOT_IP (WL_CONNECTED on ESP8266). */
static bool wifiWaitConnectMs(unsigned long timeoutMs) {
  Serial.print(F("Connecting"));
  const unsigned long t0 = millis();
  unsigned long        lastBeat = t0;
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeoutMs) {
    delay(400);
    Serial.print('.');
    yield();
    if (millis() - lastBeat >= 5000UL) {
      lastBeat = millis();
      wifiPrintJoinProgress(t0, "join wait");
      Serial.print(F("Connecting"));
    }
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("[WiFi] join wait ended: last STAMODE_DISCONNECT reason=%d — %s\n", s_lastStaDiscReason, wifiDiscReasonHint(s_lastStaDiscReason));
  }
  return WiFi.status() == WL_CONNECTED;
}

/**
 * Second-chance join: `WiFi.begin(ssid, pass, channel, bssid)` using the strongest matching SSID from a scan.
 * `phy` helps picky APs (try 11n first for Smart WiFi; then 11g, then 11b).
 *
 * Note: `WiFi.disconnect(true)` means wifioff — it turns STA off; use `disconnect(false, …)` so the radio stays
 * up. Copy BSSID bytes before disconnect/begin; scan result pointers can be unstable across those calls.
 */
static bool wifiTryBeginWithScannedBssid(WiFiPhyMode_t phy, const char* phyTag) {
  Serial.printf("[WiFi] BSSID retry (%s) — scan and join…\n", phyTag);
  wifiRadioOnlyReset();
  delay(100);
  WiFi.setPhyMode(phy);
  WiFi.scanDelete();
  const int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/true);
  int bestIdx = -1;
  int bestRssi = -999;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) != WIFI_SSID) continue;
    if (WiFi.RSSI(i) > bestRssi) {
      bestRssi = WiFi.RSSI(i);
      bestIdx = i;
    }
  }
  if (bestIdx < 0) {
    Serial.println(F("[WiFi] No scan hit for this SSID — cannot BSSID-retry."));
    WiFi.scanDelete();
    return false;
  }
  const uint8_t* bssidPtr = WiFi.BSSID(bestIdx);
  if (!bssidPtr) {
    Serial.println(F("[WiFi] BSSID() null — cannot BSSID-retry."));
    WiFi.scanDelete();
    return false;
  }
  uint8_t     bssid[6];
  memcpy(bssid, bssidPtr, 6);
  const int ch = WiFi.channel(bestIdx);
  Serial.printf("[WiFi] Using BSSID %02x:%02x:%02x:%02x:%02x:%02x  ch=%d  rssi=%d\n", bssid[0], bssid[1], bssid[2], bssid[3], bssid[4],
                bssid[5], ch, bestRssi);

  /* Attempt 1: lock channel from scan. Attempt 2: BSSID only (channel=0) — some APs mis-associate with forced ch. */
  for (int attempt = 0; attempt < 2; ++attempt) {
    if (attempt == 1) {
      Serial.println(F("[WiFi] BSSID join — retry with channel=0 (SDK picks)…"));
    }
    // Keep STA mode on; only clear saved creds. Do not pass wifioff=true to disconnect().
    WiFi.disconnect(false, true);
    delay(200);
    wifiResetLastDiscReason();
    const int32_t chArg = (attempt == 0) ? ch : 0;
    WiFi.begin(WIFI_SSID, WIFI_PASS, chArg, bssid, true);
    const unsigned tmo = (attempt == 0) ? 30000UL : 20000UL;
    if (wifiWaitConnectMs(tmo)) {
      WiFi.scanDelete();
      return true;
    }
  }
  WiFi.scanDelete();
  return false;
}

/** After a failed `WiFi.begin`, scan 2.4 GHz APs to see if `WIFI_SSID` is visible (ESP8266 is 2.4-only). */
static void wifiDiagnosticScan() {
  Serial.println(F("[WiFi] Scanning nearby APs (may take several seconds)…"));
  WiFi.scanDelete();
  const int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/true);
  if (n <= 0) {
    Serial.println(F("[WiFi] Scan returned no networks — antenna/region/power, or try moving closer to the router."));
    return;
  }
  bool seen = false;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == WIFI_SSID) {
      seen = true;
      const uint8_t et = WiFi.encryptionType(i);
      Serial.printf("[WiFi] MATCH: SSID seen  ch=%d  RSSI=%d dBm  encrypt=%u (%s)\n", WiFi.channel(i), WiFi.RSSI(i),
                    static_cast<unsigned>(et), wifiEncTypeNote(et));
    }
  }
  if (!seen) {
    Serial.println(F("[WiFi] Your SSID was not found in this scan — often 5 GHz-only, typo, hidden, or out of range."));
  }
  Serial.println(F("[WiFi] Strongest APs (up to 12):"));
  for (int i = 0; i < n && i < 12; i++) {
    Serial.printf("  %-32s  ch=%2d  rssi=%4d\n", WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
  }
  WiFi.scanDelete();
}

static const char* wifiStatusStr(wl_status_t s) {
  switch (s) {
    case WL_IDLE_STATUS:
      return "idle";
    case WL_NO_SSID_AVAIL:
      return "no_ssid (wrong name or 5 GHz only / out of range)";
    case WL_CONNECTED:
      return "connected";
    case WL_CONNECT_FAILED:
      return "connect_failed";
    case WL_CONNECTION_LOST:
      return "lost";
    case WL_DISCONNECTED:
      return "disconnected";
    case WL_WRONG_PASSWORD:
      return "wrong_password";
    default:
      return "unknown";
  }
}

/** During long joins, print status so serial does not look “frozen” on one line of dots. */
static void wifiPrintJoinProgress(unsigned long t0, const char* where) {
  const wl_status_t      s   = WiFi.status();
  const station_status_t sdk = wifi_station_get_connect_status();
  Serial.printf(
      "\n[WiFi] %s: %lu s  arduino_status=%d (%s)  sdk_sta=%d (%s)%s  lastDisc=%d %s\n",
      where,
      (millis() - t0) / 1000UL,
      static_cast<int>(s),
      wifiStatusStr(s),
      static_cast<int>(sdk),
      wifiSdkStaStatusStr(sdk),
      wifiSdkConnectingHint(sdk),
      s_lastStaDiscReason,
      wifiDiscReasonHint(s_lastStaDiscReason));
  Serial.print(F("  hint: ESP8266 is 2.4GHz-only; use WPA2 on that band (not 5GHz-only or WPA3-only)."));
  Serial.println();
}

/**
 * Raise TX power only after association. Do not setPhyMode() here: forcing 11g after an 11n join
 * drops the link on many APs; maintainWiFi then reports disconnected right after OK, IP.
 */
static void wifiApplyRfTuning() {
  WiFi.setOutputPower(20.5f);
}

/** Re-associate without wiping stored creds every time (repeated disconnect(true) can destabilize lwIP). */
static void wifiReconnectSoft() {
  wifiResetLastDiscReason();
  WiFi.disconnect(false, true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setPhyMode(WIFI_PHY_MODE_11N);
  WiFi.begin(WIFI_SSID, WIFI_PASS, 0, static_cast<const uint8_t*>(nullptr), true);
}

/** Full radio off/on — use after many failed soft reconnects (lwIP / driver stuck). */
static void wifiHardReset() {
  Serial.println(F("[WiFi] hard reset (radio off/on)"));
  wifiResetLastDiscReason();
  WiFi.mode(WIFI_OFF);
  delay(200);
  WiFi.mode(WIFI_STA);
  wifiApplyStaBaseSettings();
  WiFi.begin(WIFI_SSID, WIFI_PASS, 0, static_cast<const uint8_t*>(nullptr), true);
}

/** Call from loop: fix drops, DHCP zombies (WL_CONNECTED + 0.0.0.0), and stuck stacks. */
static void maintainWiFi() {
  static unsigned long lastAttempt = 0;
  static uint8_t         failCount   = 0;
  static bool              rfApplied   = false;
  constexpr unsigned long kRetryMs = 8000;
  constexpr uint8_t       kHardAfterFails = 8;  // hard reset earlier when stuck in WL_DISCONNECTED

  const wl_status_t st = WiFi.status();
  const IPAddress   ip = WiFi.localIP();

  if (st != WL_CONNECTED) rfApplied = false;

  /* Router says associated but DHCP never gave an address — browser can't reach us. */
  if (st == WL_CONNECTED && ip == IPAddress(0u, 0u, 0u, 0u)) {
    rfApplied = false;
    if (millis() - lastAttempt < 4000) return;
    lastAttempt = millis();
    Serial.println(F("[WiFi] connected but IP is 0.0.0.0 — reconnecting"));
    failCount++;
    if (failCount >= kHardAfterFails) {
      failCount = 0;
      wifiHardReset();
    } else
      wifiReconnectSoft();
    return;
  }

  if (st == WL_CONNECTED) {
    failCount = 0;
    if (ip != IPAddress(0u, 0u, 0u, 0u) && !rfApplied) {
      rfApplied = true;
      wifiApplyRfTuning();
    }
    return;
  }

  if (millis() - lastAttempt < kRetryMs) return;
  lastAttempt = millis();

  Serial.println(F("[WiFi] not connected — retrying…"));
  Serial.print(F("  status="));
  Serial.print(static_cast<int>(st));
  Serial.print(F(" ("));
  Serial.print(wifiStatusStr(st));
  Serial.print(F(")  lastEventDisc="));
  Serial.print(s_lastStaDiscReason);
  Serial.print(F(" — "));
  Serial.println(wifiDiscReasonHint(s_lastStaDiscReason));

  failCount++;
  if (failCount >= kHardAfterFails) {
    failCount = 0;
    wifiHardReset();
  } else
    wifiReconnectSoft();
}
#else
static void maintainWiFi() {}
#endif

void setup() {
  Serial.begin(115200);
  delay(600);
  sensor.begin();
  // TCS3200 defaults to 2% output scaling (see tcs3200.h). Too dim → try setScalingScale20() or setScaling100().
  // After S2/S3 change the filter needs time; 2 ms + 3 ms edge gate caused unstable /api readings.
  sensor.setSettleMs(22);
  sensor.setEdgeGateMs(100);
  sensor.setFastEdgeGateMs(30);
  sensor.setPulseHalfTimeoutUs(35000);
  loadCalibration();
  if (calibrationValid()) {
    Serial.println(F("B/W calibration loaded."));
    Serial.printf("Ammonia zones captured: %u / 4\n", static_cast<unsigned>(zoneCount()));
  } else {
    Serial.println(F("Cal: BLACK, WHITE, then zone Z0–Z3."));
  }
#if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_POST_AMMONIA && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  {
    float ppend = 0.0f;
    if (pendingAmmoniaReadPpmFromFlash(ppend)) {
      Serial.printf(
          "[EEPROM] pending ammonia post queued: %.2f ppm (upload when Wi-Fi and server are reachable)\n",
          static_cast<double>(ppend));
    }
  }
#endif

  Serial.println();
  Serial.println(F("(Ignore junk above: ESP8266 bootloader uses a different baud than 115200.)"));

#if POND_MONITOR_SENSOR_TEST_AP
  Serial.println(F("Pond monitor — sensor test SoftAP (no home Wi-Fi)"));
  WiFi.persistent(false);
  /* Full radio reset — stale STA/AP state can leave softAPIP at 0.0.0.0 or block HTTP. */
  WiFi.mode(WIFI_OFF);
  delay(200);
  WiFi.mode(WIFI_AP);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  constexpr const char* kApSsid = "PondMonitor-Test";
  constexpr const char* kApPass = "pond12345";
  const IPAddress kApIp(192, 168, 4, 1);
  const IPAddress kApGw(192, 168, 4, 1);
  const IPAddress kApSn(255, 255, 255, 0);
  /* Call softAP first; then softAPConfig to lock 192.168.4.1 (order matters on NonOS). */
  const bool apOk = WiFi.softAP(kApSsid, kApPass, 6, 0, 4);
  if (!apOk) {
    Serial.println(F("[AP] softAP() failed — SSID length or password not 8–64 chars (WPA2)."));
  }
  delay(100);
  if (!WiFi.softAPConfig(kApIp, kApGw, kApSn)) {
    Serial.println(F("[AP] softAPConfig failed — AP IP may be wrong; try http://192.168.4.1 anyway"));
  }
  delay(50);
  Serial.print(F("  SSID: "));
  Serial.println(kApSsid);
  Serial.print(F("  Password: "));
  Serial.println(kApPass);
  Serial.print(F("  AP IP: "));
  Serial.println(WiFi.softAPIP());
  Serial.print(F("  Stations: "));
  Serial.println(static_cast<int>(WiFi.softAPgetStationNum()));
  /* Wildcard DNS — many phones query random hosts before opening a browser; helps "Sign in" / http:// links. */
  if (s_apDns.start(53, String("*"), WiFi.softAPIP())) {
    Serial.println(F("  DNS redirect: all names → AP IP (port 53)"));
  } else {
    Serial.println(F("  [AP] DNS server start failed (try http://192.168.4.1 in browser)"));
  }
  Serial.println(F("  If page fails: turn OFF mobile data; use http (not https); forget Wi-Fi and re-join PondMonitor-Test"));
#else
  Serial.println(F("TCS3200 — Wi-Fi connect (dots = still trying, not a frozen monitor)"));

  // Avoid corrupted / stale WiFi settings in flash confusing association.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  // Modem sleep can cause flaky HTTP / slow association on some APs.
  wifiApplyStaBaseSettings();
  (void)WiFi.onStationModeDisconnected([](const WiFiEventStationModeDisconnected& e) { s_lastStaDiscReason = static_cast<int>(e.reason); });
  (void)WiFi.onStationModeConnected([](const WiFiEventStationModeConnected& e) {
    Serial.printf("[WiFi] event: STAMODE_CONNECTED ch=%u bssid=%02x:%02x:%02x:%02x:%02x:%02x\n", static_cast<unsigned>(e.channel), e.bssid[0],
                  e.bssid[1], e.bssid[2], e.bssid[3], e.bssid[4], e.bssid[5]);
  });
  (void)WiFi.onStationModeGotIP([](const WiFiEventStationModeGotIP& e) {
    Serial.print(F("[WiFi] event: STAMODE_GOT_IP "));
    Serial.println(e.ip);
  });
  (void)WiFi.onStationModeAuthModeChanged([](const WiFiEventStationModeAuthModeChanged& e) {
    Serial.printf("[WiFi] event: STAMODE_AUTHMODE_CHANGED old=%u new=%u\n", static_cast<unsigned>(e.oldMode), static_cast<unsigned>(e.newMode));
  });
  (void)WiFi.onStationModeDHCPTimeout(
      []() { Serial.println(F("[WiFi] event: STAMODE_DHCP_TIMEOUT — no DHCP offer (lease pool, VLAN, or static-only LAN).")); });
  // `disconnect(true)` = wifioff — disables STA; keep radio up with wifioff=false, still clear in-RAM config.
  WiFi.disconnect(false, true);
  delay(100);
  /* PHY: `wifiApplyStaBaseSettings` uses 11n for Smart WiFi-style APs; BSSID ladder still tries 11g/11b. */
  wifiResetLastDiscReason();
  WiFi.begin(WIFI_SSID, WIFI_PASS, 0, static_cast<const uint8_t*>(nullptr), true);

  Serial.print(F("SSID: "));
  Serial.println(WIFI_SSID);
  Serial.print(F("Connecting (up to 40s; dots = still trying)"));

  const unsigned long kWifiTimeoutMs = 40000;
  const unsigned long t0      = millis();
  unsigned long       lastBeat = t0;
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < kWifiTimeoutMs) {
    delay(500);
    Serial.print('.');
    yield();
    if (millis() - lastBeat >= 5000UL) {
      lastBeat = millis();
      wifiPrintJoinProgress(t0, "first join");
      Serial.print(F("Connecting"));
    }
  }
  Serial.println();

  bool wifiOk = (WiFi.status() == WL_CONNECTED);
  if (!wifiOk) {
    Serial.printf("[WiFi] first join failed: last STAMODE_DISCONNECT reason=%d — %s\n", s_lastStaDiscReason, wifiDiscReasonHint(s_lastStaDiscReason));
    Serial.println(F("[WiFi] retry: hard reset + open join 20s (clears stuck lwIP/radio)"));
    wifiHardReset();
    wifiOk = wifiWaitConnectMs(20000);
  }
  if (!wifiOk) wifiOk = wifiTryBeginWithScannedBssid(WIFI_PHY_MODE_11N, "802.11n");
  if (!wifiOk) wifiOk = wifiTryBeginWithScannedBssid(WIFI_PHY_MODE_11G, "802.11g");
  if (!wifiOk) wifiOk = wifiTryBeginWithScannedBssid(WIFI_PHY_MODE_11B, "802.11b");

  if (wifiOk) {
    Serial.print(F("OK, IP: "));
    Serial.println(WiFi.localIP());
    wifiApplyRfTuning();
  } else {
    Serial.println(F("[WiFi] All join attempts failed (BSSID + 11n + 11g + 11b)."));
    Serial.print(F("status="));
    Serial.print(static_cast<int>(WiFi.status()));
    Serial.print(F(" ("));
    Serial.print(wifiStatusStr(WiFi.status()));
    Serial.println(F(")"));
    Serial.printf("[WiFi] last STAMODE_DISCONNECT reason=%d — %s\n", s_lastStaDiscReason, wifiDiscReasonHint(s_lastStaDiscReason));
    wifiClearBssidAndRebegin();
    Serial.println(F("[WiFi] BSSID filter cleared; loop() retries with open (any AP) for this SSID."));
    Serial.print(F("[WiFi] STA MAC (for router allow-list): "));
    Serial.println(WiFi.macAddress());
    Serial.println(F("Re-check password in wifi_secrets.h (must match router Wi-Fi key exactly)."));
    Serial.println(F("If reason was 4-way/15: wrong key or AP not WPA2-PSK. Try a phone hotspot (WPA2) to verify the module."));
    Serial.println(F("Router: security WPA2-Personal AES only; PMF/802.11w = Off or Optional (not Required); disable WPA3 on this SSID if possible."));
    WiFi.printDiag(Serial);
    wifiDiagnosticScan();
    Serial.println(F("[WiFi] Retries continue in loop — change router or credentials, then reset."));
  }
#endif

  server.on("/", handleRoot);
  server.on("/api/sensor", handleApi);
  server.on("/api/calibrate/black", HTTP_POST, handleCalBlack);
  server.on("/api/calibrate/white", HTTP_POST, handleCalWhite);
  server.on("/api/calibrate/zone/0", HTTP_POST, handleCalZone);
  server.on("/api/calibrate/zone/1", HTTP_POST, handleCalZone);
  server.on("/api/calibrate/zone/2", HTTP_POST, handleCalZone);
  server.on("/api/calibrate/zone/3", HTTP_POST, handleCalZone);
  server.on("/api/calibrate/reset", HTTP_POST, handleCalReset);
#if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  server.on("/api/reading/unlock", HTTP_POST, handleReadingUnlock);
#endif
  server.begin();
#if POND_MONITOR_SENSOR_TEST_AP
  Serial.println(F("----------------------------------------"));
  Serial.print(F("Pond web UI (local, no Internet): http://"));
  Serial.print(WiFi.softAPIP());
  Serial.println(F("/  (port 80)"));
  Serial.println(F("On phone/PC: Wi-Fi → join PondMonitor-Test — then use that link."));
  Serial.println(F("----------------------------------------"));
#elif !POND_MONITOR_SENSOR_TEST_AP
  if (WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0u, 0u, 0u, 0u)) {
    Serial.println(F("----------------------------------------"));
    Serial.print(F("Pond web UI: http://"));
    Serial.print(WiFi.localIP());
    Serial.println(F("/  (port 80, HTTP not HTTPS)"));
    Serial.println(F("Open from a phone/PC on the *same* Wi-Fi as this ESP8266."));
    Serial.println(F("Many guest / school / office networks block device-to-device; use a home router or phone hotspot if it never loads."));
#if POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
    Serial.println(F("Live sensor: /api/sensor refreshes on each request (no boot 10s/30s block)."));
    Serial.printf("Latch: after %d valid zone reads, last sample is posted as ammonia to %s\n", POND_LATCH_SAMPLE_COUNT, BACKEND_AMMONIA_POST_URL);
#else
    Serial.println(F("Right after boot, ammonia sync runs ~30s — page may be slow; wait and refresh."));
#endif
    Serial.println(F("----------------------------------------"));
  }
#endif
}

void loop() {
#if POND_MONITOR_SENSOR_TEST_AP
  s_apDns.processNextRequest();
#endif

  // Serve HTTP first so the pond page and /api/sensor stay responsive during ammonia sync.
  server.handleClient();

  maintainWiFi();

#if !POND_MONITOR_SENSOR_TEST_AP && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC && POND_MONITOR_POST_AMMONIA
  if (g_deferredAmmoniaPostAfterLatch) {
    g_deferredAmmoniaPostAfterLatch = false;
#if defined(ESP8266)
    yield();
    ESP.wdtFeed();
#endif
    postAmmoniaToBackendAfterLock();
  }
#endif

#if !POND_MONITOR_SENSOR_TEST_AP
  pondRefreshSensorCacheIfDue();
  maybeBootPostAmmoniaReading();
#  if POND_MONITOR_POST_AMMONIA && POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC
  tryPostPendingAmmoniaFromFlash();
#  endif
  tickDbSyncUi();
#endif

  server.handleClient();
  yield();
}
