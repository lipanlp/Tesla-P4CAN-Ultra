#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Smart BLE Ambient Light & Tesla CAN Sync
//
// Multi-protocol BLE GATT controller over Service 0xFFE0 / Write 0xFFE1
// (with fallback 0xFFF0 / 0xFFF3), supporting:
//   1) LED BLE / XCP / ELK (7E ... EF):
//      - Handshake : 7E 8A 55 6F 25 F3 FF 00 EF
//      - Power     : 7E 04 04 [01/00] 00 [01/00] FF 00 EF
//      - Brightness: 7E 04 01 [00..64] FF FF FF 00 EF
//      - Solid RGB : 7E 07 05 03 [R] [G] [B] 00 EF
//      - Effect    : 7E 05 03 [MODE] 03 FF FF 00 EF
//      - Speed     : 7E 04 02 [00..64] FF FF FF 00 EF
//   2) LED DMX 00/01/03 & LEDCAR-01 (7B FF ... BF):
//      - Handshake : 2A 02 A1 23 45 67 2C 00 AF
//      - Power     : 7B FF 04 [03/02] FF FF FF FF BF (+ 7B 04 04 [01/00] compat)
//      - Brightness: 7B FF 01 [(v*32)/100] [v] 00 FF FF BF
//      - Solid RGB : 7B FF 07 [R] [G] [B] 00 FF BF
//      - Effect    : 7B FF 03 [MODE] FF FF FF FF BF
//      - Speed     : 7B FF 02 [00..64] FF 00 FF FF BF
//   3) LED DMX 02/04 & LEDCAR-02 (7B ... BF compact):
//      - Power     : 7B 04 [01/00] FF FF FF FF FF BF
//      - Brightness: 7B 01 [v] 00 FF FF FF FF BF
//      - Solid RGB : 7B 07 [R] [G] [B] 00 FF FF BF
//      - Effect    : 7B 03 [MODE] FF FF FF FF FF BF
//      - Speed     : 7B 02 [00..64] 00 FF FF FF FF BF
//
// Runs on Core 0 in its own hardened 10 KB stack task (ultraAmb), starting
// only after p4NetworkAllowsBle() is true so Core 1 CAN paths are never blocked.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLEAdvertisedDevice.h>
#include <string.h>

static constexpr const char *ULTRA_AMB_NVS_NS = "ultra";
static constexpr uint8_t ULTRA_AMB_SCAN_MAX   = 10u;

enum UltraAmbProto : uint8_t {
  UAMB_PROTO_AUTO     = 0, // Auto-detect from BLE device name
  UAMB_PROTO_BLE_7E   = 1, // LED BLE / XCP / ELK (7E ... EF)
  UAMB_PROTO_DMX_7BFF = 2, // LED DMX 00/01/03 / LEDCAR-01 (7B FF ... BF)
  UAMB_PROTO_DMX_7B   = 3  // LED DMX 02/04 / LEDCAR-02 (7B ... BF)
};

enum UltraAmbConnState : uint8_t {
  UAMB_OFF = 0,
  UAMB_WAIT_NET = 1,
  UAMB_RELEASED = 2,
  UAMB_SCANNING = 3,
  UAMB_CONNECTING = 4,
  UAMB_READY = 5,
  UAMB_ERROR = 6
};

struct UltraAmbScanItem {
  char    mac[20];
  char    name[32];
  int16_t rssi;
  uint8_t addrType;
  bool    likelyLed;
};

static portMUX_TYPE uAmbMux = portMUX_INITIALIZER_UNLOCKED;

// Persisted user configuration (NVS namespace "ultra")
static bool     uAmbEnabled   = false;
static bool     uAmbPower     = true;
static uint8_t  uAmbProtoCfg  = UAMB_PROTO_AUTO;
static uint8_t  uAmbMode      = 0u;    // 0=Solid RGB, 1=Dynamic Effect
static uint8_t  uAmbR         = 0x0Eu; // Default Tesla Ice Blue #0EA5E9
static uint8_t  uAmbG         = 0xA5u;
static uint8_t  uAmbB         = 0xE9u;
static uint8_t  uAmbBri       = 70u;   // 0..100
static uint8_t  uAmbEffect    = 0x89u; // 0x88..0x8D (auto-mapped for DMX)
static uint8_t  uAmbSpeed     = 50u;   // 0..100
static bool     uAmbSyncAp    = true;  // AP / NOA color sync
static bool     uAmbSyncKd    = true;  // Kickdown / hard accel / regen sync
static bool     uAmbSyncTurn  = true;  // Turn signal / wink flash sync
static bool     uAmbSyncGear  = true;  // P welcome / R alert / D theme sync
static bool     uAmbSyncSleep = true;  // Auto-off when CAN silent > 30 s
static char     uAmbMac[20]   = "";    // Bound MAC (empty = auto-discover)
static char     uAmbName[32]  = "";
static uint8_t  uAmbAddrType  = 0u;    // 0=PUBLIC, 1=RANDOM

// Runtime state
static volatile bool     uAmbReleased         = false;
static volatile bool     uAmbScanRequested    = false;
static volatile bool     uAmbForceSync        = false;
static volatile uint32_t uAmbManualPreviewEnd = 0;     // 6 s preview grace in P-gear
static volatile uint8_t  uAmbConnState        = UAMB_OFF;
static volatile int16_t  uAmbRssi             = -127;
static volatile uint32_t uAmbTxOk             = 0;
static volatile uint32_t uAmbTxFail           = 0;
static volatile uint32_t uAmbEchoRx           = 0;
static volatile uint32_t uAmbReconnects       = 0;
static uint8_t           uAmbConsecFail       = 0;
static char              uAmbLastErr[64]      = "";
static char              uAmbActiveScene[32]  = "待机";
static uint8_t           uAmbLiveR            = 0;
static uint8_t           uAmbLiveG            = 0;
static uint8_t           uAmbLiveB            = 0;
static uint8_t           uAmbLiveBri          = 0;
static uint8_t           uAmbLiveMode         = 0;

static UltraAmbScanItem  uAmbScanList[ULTRA_AMB_SCAN_MAX]    = {};
static UltraAmbScanItem  uAmbScanScratch[ULTRA_AMB_SCAN_MAX] = {}; // BSS scratch (keeps task stack small)
static uint8_t           uAmbScanCount        = 0;

// BLE client objects owned exclusively by ultraAmbientTask
static BLEClient               *uAmbClient    = nullptr;
static BLERemoteCharacteristic *uAmbWriteChar = nullptr;
static BLERemoteCharacteristic *uAmbNtfChar   = nullptr;
static TaskHandle_t             uAmbTaskHandle = nullptr;
static volatile bool            uAmbBleDropped = false;

// Last pushed hardware state (for clean diffing & minimal BLE traffic)
struct UltraAmbDesired {
  bool    on;
  uint8_t proto;  // resolved UAMB_PROTO_BLE_7E / DMX_7BFF / DMX_7B
  uint8_t mode;   // 0=RGB, 1=Effect
  uint8_t r, g, b;
  uint8_t bri;
  uint8_t effect;
  uint8_t speed;
  char    scene[32];
};
static bool            uAmbPushedValid = false;
static UltraAmbDesired uAmbLastPushed  = {};

static void ultraAmbientNotifyCb(BLERemoteCharacteristic *, uint8_t *, size_t len, bool) {
  if (len > 0) __atomic_add_fetch(&uAmbEchoRx, 1U, __ATOMIC_RELAXED);
}

class UltraAmbClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient *) override {}
  void onDisconnect(BLEClient *) override {
    uAmbBleDropped = true;
  }
};
static UltraAmbClientCallbacks uAmbClientCb;

static void ultraAmbUpperCopy(const char *src, char *dst, size_t dstLen) {
  if (!dst || dstLen == 0) return;
  size_t n = 0;
  if (src) {
    for (; src[n] && n < dstLen - 1; ++n) {
      char c = src[n];
      dst[n] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
    }
  }
  dst[n] = '\0';
}

static bool ultraAmbIsLikelyLedName(const char *name) {
  if (!name || !name[0]) return false;
  char up[32];
  ultraAmbUpperCopy(name, up, sizeof(up));
  return strstr(up, "LED") != nullptr ||
         strstr(up, "DMX") != nullptr ||
         strstr(up, "XCP") != nullptr ||
         strstr(up, "ELK") != nullptr ||
         strstr(up, "BLEDOM") != nullptr ||
         strstr(up, "MELK") != nullptr ||
         strstr(up, "CKCP") != nullptr ||
         strstr(up, "CARLIGHT") != nullptr ||
         strstr(up, "AMBIENT") != nullptr;
}

static uint8_t ultraAmbResolveProto(uint8_t cfgProto, const char *devName) {
  if (cfgProto >= UAMB_PROTO_BLE_7E && cfgProto <= UAMB_PROTO_DMX_7B) return cfgProto;
  char up[32];
  ultraAmbUpperCopy(devName, up, sizeof(up));
  if (strstr(up, "DMX-02") || strstr(up, "DMX02") ||
      strstr(up, "DMX-04") || strstr(up, "DMX04") ||
      strstr(up, "CAR-02") || strstr(up, "CAR02")) {
    return UAMB_PROTO_DMX_7B;
  }
  if (strstr(up, "DMX") || strstr(up, "LEDCAR")) {
    return UAMB_PROTO_DMX_7BFF;
  }
  return UAMB_PROTO_BLE_7E;
}

static const char *ultraAmbProtoNameZh(uint8_t p) {
  switch (p) {
    case UAMB_PROTO_DMX_7BFF: return "LED DMX 00/03 (7B FF)";
    case UAMB_PROTO_DMX_7B:   return "LED DMX 02/04 (7B 紧凑)";
    default:                  return "LED BLE / XCP (7E)";
  }
}

static void ultraAmbientLoad() {
  Preferences p;
  if (!p.begin(ULTRA_AMB_NVS_NS, true)) return;
  const bool     en    = p.getBool("ambEn", false);
  const bool     pwr   = p.getBool("ambPwr", true);
  uint8_t        proto = p.getUChar("ambProto", UAMB_PROTO_AUTO);
  uint8_t        mode  = p.getUChar("ambMode", 0u);
  const uint32_t rgb   = p.getUInt("ambRgb", 0x000EA5E9u);
  uint8_t        bri   = p.getUChar("ambBri", 70u);
  uint8_t        eff   = p.getUChar("ambEff", 0x89u);
  uint8_t        spd   = p.getUChar("ambSpd", 50u);
  const bool     sAp   = p.getBool("ambLkAp", true);
  const bool     sKd   = p.getBool("ambLkKd", true);
  const bool     sTrn  = p.getBool("ambLkTrn", true);
  const bool     sGr   = p.getBool("ambLkGr", true);
  const bool     sSlp  = p.getBool("ambLkSlp", true);
  const uint8_t  atyp  = p.getUChar("ambATyp", 0u);
  const String   mac   = p.getString("ambMac", "");
  const String   nam   = p.getString("ambName", "");
  p.end();

  if (proto > UAMB_PROTO_DMX_7B) proto = UAMB_PROTO_AUTO;
  if (mode > 1u) mode = 0u;
  if (bri > 100u) bri = 100u;
  if (eff < 0x80u || eff > 0x9Fu) eff = 0x89u;
  if (spd > 100u) spd = 100u;

  portENTER_CRITICAL(&uAmbMux);
  uAmbEnabled   = en;
  uAmbPower     = pwr;
  uAmbProtoCfg  = proto;
  uAmbMode      = mode;
  uAmbR         = (uint8_t)((rgb >> 16) & 0xFFu);
  uAmbG         = (uint8_t)((rgb >> 8)  & 0xFFu);
  uAmbB         = (uint8_t)(rgb & 0xFFu);
  uAmbBri       = bri;
  uAmbEffect    = eff;
  uAmbSpeed     = spd;
  uAmbSyncAp    = sAp;
  uAmbSyncKd    = sKd;
  uAmbSyncTurn  = sTrn;
  uAmbSyncGear  = sGr;
  uAmbSyncSleep = sSlp;
  uAmbAddrType  = atyp ? 1u : 0u;
  strncpy(uAmbMac, mac.c_str(), sizeof(uAmbMac) - 1);
  uAmbMac[sizeof(uAmbMac) - 1] = '\0';
  strncpy(uAmbName, nam.c_str(), sizeof(uAmbName) - 1);
  uAmbName[sizeof(uAmbName) - 1] = '\0';
  portEXIT_CRITICAL(&uAmbMux);
}

static bool ultraAmbientSaveConfig() {
  bool en, pwr, sAp, sKd, sTrn, sGr, sSlp;
  uint8_t proto, mode, r, g, b, bri, eff, spd, atyp;
  char mac[20], nam[32];
  portENTER_CRITICAL(&uAmbMux);
  en    = uAmbEnabled;
  pwr   = uAmbPower;
  proto = uAmbProtoCfg;
  mode  = uAmbMode;
  r     = uAmbR; g = uAmbG; b = uAmbB;
  bri   = uAmbBri;
  eff   = uAmbEffect;
  spd   = uAmbSpeed;
  sAp   = uAmbSyncAp;
  sKd   = uAmbSyncKd;
  sTrn  = uAmbSyncTurn;
  sGr   = uAmbSyncGear;
  sSlp  = uAmbSyncSleep;
  atyp  = uAmbAddrType;
  strncpy(mac, uAmbMac, sizeof(mac)); mac[sizeof(mac) - 1] = '\0';
  strncpy(nam, uAmbName, sizeof(nam)); nam[sizeof(nam) - 1] = '\0';
  portEXIT_CRITICAL(&uAmbMux);

  Preferences p;
  if (!p.begin(ULTRA_AMB_NVS_NS, false)) return false;
  const uint32_t rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
  p.putBool("ambEn", en);
  p.putBool("ambPwr", pwr);
  p.putUChar("ambProto", proto);
  p.putUChar("ambMode", mode);
  p.putUInt("ambRgb", rgb);
  p.putUChar("ambBri", bri);
  p.putUChar("ambEff", eff);
  p.putUChar("ambSpd", spd);
  p.putBool("ambLkAp", sAp);
  p.putBool("ambLkKd", sKd);
  p.putBool("ambLkTrn", sTrn);
  p.putBool("ambLkGr", sGr);
  p.putBool("ambLkSlp", sSlp);
  p.putUChar("ambATyp", atyp);
  p.putString("ambMac", mac);
  p.putString("ambName", nam);
  p.end();
  return true;
}

static bool ultraAmbSend9(const uint8_t pkt[9]) {
  if (uAmbBleDropped || !uAmbClient || !uAmbClient->isConnected() || !uAmbWriteChar) return false;
  uint8_t buf[9];
  memcpy(buf, pkt, 9);
  const bool ok = uAmbWriteChar->writeValue(buf, 9, false);
  if (ok) {
    uAmbConsecFail = 0;
    __atomic_add_fetch(&uAmbTxOk, 1U, __ATOMIC_RELAXED);
  } else {
    __atomic_add_fetch(&uAmbTxFail, 1U, __ATOMIC_RELAXED);
    if (++uAmbConsecFail >= 2u) uAmbBleDropped = true;
  }
  return ok;
}

static void ultraAmbSendHandshake(uint8_t proto, const char *devName) {
  char up[32];
  ultraAmbUpperCopy(devName, up, sizeof(up));
  const bool isDmxOrLedBle = (proto != UAMB_PROTO_BLE_7E) ||
                             strstr(up, "LEDBLE") != nullptr ||
                             strstr(up, "LEDDMX") != nullptr ||
                             strstr(up, "LEDCAR") != nullptr;
  if (isDmxOrLedBle) {
    // Standard LED LAMP / LEDDMX / LEDBLE password+time handshake (default A1 23 45 67)
    static const uint8_t kAuth[9] = {0x2A, 0x02, 0xA1, 0x23, 0x45, 0x67, 0x2C, 0x00, 0xAF};
    vTaskDelay(pdMS_TO_TICKS(220));
    (void)ultraAmbSend9(kAuth);
    vTaskDelay(pdMS_TO_TICKS(80));
  }
  if (proto == UAMB_PROTO_BLE_7E) {
    static const uint8_t kInit7E[9] = {0x7E, 0x8A, 0x55, 0x6F, 0x25, 0xF3, 0xFF, 0x00, 0xEF};
    (void)ultraAmbSend9(kInit7E);
    vTaskDelay(pdMS_TO_TICKS(80));
    (void)ultraAmbSend9(kInit7E);
    vTaskDelay(pdMS_TO_TICKS(60));
  }
}

static bool ultraAmbCmdPower(uint8_t proto, bool on) {
  if (proto == UAMB_PROTO_DMX_7BFF) {
    const uint8_t p1[9] = {0x7B, 0xFF, 0x04, (uint8_t)(on ? 0x03 : 0x02),
                           0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    const uint8_t p2[9] = {0x7B, 0x04, 0x04, (uint8_t)(on ? 0x01 : 0x00),
                           0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    const bool ok1 = ultraAmbSend9(p1);
    vTaskDelay(pdMS_TO_TICKS(25));
    const bool ok2 = ultraAmbSend9(p2);
    return ok1 || ok2;
  }
  if (proto == UAMB_PROTO_DMX_7B) {
    const uint8_t pkt[9] = {0x7B, 0x04, (uint8_t)(on ? 0x01 : 0x00),
                            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  const uint8_t pkt[9] = {0x7E, 0x04, 0x04, (uint8_t)(on ? 0x01 : 0x00),
                          0x00, (uint8_t)(on ? 0x01 : 0x00), 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdBrightness(uint8_t proto, uint8_t pct) {
  if (pct > 100u) pct = 100u;
  if (proto == UAMB_PROTO_DMX_7BFF) {
    const uint8_t scaled = (uint8_t)(((uint16_t)pct * 32u) / 100u);
    const uint8_t pkt[9] = {0x7B, 0xFF, 0x01, scaled, pct, 0x00, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  if (proto == UAMB_PROTO_DMX_7B) {
    const uint8_t pkt[9] = {0x7B, 0x01, pct, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  const uint8_t pkt[9] = {0x7E, 0x04, 0x01, pct, 0xFF, 0xFF, 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdRgb(uint8_t proto, uint8_t r, uint8_t g, uint8_t b) {
  if (proto == UAMB_PROTO_DMX_7BFF) {
    const uint8_t pkt[9] = {0x7B, 0xFF, 0x07, r, g, b, 0x00, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  if (proto == UAMB_PROTO_DMX_7B) {
    const uint8_t pkt[9] = {0x7B, 0x07, r, g, b, 0x00, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  const uint8_t pkt[9] = {0x7E, 0x07, 0x05, 0x03, r, g, b, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdEffect(uint8_t proto, uint8_t eff) {
  if (proto == UAMB_PROTO_DMX_7BFF) {
    // Map UI effects (0x88..0x8D) cleanly to DMX built-in patterns (1..6)
    const uint8_t dmxIdx = (eff >= 0x88u && eff <= 0x9Fu) ? (uint8_t)(eff - 0x87u) : 1u;
    const uint8_t pkt[9] = {0x7B, 0xFF, 0x03, dmxIdx, 0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  if (proto == UAMB_PROTO_DMX_7B) {
    const uint8_t dmxIdx = (eff >= 0x88u && eff <= 0x9Fu) ? (uint8_t)(eff - 0x87u) : 1u;
    const uint8_t pkt[9] = {0x7B, 0x03, dmxIdx, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  const uint8_t pkt[9] = {0x7E, 0x05, 0x03, eff, 0x03, 0xFF, 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdSpeed(uint8_t proto, uint8_t pct) {
  if (pct > 100u) pct = 100u;
  if (proto == UAMB_PROTO_DMX_7BFF) {
    const uint8_t pkt[9] = {0x7B, 0xFF, 0x02, pct, 0xFF, 0x00, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  if (proto == UAMB_PROTO_DMX_7B) {
    const uint8_t pkt[9] = {0x7B, 0x02, pct, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xBF};
    return ultraAmbSend9(pkt);
  }
  const uint8_t pkt[9] = {0x7E, 0x04, 0x02, pct, 0xFF, 0xFF, 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static void ultraAmbSetErr(const char *msg) {
  portENTER_CRITICAL(&uAmbMux);
  strncpy(uAmbLastErr, msg ? msg : "", sizeof(uAmbLastErr) - 1);
  uAmbLastErr[sizeof(uAmbLastErr) - 1] = '\0';
  portEXIT_CRITICAL(&uAmbMux);
}

static void ultraAmbDisconnect() {
  uAmbWriteChar = nullptr;
  uAmbNtfChar   = nullptr;
  uAmbPushedValid = false;
  uAmbConsecFail  = 0;
  if (uAmbClient && uAmbClient->isConnected()) {
    uAmbClient->disconnect();
    vTaskDelay(pdMS_TO_TICKS(120));
  }
  uAmbBleDropped = false;
  uAmbRssi = -127;
}

static bool ultraAmbEnsureBleStack() {
  if (!p4NetworkAllowsBle()) {
    uAmbConnState = UAMB_WAIT_NET;
    return false;
  }
  if (BLEDevice::getInitialized()) return true;
  if (s3xyBluetoothMasterIsEnabled()) {
    uAmbConnState = UAMB_WAIT_NET;
    return false;
  }
  if (!BLEDevice::init("P4-CAN-Ultra")) {
    ultraAmbSetErr("BLE 协议栈初始化失败");
    uAmbConnState = UAMB_ERROR;
    return false;
  }
  BLESecurity::setForceAuthentication(false);
  return true;
}

static bool ultraAmbRunScan(bool autoBindFirst) {
  if (!ultraAmbEnsureBleStack()) return false;
  if (s3xyBluetoothMasterIsEnabled() && s3xyScanMode != S3XY_SCAN_NONE) {
    vTaskDelay(pdMS_TO_TICKS(300));
    return false;
  }
  uAmbConnState = UAMB_SCANNING;
  BLEScan *scan = BLEDevice::getScan();
  if (!scan) {
    ultraAmbSetErr("BLE 扫描器不可用");
    uAmbConnState = UAMB_ERROR;
    return false;
  }
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(80);
  scan->clearResults();
  BLEScanResults *res = scan->start(4, false);

  memset(uAmbScanScratch, 0, sizeof(uAmbScanScratch));
  uint8_t cnt = 0;

  if (res) {
    const int total = res->getCount();
    for (int i = 0; i < total; ++i) {
      BLEAdvertisedDevice dev = res->getDevice(i);
      const String addr = dev.getAddress().toString();
      if (!addr.length()) continue;
      const String nm = dev.haveName() ? dev.getName() : String("");
      const bool hasFfe0 = dev.haveServiceUUID() &&
          (dev.isAdvertisingService(BLEUUID((uint16_t)0xFFE0)) ||
           dev.isAdvertisingService(BLEUUID((uint16_t)0xFFF0)));
      const bool likely = hasFfe0 || ultraAmbIsLikelyLedName(nm.c_str());
      if (!likely && !nm.length()) continue;

      bool dup = false;
      for (uint8_t k = 0; k < cnt; ++k) {
        if (strcasecmp(uAmbScanScratch[k].mac, addr.c_str()) == 0) { dup = true; break; }
      }
      if (dup) continue;

      uint8_t slot = cnt;
      if (cnt < ULTRA_AMB_SCAN_MAX) {
        cnt++;
      } else if (likely) {
        slot = ULTRA_AMB_SCAN_MAX;
        for (uint8_t k = 0; k < cnt; ++k) {
          if (!uAmbScanScratch[k].likelyLed) { slot = k; break; }
        }
        if (slot >= ULTRA_AMB_SCAN_MAX) continue;
      } else {
        continue;
      }

      strncpy(uAmbScanScratch[slot].mac, addr.c_str(), sizeof(uAmbScanScratch[slot].mac) - 1);
      uAmbScanScratch[slot].mac[sizeof(uAmbScanScratch[slot].mac) - 1] = '\0';
      strncpy(uAmbScanScratch[slot].name, nm.length() ? nm.c_str() : "BLE-LED", sizeof(uAmbScanScratch[slot].name) - 1);
      uAmbScanScratch[slot].name[sizeof(uAmbScanScratch[slot].name) - 1] = '\0';
      uAmbScanScratch[slot].rssi = (int16_t)dev.getRSSI();
      uAmbScanScratch[slot].addrType = (uint8_t)dev.getAddressType();
      uAmbScanScratch[slot].likelyLed = likely;
    }
  }
  scan->clearResults();

  for (uint8_t i = 0; i < cnt; ++i) {
    for (uint8_t j = i + 1; j < cnt; ++j) {
      const bool swap = (!uAmbScanScratch[i].likelyLed && uAmbScanScratch[j].likelyLed) ||
                        (uAmbScanScratch[i].likelyLed == uAmbScanScratch[j].likelyLed &&
                         uAmbScanScratch[j].rssi > uAmbScanScratch[i].rssi);
      if (swap) {
        UltraAmbScanItem tmp = uAmbScanScratch[i];
        uAmbScanScratch[i] = uAmbScanScratch[j];
        uAmbScanScratch[j] = tmp;
      }
    }
  }
  const int bestIdx = (cnt > 0 && uAmbScanScratch[0].likelyLed) ? 0 : -1;

  portENTER_CRITICAL(&uAmbMux);
  uAmbScanCount = cnt;
  memcpy(uAmbScanList, uAmbScanScratch, sizeof(uAmbScanList));
  if (autoBindFirst && bestIdx >= 0 && uAmbMac[0] == '\0') {
    strncpy(uAmbMac, uAmbScanScratch[bestIdx].mac, sizeof(uAmbMac) - 1);
    uAmbMac[sizeof(uAmbMac) - 1] = '\0';
    strncpy(uAmbName, uAmbScanScratch[bestIdx].name, sizeof(uAmbName) - 1);
    uAmbName[sizeof(uAmbName) - 1] = '\0';
    uAmbAddrType = uAmbScanScratch[bestIdx].addrType ? 1u : 0u;
  }
  portEXIT_CRITICAL(&uAmbMux);

  if (autoBindFirst && bestIdx >= 0) {
    (void)ultraAmbientSaveConfig();
  }
  return cnt > 0;
}

static bool ultraAmbConnectBound() {
  if (!ultraAmbEnsureBleStack()) return false;

  char mac[20] = {}, nam[32] = {};
  uint8_t addrType = 0, protoCfg = UAMB_PROTO_AUTO;
  portENTER_CRITICAL(&uAmbMux);
  strncpy(mac, uAmbMac, sizeof(mac) - 1);
  strncpy(nam, uAmbName, sizeof(nam) - 1);
  addrType = uAmbAddrType;
  protoCfg = uAmbProtoCfg;
  portEXIT_CRITICAL(&uAmbMux);

  if (!mac[0]) {
    if (!ultraAmbRunScan(true)) {
      ultraAmbSetErr("未扫描到 LED / DMX 氛围灯");
      uAmbConnState = UAMB_ERROR;
      return false;
    }
    portENTER_CRITICAL(&uAmbMux);
    strncpy(mac, uAmbMac, sizeof(mac) - 1);
    strncpy(nam, uAmbName, sizeof(nam) - 1);
    addrType = uAmbAddrType;
    protoCfg = uAmbProtoCfg;
    portEXIT_CRITICAL(&uAmbMux);
    if (!mac[0]) {
      ultraAmbSetErr("附近未发现 LED/DMX/FFE0 氛围灯，请点击扫描手动选择");
      uAmbConnState = UAMB_ERROR;
      return false;
    }
  }

  uAmbConnState = UAMB_CONNECTING;
  ultraAmbSetErr("");

  if (!uAmbClient) {
    uAmbClient = BLEDevice::createClient();
    if (!uAmbClient) {
      ultraAmbSetErr("创建 BLE 客户端失败");
      uAmbConnState = UAMB_ERROR;
      return false;
    }
    uAmbClient->setClientCallbacks(&uAmbClientCb);
  }
  if (uAmbClient->isConnected()) {
    uAmbClient->disconnect();
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  uAmbBleDropped = false;
  uAmbConsecFail = 0;

  BLESecurity::setForceAuthentication(false);
  const bool connOk = uAmbClient->connect(BLEAddress(mac, addrType), addrType);
  if (!connOk || uAmbBleDropped || !uAmbClient->isConnected()) {
    ultraAmbSetErr("连接氛围灯超时，请确认车内灯盒已通电且未被手机占用");
    ultraAmbDisconnect();
    uAmbConnState = UAMB_ERROR;
    return false;
  }

  vTaskDelay(pdMS_TO_TICKS(80));
  if (uAmbBleDropped || !uAmbClient->isConnected()) {
    ultraAmbDisconnect();
    uAmbConnState = UAMB_ERROR;
    return false;
  }
  uAmbRssi = (int16_t)uAmbClient->getRssi();

  // Primary XCP / LEDBLE / LEDDMX service: 0xFFE0 -> Write 0xFFE1, Notify 0xFFE2
  BLERemoteService *svc = uAmbClient->getService(BLEUUID((uint16_t)0xFFE0));
  BLERemoteCharacteristic *wr  = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFE1)) : nullptr;
  BLERemoteCharacteristic *ntf = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFE2)) : nullptr;

  // Fallback for generic ELK-BLEDOM 0xFFF0 -> Write 0xFFF3
  if (!wr && !uAmbBleDropped && uAmbClient->isConnected()) {
    svc = uAmbClient->getService(BLEUUID((uint16_t)0xFFF0));
    wr  = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFF3)) : nullptr;
    ntf = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFF4)) : nullptr;
  }

  if (!wr || uAmbBleDropped || !uAmbClient->isConnected()) {
    ultraAmbSetErr("未找到 FFE0/FFE1 写入特征");
    ultraAmbDisconnect();
    uAmbConnState = UAMB_ERROR;
    return false;
  }

  uAmbWriteChar = wr;
  uAmbNtfChar   = ntf;
  if (ntf && ntf->canNotify() && !uAmbBleDropped && uAmbClient->isConnected()) {
    ntf->registerForNotify(ultraAmbientNotifyCb);
    vTaskDelay(pdMS_TO_TICKS(60));
  }

  const uint8_t activeProto = ultraAmbResolveProto(protoCfg, nam);
  ultraAmbSendHandshake(activeProto, nam);
  if (uAmbBleDropped || !uAmbClient->isConnected()) {
    ultraAmbDisconnect();
    uAmbConnState = UAMB_ERROR;
    return false;
  }

  uAmbPushedValid = false;
  uAmbForceSync   = true;
  uAmbReconnects++;
  uAmbConnState   = UAMB_READY;
  ultraAmbSetErr("");
  return true;
}

static UltraAmbDesired ultraAmbComputeDesired(uint32_t now) {
  UltraAmbDesired d{};
  bool pwr, sAp, sKd, sTrn, sGr, sSlp;
  uint8_t protoCfg, baseMode, baseR, baseG, baseB, baseBri, baseEff, baseSpd;
  uint32_t previewEnd;
  char nam[32] = {};

  portENTER_CRITICAL(&uAmbMux);
  pwr        = uAmbPower;
  protoCfg   = uAmbProtoCfg;
  baseMode   = uAmbMode;
  baseR      = uAmbR; baseG = uAmbG; baseB = uAmbB;
  baseBri    = uAmbBri;
  baseEff    = uAmbEffect;
  baseSpd    = uAmbSpeed;
  sAp        = uAmbSyncAp;
  sKd        = uAmbSyncKd;
  sTrn       = uAmbSyncTurn;
  sGr        = uAmbSyncGear;
  sSlp       = uAmbSyncSleep;
  previewEnd = uAmbManualPreviewEnd;
  strncpy(nam, uAmbName, sizeof(nam) - 1);
  portEXIT_CRITICAL(&uAmbMux);

  d.on     = pwr;
  d.proto  = ultraAmbResolveProto(protoCfg, nam);
  d.mode   = baseMode;
  d.r      = baseR; d.g = baseG; d.b = baseB;
  d.bri    = baseBri;
  d.effect = baseEff;
  d.speed  = baseSpd;
  strncpy(d.scene, baseMode == 1u ? "自定义流光" : "自定义纯色", sizeof(d.scene) - 1);

  if (!pwr) {
    d.on = false;
    d.bri = 0;
    strncpy(d.scene, "手动关闭", sizeof(d.scene) - 1);
    return d;
  }

  if (previewEnd != 0u && (int32_t)(previewEnd - now) > 0) {
    strncpy(d.scene, baseMode == 1u ? "调光预览 · 流光" : "调光预览 · 纯色", sizeof(d.scene) - 1);
    return d;
  }

  const uint32_t lastCan = lastCanFrameMs;
  if (sSlp && lastCan != 0u && (uint32_t)(now - lastCan) > 30000u) {
    d.on = false;
    d.bri = 0;
    strncpy(d.scene, "车辆休眠自动熄灯", sizeof(d.scene) - 1);
    return d;
  }

  bool turnFresh = false;
  const uint8_t turnDir = ultraHudTurnDirLive(now, turnFresh);
  const bool winkActive = uWinkRunning;

  portENTER_CRITICAL(&ultraDrvMux);
  const uint8_t gear  = uKdGear;       // 1=P, 2=R, 3=N, 4=D
  const uint8_t pedal = uKdPedalPct;
  const bool kdAct    = uKdActive;
  const bool boostOn  = uBoostOn;
  portEXIT_CRITICAL(&ultraDrvMux);

  portENTER_CRITICAL(&stateMux);
  const bool apAct    = gateAPActive;
  const uint8_t dasSt = dasAutopilotState4;
  const bool dasValid = dasAutopilotStateValid;
  portEXIT_CRITICAL(&stateMux);

  portENTER_CRITICAL(&ultraBattMux);
  const double pwrKw  = uBatt132Seen ? ((uBattVoltMv / 1000.0) * (uBattCurrMa / 1000.0) / 1000.0) : 0.0;
  portEXIT_CRITICAL(&ultraBattMux);

  if (sTrn && (turnDir != 0u || winkActive)) {
    const bool pulseHi = ((now / 380u) & 1u) == 0u;
    d.mode = 0u;
    if (pulseHi) {
      d.r = 0x10u; d.g = 0xFFu; d.b = 0x40u;
      d.bri = (baseBri < 45u) ? 55u : baseBri;
    } else {
      d.r = 0x04u; d.g = 0x40u; d.b = 0x12u;
      d.bri = (baseBri > 25u) ? (uint8_t)(baseBri / 3u) : 12u;
    }
    strncpy(d.scene, winkActive ? "眨眼致谢闪绿" : (turnDir == 3u ? "双闪警示" : turnDir == 1u ? "左转向联动" : "右转向联动"), sizeof(d.scene) - 1);
    return d;
  }

  if (sGr && gear == 2u) {
    d.mode = 0u;
    d.r = 0xFFu; d.g = 0x55u; d.b = 0x00u;
    strncpy(d.scene, "R 挡倒车警戒橙", sizeof(d.scene) - 1);
    return d;
  }

  if (sKd && (kdAct || boostOn || (gear == 4u && pedal >= 68u))) {
    d.mode = 0u;
    d.r = 0xFFu; d.g = 0x10u; d.b = 0x00u;
    d.bri = (baseBri < 70u) ? 85u : baseBri;
    strncpy(d.scene, kdAct ? "地板电战斗红" : boostOn ? "狂暴赛道红" : "急加速烈焰红", sizeof(d.scene) - 1);
    return d;
  }
  if (sKd && gear == 4u && pwrKw > 18.0) {
    d.mode = 0u;
    d.r = 0x00u; d.g = 0xE6u; d.b = 0x76u;
    strncpy(d.scene, "强动能回收翡翠绿", sizeof(d.scene) - 1);
    return d;
  }

  if (sAp && apAct) {
    d.mode = 0u;
    if (dasValid && dasSt >= 5u) {
      d.r = 0x00u; d.g = 0xF5u; d.b = 0xD4u;
      strncpy(d.scene, "NOA 科技青", sizeof(d.scene) - 1);
    } else {
      d.r = 0x00u; d.g = 0xA8u; d.b = 0xFFu;
      strncpy(d.scene, "AP 冰蓝色", sizeof(d.scene) - 1);
    }
    return d;
  }

  if (sGr && gear == 1u) {
    d.mode = 0u;
    d.r = 0xFFu; d.g = 0xD2u; d.b = 0x9Au;
    d.bri = (baseBri > 60u) ? 60u : baseBri;
    strncpy(d.scene, "P 挡暖白迎宾", sizeof(d.scene) - 1);
    return d;
  }

  return d;
}

static void ultraAmbPushIfChanged(const UltraAmbDesired &want) {
  const bool protoChanged = uAmbPushedValid && (want.proto != uAmbLastPushed.proto);
  const bool force = uAmbForceSync || !uAmbPushedValid || protoChanged;
  uAmbForceSync = false;

  if (!want.on) {
    if (force || uAmbLastPushed.on) {
      if (want.proto == UAMB_PROTO_BLE_7E) {
        (void)ultraAmbCmdBrightness(want.proto, 0u);
        vTaskDelay(pdMS_TO_TICKS(30));
      }
      (void)ultraAmbCmdPower(want.proto, false);
    }
  } else {
    if (force || !uAmbLastPushed.on) {
      (void)ultraAmbCmdPower(want.proto, true);
      vTaskDelay(pdMS_TO_TICKS(35));
    }
    if (force || !uAmbPushedValid || want.bri != uAmbLastPushed.bri || !uAmbLastPushed.on) {
      (void)ultraAmbCmdBrightness(want.proto, want.bri);
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    if (want.mode == 0u) {
      if (force || !uAmbPushedValid || uAmbLastPushed.mode != 0u ||
          want.r != uAmbLastPushed.r || want.g != uAmbLastPushed.g || want.b != uAmbLastPushed.b) {
        (void)ultraAmbCmdRgb(want.proto, want.r, want.g, want.b);
      }
    } else {
      if (force || !uAmbPushedValid || uAmbLastPushed.mode != 1u || want.effect != uAmbLastPushed.effect) {
        (void)ultraAmbCmdEffect(want.proto, want.effect);
        vTaskDelay(pdMS_TO_TICKS(30));
      }
      if (force || !uAmbPushedValid || uAmbLastPushed.mode != 1u || want.speed != uAmbLastPushed.speed) {
        (void)ultraAmbCmdSpeed(want.proto, want.speed);
      }
    }
  }

  uAmbLastPushed  = want;
  uAmbPushedValid = true;

  portENTER_CRITICAL(&uAmbMux);
  uAmbLiveR    = want.on ? want.r : 0u;
  uAmbLiveG    = want.on ? want.g : 0u;
  uAmbLiveB    = want.on ? want.b : 0u;
  uAmbLiveBri  = want.on ? want.bri : 0u;
  uAmbLiveMode = want.mode;
  strncpy(uAmbActiveScene, want.scene, sizeof(uAmbActiveScene) - 1);
  uAmbActiveScene[sizeof(uAmbActiveScene) - 1] = '\0';
  portEXIT_CRITICAL(&uAmbMux);
}

static void ultraAmbientTask(void *) {
  uint32_t nextRetryMs = 0;
  uint32_t retryBackoffMs = 3000u;
  uint32_t lastPushMs = 0;

  for (;;) {
    const uint32_t now = (uint32_t)millis();

    if (uAmbScanRequested) {
      uAmbScanRequested = false;
      const bool wasConn = (uAmbClient && uAmbClient->isConnected());
      if (wasConn) ultraAmbDisconnect();
      (void)ultraAmbRunScan(false);
      nextRetryMs = now + 500u;
      continue;
    }

    portENTER_CRITICAL(&uAmbMux);
    const bool enabled  = uAmbEnabled;
    const bool released = uAmbReleased;
    portEXIT_CRITICAL(&uAmbMux);

    if (!enabled || released) {
      if (uAmbClient && uAmbClient->isConnected()) {
        ultraAmbDisconnect();
      }
      uAmbConnState = released ? UAMB_RELEASED : UAMB_OFF;
      portENTER_CRITICAL(&uAmbMux);
      strncpy(uAmbActiveScene, released ? "已释放蓝牙（可供小程序连接）" : "未启用", sizeof(uAmbActiveScene) - 1);
      portEXIT_CRITICAL(&uAmbMux);
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }

    if (uAmbBleDropped || (uAmbClient && !uAmbClient->isConnected() && uAmbConnState == UAMB_READY)) {
      ultraAmbDisconnect();
      uAmbConnState = UAMB_ERROR;
      ultraAmbSetErr("蓝牙连接已断开，自动重连中…");
      nextRetryMs = now + 2000u;
    }

    if (!uAmbClient || !uAmbClient->isConnected() || !uAmbWriteChar) {
      if ((int32_t)(now - nextRetryMs) >= 0) {
        if (ultraAmbConnectBound()) {
          retryBackoffMs = 3000u;
          lastPushMs = 0;
        } else {
          nextRetryMs = (uint32_t)millis() + retryBackoffMs;
          if (retryBackoffMs < 12000u) retryBackoffMs += 3000u;
        }
      }
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    if ((uint32_t)(now - lastPushMs) >= 120u || uAmbForceSync) {
      lastPushMs = now;
      const UltraAmbDesired desired = ultraAmbComputeDesired(now);
      ultraAmbPushIfChanged(desired);
    }

    vTaskDelay(pdMS_TO_TICKS(60));
  }
}

static void ultraAmbientStartTask() {
  if (!uAmbTaskHandle) {
    // 10 KB stack gives generous headroom for RISC-V ESP-Hosted BLE scan/connect + NVS.
    (void)xTaskCreatePinnedToCore(ultraAmbientTask, "ultraAmb", 10240, nullptr, 1, &uAmbTaskHandle, 0);
  }
}

static const char *ultraAmbStateZh(uint8_t st) {
  switch (st) {
    case UAMB_OFF:        return "已关闭";
    case UAMB_WAIT_NET:   return "等待无线就绪";
    case UAMB_RELEASED:   return "已临时释放蓝牙";
    case UAMB_SCANNING:   return "正在扫描附近氛围灯…";
    case UAMB_CONNECTING: return "正在连接氛围灯…";
    case UAMB_READY:      return "已连接";
    case UAMB_ERROR:      return "待重连";
    default:              return "未知";
  }
}

static String ultraAmbientStatsJson() {
  bool en, pwr, rel, sAp, sKd, sTrn, sGr, sSlp;
  uint8_t protoCfg, mode, r, g, b, bri, eff, spd, atyp, st, liveR, liveG, liveB, liveBri, liveMode, scanCnt;
  int16_t rssi;
  char mac[20], nam[32], err[64], scene[32];
  UltraAmbScanItem list[ULTRA_AMB_SCAN_MAX];

  portENTER_CRITICAL(&uAmbMux);
  en       = uAmbEnabled;
  pwr      = uAmbPower;
  rel      = uAmbReleased;
  protoCfg = uAmbProtoCfg;
  mode     = uAmbMode;
  r        = uAmbR; g = uAmbG; b = uAmbB;
  bri      = uAmbBri;
  eff      = uAmbEffect;
  spd      = uAmbSpeed;
  sAp      = uAmbSyncAp;
  sKd      = uAmbSyncKd;
  sTrn     = uAmbSyncTurn;
  sGr      = uAmbSyncGear;
  sSlp     = uAmbSyncSleep;
  atyp     = uAmbAddrType;
  st       = uAmbConnState;
  rssi     = uAmbRssi;
  liveR    = uAmbLiveR; liveG = uAmbLiveG; liveB = uAmbLiveB;
  liveBri  = uAmbLiveBri; liveMode = uAmbLiveMode;
  strncpy(mac, uAmbMac, sizeof(mac)); mac[sizeof(mac) - 1] = '\0';
  strncpy(nam, uAmbName, sizeof(nam)); nam[sizeof(nam) - 1] = '\0';
  strncpy(err, uAmbLastErr, sizeof(err)); err[sizeof(err) - 1] = '\0';
  strncpy(scene, uAmbActiveScene, sizeof(scene)); scene[sizeof(scene) - 1] = '\0';
  scanCnt  = uAmbScanCount;
  if (scanCnt > ULTRA_AMB_SCAN_MAX) scanCnt = ULTRA_AMB_SCAN_MAX;
  memcpy(list, uAmbScanList, scanCnt * sizeof(UltraAmbScanItem));
  portEXIT_CRITICAL(&uAmbMux);

  const uint8_t activeProto = ultraAmbResolveProto(protoCfg, nam);
  char hexRgb[8], hexLive[8];
  snprintf(hexRgb, sizeof(hexRgb), "#%02X%02X%02X", r, g, b);
  snprintf(hexLive, sizeof(hexLive), "#%02X%02X%02X", liveR, liveG, liveB);

  String j;
  j.reserve(1150);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.boolean("enabled", en);
  jw.boolean("power", pwr);
  jw.boolean("released", rel);
  jw.boolean("connected", st == UAMB_READY);
  jw.u32("stateCode", st);
  jw.string("state", ultraAmbStateZh(st));
  jw.u32("proto", protoCfg);
  jw.u32("activeProto", activeProto);
  jw.string("activeProtoName", ultraAmbProtoNameZh(activeProto));
  jw.string("mac", mac);
  jw.string("name", s3xyJsonEscape(nam));
  jw.u32("addrType", atyp);
  jw.i32("rssi", rssi);
  jw.u32("mode", mode);
  jw.string("colorHex", hexRgb);
  jw.u32("bri", bri);
  jw.u32("effect", eff);
  jw.u32("speed", spd);
  jw.boolean("syncAp", sAp);
  jw.boolean("syncKd", sKd);
  jw.boolean("syncTurn", sTrn);
  jw.boolean("syncGear", sGr);
  jw.boolean("syncSleep", sSlp);
  jw.string("scene", scene);
  jw.string("liveHex", hexLive);
  jw.u32("liveBri", liveBri);
  jw.u32("liveMode", liveMode);
  jw.u32("txOk", __atomic_load_n(&uAmbTxOk, __ATOMIC_RELAXED));
  jw.u32("txFail", __atomic_load_n(&uAmbTxFail, __ATOMIC_RELAXED));
  jw.u32("echoRx", __atomic_load_n(&uAmbEchoRx, __ATOMIC_RELAXED));
  jw.u32("reconnects", uAmbReconnects);
  jw.string("error", s3xyJsonEscape(err));
  jw.beginArray("scan");
  for (uint8_t i = 0; i < scanCnt; ++i) {
    if (i) j += ',';
    JsonWriterArduino dw(j);
    dw.string("mac", list[i].mac);
    dw.string("name", s3xyJsonEscape(list[i].name));
    dw.i32("rssi", list[i].rssi);
    dw.u32("addrType", list[i].addrType);
    dw.boolean("likely", list[i].likelyLed);
    dw.finish();
  }
  jw.endArray();
  jw.finish();
  return j;
}
