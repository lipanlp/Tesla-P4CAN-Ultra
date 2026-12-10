#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Smart BLE Ambient Light & Tesla CAN Sync
//
// Controls 9-byte 0x7E..0xEF BLE ambient light controllers (verified on
// XCP / LED-220302 over Service 0xFFE0, Write 0xFFE1, Notify 0xFFE2;
// with automatic fallback to 0xFFF0 / 0xFFF3):
//   - Handshake : 7E 8A 55 6F 25 F3 FF 00 EF
//   - Brightness: 7E 04 01 [00..64] FF FF FF 00 EF
//   - Solid RGB : 7E 07 05 03 [R] [G] [B] 00 EF
//   - Effect    : 7E 05 03 [MODE] 03 FF FF 00 EF (0x87..0x9C)
//   - Speed     : 7E 04 02 [00..64] FF FF FF 00 EF
//   - Power     : 7E 04 04 [01/00] 00 [01/00] FF 00 EF (+ bri=0 on off)
//
// Runs on Core 0 in its own lightweight task (ultraAmb), starting only
// after p4NetworkAllowsBle() is true so ESP-Hosted Wi-Fi/BLE transport
// stays rock-solid and CAN RX/TX hot paths on Core 1 are never blocked.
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
static uint8_t  uAmbMode      = 0u;    // 0=Solid RGB, 1=Dynamic Effect
static uint8_t  uAmbR         = 0x0Eu; // Default Tesla Ice Blue #0EA5E9
static uint8_t  uAmbG         = 0xA5u;
static uint8_t  uAmbB         = 0xE9u;
static uint8_t  uAmbBri       = 70u;   // 0..100
static uint8_t  uAmbEffect    = 0x89u; // 0x87..0x9C (captured 0x88..0x8D)
static uint8_t  uAmbSpeed     = 50u;   // 0..100
static bool     uAmbSyncAp    = true;  // AP / NOA color sync
static bool     uAmbSyncKd    = true;  // Kickdown / hard accel / regen sync
static bool     uAmbSyncTurn  = true;  // Turn signal / wink flash sync
static bool     uAmbSyncGear  = true;  // P welcome / R alert / D theme sync
static bool     uAmbSyncSleep = true;  // Auto-off when CAN silent > 30 s
static char     uAmbMac[20]   = "";    // Bound MAC (empty = auto-discover LED-*)
static char     uAmbName[32]  = "";
static uint8_t  uAmbAddrType  = 0u;    // 0=PUBLIC, 1=RANDOM

// Runtime state
static volatile bool     uAmbReleased         = false; // Temporary release for phone app
static volatile bool     uAmbScanRequested    = false;
static volatile bool     uAmbForceSync        = false;
static volatile uint32_t uAmbManualPreviewEnd = 0;     // 6 s preview grace in P-gear
static volatile uint8_t  uAmbConnState        = UAMB_OFF;
static volatile int16_t  uAmbRssi             = -127;
static volatile uint32_t uAmbTxOk             = 0;
static volatile uint32_t uAmbTxFail           = 0;
static volatile uint32_t uAmbEchoRx           = 0;
static volatile uint32_t uAmbReconnects       = 0;
static char              uAmbLastErr[64]      = "";
static char              uAmbActiveScene[32]  = "待机";
static uint8_t           uAmbLiveR            = 0;
static uint8_t           uAmbLiveG            = 0;
static uint8_t           uAmbLiveB            = 0;
static uint8_t           uAmbLiveBri          = 0;
static uint8_t           uAmbLiveMode         = 0;

static UltraAmbScanItem  uAmbScanList[ULTRA_AMB_SCAN_MAX] = {};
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

static bool ultraAmbIsLikelyLedName(const char *name) {
  if (!name || !name[0]) return false;
  char up[32];
  size_t n = 0;
  for (; name[n] && n < sizeof(up) - 1; ++n) {
    char c = name[n];
    up[n] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
  }
  up[n] = '\0';
  return strstr(up, "LED") != nullptr ||
         strstr(up, "XCP") != nullptr ||
         strstr(up, "ELK") != nullptr ||
         strstr(up, "BLEDOM") != nullptr ||
         strstr(up, "MELK") != nullptr ||
         strstr(up, "CKCP") != nullptr ||
         strstr(up, "CARLIGHT") != nullptr ||
         strstr(up, "AMBIENT") != nullptr;
}

static void ultraAmbientLoad() {
  Preferences p;
  if (!p.begin(ULTRA_AMB_NVS_NS, true)) return;
  const bool    en   = p.getBool("ambEn", false);
  const bool    pwr  = p.getBool("ambPwr", true);
  uint8_t       mode = p.getUChar("ambMode", 0u);
  const uint32_t rgb = p.getUInt("ambRgb", 0x000EA5E9u);
  uint8_t       bri  = p.getUChar("ambBri", 70u);
  uint8_t       eff  = p.getUChar("ambEff", 0x89u);
  uint8_t       spd  = p.getUChar("ambSpd", 50u);
  const bool    sAp  = p.getBool("ambLkAp", true);
  const bool    sKd  = p.getBool("ambLkKd", true);
  const bool    sTrn = p.getBool("ambLkTrn", true);
  const bool    sGr  = p.getBool("ambLkGr", true);
  const bool    sSlp = p.getBool("ambLkSlp", true);
  const uint8_t atyp = p.getUChar("ambATyp", 0u);
  const String  mac  = p.getString("ambMac", "");
  const String  nam  = p.getString("ambName", "");
  p.end();

  if (mode > 1u) mode = 0u;
  if (bri > 100u) bri = 100u;
  if (eff < 0x80u || eff > 0x9Fu) eff = 0x89u;
  if (spd > 100u) spd = 100u;

  portENTER_CRITICAL(&uAmbMux);
  uAmbEnabled   = en;
  uAmbPower     = pwr;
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
  uint8_t mode, r, g, b, bri, eff, spd, atyp;
  char mac[20], nam[32];
  portENTER_CRITICAL(&uAmbMux);
  en   = uAmbEnabled;
  pwr  = uAmbPower;
  mode = uAmbMode;
  r    = uAmbR; g = uAmbG; b = uAmbB;
  bri  = uAmbBri;
  eff  = uAmbEffect;
  spd  = uAmbSpeed;
  sAp  = uAmbSyncAp;
  sKd  = uAmbSyncKd;
  sTrn = uAmbSyncTurn;
  sGr  = uAmbSyncGear;
  sSlp = uAmbSyncSleep;
  atyp = uAmbAddrType;
  strncpy(mac, uAmbMac, sizeof(mac)); mac[sizeof(mac) - 1] = '\0';
  strncpy(nam, uAmbName, sizeof(nam)); nam[sizeof(nam) - 1] = '\0';
  portEXIT_CRITICAL(&uAmbMux);

  Preferences p;
  if (!p.begin(ULTRA_AMB_NVS_NS, false)) return false;
  const uint32_t rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
  p.putBool("ambEn", en);
  p.putBool("ambPwr", pwr);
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
  if (!uAmbClient || !uAmbClient->isConnected() || !uAmbWriteChar) return false;
  uint8_t buf[9];
  memcpy(buf, pkt, 9);
  const bool ok = uAmbWriteChar->writeValue(buf, 9, false); // Write Without Response
  if (ok) __atomic_add_fetch(&uAmbTxOk, 1U, __ATOMIC_RELAXED);
  else    __atomic_add_fetch(&uAmbTxFail, 1U, __ATOMIC_RELAXED);
  return ok;
}

static bool ultraAmbCmdHandshake() {
  static const uint8_t kInit[9] = {0x7E, 0x8A, 0x55, 0x6F, 0x25, 0xF3, 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(kInit);
}

static bool ultraAmbCmdPower(bool on) {
  const uint8_t pkt[9] = {0x7E, 0x04, 0x04, (uint8_t)(on ? 0x01 : 0x00),
                          0x00, (uint8_t)(on ? 0x01 : 0x00), 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdBrightness(uint8_t pct) {
  if (pct > 100u) pct = 100u;
  const uint8_t pkt[9] = {0x7E, 0x04, 0x01, pct, 0xFF, 0xFF, 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdRgb(uint8_t r, uint8_t g, uint8_t b) {
  const uint8_t pkt[9] = {0x7E, 0x07, 0x05, 0x03, r, g, b, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdEffect(uint8_t eff) {
  const uint8_t pkt[9] = {0x7E, 0x05, 0x03, eff, 0x03, 0xFF, 0xFF, 0x00, 0xEF};
  return ultraAmbSend9(pkt);
}

static bool ultraAmbCmdSpeed(uint8_t pct) {
  if (pct > 100u) pct = 100u;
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
  // If S3XY Bluetooth Master is enabled, let s3xyMapperTask own BLEDevice::init().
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
  // Avoid scan collision if S3XY is actively scanning.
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

  UltraAmbScanItem found[ULTRA_AMB_SCAN_MAX] = {};
  uint8_t cnt = 0;
  int bestIdx = -1;
  int bestRssi = -999;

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
      // Keep likely LED devices first, plus other named devices up to cap.
      if (!likely && !nm.length()) continue;

      bool dup = false;
      for (uint8_t k = 0; k < cnt; ++k) {
        if (strcasecmp(found[k].mac, addr.c_str()) == 0) { dup = true; break; }
      }
      if (dup) continue;

      uint8_t slot = cnt;
      if (cnt < ULTRA_AMB_SCAN_MAX) {
        cnt++;
      } else if (likely) {
        // Evict a non-likely entry if full.
        slot = ULTRA_AMB_SCAN_MAX;
        for (uint8_t k = 0; k < cnt; ++k) {
          if (!found[k].likelyLed) { slot = k; break; }
        }
        if (slot >= ULTRA_AMB_SCAN_MAX) continue;
      } else {
        continue;
      }

      strncpy(found[slot].mac, addr.c_str(), sizeof(found[slot].mac) - 1);
      found[slot].mac[sizeof(found[slot].mac) - 1] = '\0';
      strncpy(found[slot].name, nm.length() ? nm.c_str() : "BLE-LED", sizeof(found[slot].name) - 1);
      found[slot].name[sizeof(found[slot].name) - 1] = '\0';
      found[slot].rssi = (int16_t)dev.getRSSI();
      found[slot].addrType = (uint8_t)dev.getAddressType();
      found[slot].likelyLed = likely;

      if (likely && found[slot].rssi > bestRssi) {
        bestRssi = found[slot].rssi;
        bestIdx = (int)slot;
      }
    }
  }
  scan->clearResults();

  // Sort likely LED devices to the top, then by stronger RSSI.
  for (uint8_t i = 0; i < cnt; ++i) {
    for (uint8_t j = i + 1; j < cnt; ++j) {
      const bool swap = (!found[i].likelyLed && found[j].likelyLed) ||
                        (found[i].likelyLed == found[j].likelyLed && found[j].rssi > found[i].rssi);
      if (swap) {
        UltraAmbScanItem tmp = found[i];
        found[i] = found[j];
        found[j] = tmp;
      }
    }
  }
  // Re-evaluate bestIdx after sort
  bestIdx = (cnt > 0 && found[0].likelyLed) ? 0 : -1;

  portENTER_CRITICAL(&uAmbMux);
  uAmbScanCount = cnt;
  memcpy(uAmbScanList, found, sizeof(found));
  if (autoBindFirst && bestIdx >= 0 && uAmbMac[0] == '\0') {
    strncpy(uAmbMac, found[bestIdx].mac, sizeof(uAmbMac) - 1);
    uAmbMac[sizeof(uAmbMac) - 1] = '\0';
    strncpy(uAmbName, found[bestIdx].name, sizeof(uAmbName) - 1);
    uAmbName[sizeof(uAmbName) - 1] = '\0';
    uAmbAddrType = found[bestIdx].addrType ? 1u : 0u;
  }
  portEXIT_CRITICAL(&uAmbMux);

  if (autoBindFirst && bestIdx >= 0) {
    (void)ultraAmbientSaveConfig();
  }
  return cnt > 0;
}

static bool ultraAmbConnectBound() {
  if (!ultraAmbEnsureBleStack()) return false;

  char mac[20] = {};
  uint8_t addrType = 0;
  portENTER_CRITICAL(&uAmbMux);
  strncpy(mac, uAmbMac, sizeof(mac) - 1);
  addrType = uAmbAddrType;
  portEXIT_CRITICAL(&uAmbMux);

  if (!mac[0]) {
    if (!ultraAmbRunScan(true)) {
      ultraAmbSetErr("未扫描到 LED-/XCP 氛围灯");
      uAmbConnState = UAMB_ERROR;
      return false;
    }
    portENTER_CRITICAL(&uAmbMux);
    strncpy(mac, uAmbMac, sizeof(mac) - 1);
    addrType = uAmbAddrType;
    portEXIT_CRITICAL(&uAmbMux);
    if (!mac[0]) {
      ultraAmbSetErr("附近未发现 LED/FFE0 氛围灯，请点击扫描手动选择");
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

  BLESecurity::setForceAuthentication(false);
  const bool connOk = uAmbClient->connect(BLEAddress(mac, addrType), addrType);
  if (!connOk || !uAmbClient->isConnected()) {
    ultraAmbSetErr("连接氛围灯超时，请确认车内灯盒已通电且未被手机占用");
    uAmbConnState = UAMB_ERROR;
    return false;
  }

  vTaskDelay(pdMS_TO_TICKS(80));
  uAmbRssi = (int16_t)uAmbClient->getRssi();

  // Primary XCP / LED-220302 service: 0xFFE0 -> Write 0xFFE1, Notify 0xFFE2
  BLERemoteService *svc = uAmbClient->getService(BLEUUID((uint16_t)0xFFE0));
  BLERemoteCharacteristic *wr  = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFE1)) : nullptr;
  BLERemoteCharacteristic *ntf = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFE2)) : nullptr;

  // Fallback for generic ELK-BLEDOM 0xFFF0 -> Write 0xFFF3
  if (!wr) {
    svc = uAmbClient->getService(BLEUUID((uint16_t)0xFFF0));
    wr  = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFF3)) : nullptr;
    ntf = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFF4)) : nullptr;
  }

  if (!wr) {
    ultraAmbSetErr("未找到 FFE0/FFE1 写入特征");
    ultraAmbDisconnect();
    uAmbConnState = UAMB_ERROR;
    return false;
  }

  uAmbWriteChar = wr;
  uAmbNtfChar   = ntf;
  if (ntf && ntf->canNotify()) {
    ntf->registerForNotify(ultraAmbientNotifyCb);
    vTaskDelay(pdMS_TO_TICKS(60));
  }

  // Send captured XCP handshake twice to activate controller
  (void)ultraAmbCmdHandshake();
  vTaskDelay(pdMS_TO_TICKS(80));
  (void)ultraAmbCmdHandshake();
  vTaskDelay(pdMS_TO_TICKS(80));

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
  uint8_t baseMode, baseR, baseG, baseB, baseBri, baseEff, baseSpd;
  uint32_t previewEnd;

  portENTER_CRITICAL(&uAmbMux);
  pwr      = uAmbPower;
  baseMode = uAmbMode;
  baseR    = uAmbR; baseG = uAmbG; baseB = uAmbB;
  baseBri  = uAmbBri;
  baseEff  = uAmbEffect;
  baseSpd  = uAmbSpeed;
  sAp      = uAmbSyncAp;
  sKd      = uAmbSyncKd;
  sTrn     = uAmbSyncTurn;
  sGr      = uAmbSyncGear;
  sSlp     = uAmbSyncSleep;
  previewEnd = uAmbManualPreviewEnd;
  portEXIT_CRITICAL(&uAmbMux);

  d.on     = pwr;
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

  // Manual preview grace (6 s after user adjusts UI) so user sees chosen color even in P gear
  if (previewEnd != 0u && (int32_t)(previewEnd - now) > 0) {
    strncpy(d.scene, baseMode == 1u ? "调光预览 · 流光" : "调光预览 · 纯色", sizeof(d.scene) - 1);
    return d;
  }

  // Bus sleep auto-off (> 30 s silent after CAN has been seen)
  const uint32_t lastCan = lastCanFrameMs;
  if (sSlp && lastCan != 0u && (uint32_t)(now - lastCan) > 30000u) {
    d.on = false;
    d.bri = 0;
    strncpy(d.scene, "车辆休眠自动熄灯", sizeof(d.scene) - 1);
    return d;
  }

  // Snapshot live Tesla CAN telemetry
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

  // 1. Turn signal / Wink sync (highest dynamic priority)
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

  // 2. Reverse gear alert
  if (sGr && gear == 2u) {
    d.mode = 0u;
    d.r = 0xFFu; d.g = 0x55u; d.b = 0x00u;
    strncpy(d.scene, "R 挡倒车警戒橙", sizeof(d.scene) - 1);
    return d;
  }

  // 3. Kickdown / Boost / Hard Acceleration / Strong Regen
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

  // 4. Autopilot / NOA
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

  // 5. Park welcome cozy glow
  if (sGr && gear == 1u) {
    d.mode = 0u;
    d.r = 0xFFu; d.g = 0xD2u; d.b = 0x9Au;
    d.bri = (baseBri > 60u) ? 60u : baseBri;
    strncpy(d.scene, "P 挡暖白迎宾", sizeof(d.scene) - 1);
    return d;
  }

  // 6. Default Drive / Custom theme
  return d;
}

static void ultraAmbPushIfChanged(const UltraAmbDesired &want) {
  const bool force = uAmbForceSync || !uAmbPushedValid;
  uAmbForceSync = false;

  if (!want.on) {
    if (force || uAmbLastPushed.on) {
      (void)ultraAmbCmdBrightness(0u);
      vTaskDelay(pdMS_TO_TICKS(35));
      (void)ultraAmbCmdPower(false);
    }
  } else {
    if (force || !uAmbLastPushed.on) {
      (void)ultraAmbCmdPower(true);
      vTaskDelay(pdMS_TO_TICKS(35));
    }
    if (force || !uAmbPushedValid || want.bri != uAmbLastPushed.bri || !uAmbLastPushed.on) {
      (void)ultraAmbCmdBrightness(want.bri);
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    if (want.mode == 0u) {
      if (force || !uAmbPushedValid || uAmbLastPushed.mode != 0u ||
          want.r != uAmbLastPushed.r || want.g != uAmbLastPushed.g || want.b != uAmbLastPushed.b) {
        (void)ultraAmbCmdRgb(want.r, want.g, want.b);
      }
    } else {
      if (force || !uAmbPushedValid || uAmbLastPushed.mode != 1u || want.effect != uAmbLastPushed.effect) {
        (void)ultraAmbCmdEffect(want.effect);
        vTaskDelay(pdMS_TO_TICKS(30));
      }
      if (force || !uAmbPushedValid || uAmbLastPushed.mode != 1u || want.speed != uAmbLastPushed.speed) {
        (void)ultraAmbCmdSpeed(want.speed);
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

    // 1. Handle explicit scan request from Web UI
    if (uAmbScanRequested) {
      uAmbScanRequested = false;
      const bool wasConn = (uAmbClient && uAmbClient->isConnected());
      if (wasConn) ultraAmbDisconnect();
      (void)ultraAmbRunScan(false);
      nextRetryMs = now + 500u;
      continue;
    }

    // 2. Check enable / manual release flags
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

    // 3. Handle unexpected BLE link drop
    if (uAmbBleDropped || (uAmbClient && !uAmbClient->isConnected() && uAmbConnState == UAMB_READY)) {
      ultraAmbDisconnect();
      uAmbConnState = UAMB_ERROR;
      ultraAmbSetErr("蓝牙连接已断开，自动重连中…");
      nextRetryMs = now + 2000u;
    }

    // 4. Maintain connection with exponential backoff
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

    // 5. Evaluate CAN + user state and push diffs at up to ~8 Hz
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
    (void)xTaskCreatePinnedToCore(ultraAmbientTask, "ultraAmb", 6144, nullptr, 1, &uAmbTaskHandle, 0);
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
  uint8_t mode, r, g, b, bri, eff, spd, atyp, st, liveR, liveG, liveB, liveBri, liveMode, scanCnt;
  int16_t rssi;
  char mac[20], nam[32], err[64], scene[32];
  UltraAmbScanItem list[ULTRA_AMB_SCAN_MAX];

  portENTER_CRITICAL(&uAmbMux);
  en       = uAmbEnabled;
  pwr      = uAmbPower;
  rel      = uAmbReleased;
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

  char hexRgb[8], hexLive[8];
  snprintf(hexRgb, sizeof(hexRgb), "#%02X%02X%02X", r, g, b);
  snprintf(hexLive, sizeof(hexLive), "#%02X%02X%02X", liveR, liveG, liveB);

  String j;
  j.reserve(1024);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.boolean("enabled", en);
  jw.boolean("power", pwr);
  jw.boolean("released", rel);
  jw.boolean("connected", st == UAMB_READY);
  jw.u32("stateCode", st);
  jw.string("state", ultraAmbStateZh(st));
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
