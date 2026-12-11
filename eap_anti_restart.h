#pragma once
// ─────────────────────────────────────────────────────────────
// EAP / TLSSC anti-restart — High-priority cached 0x331 replay
//
// Enhancements over upstream PR #15:
//   1) Fixed 6-byte (12 hex char) 0x331 NVS load bug (Tesla Model 3/Y
//      0x331 DLC is 6 bytes, not 8). Now supports DLC 1..8 cleanly.
//   2) Independent NVS-persisted toggle ("0x331 补发", key features/eapNrOn,
//      default ON) while still requiring "TLSSC Restore" as prerequisite.
//   3) Higher boot-up priority:
//        - eapNrBootPrime() fires immediately after CHASSIS CAN comes up
//          in setup(), BEFORE Wi-Fi/BLE/Web/other tasks start.
//        - eapNrTick() runs at the top of CAN-B service loop (right after
//          R79 checkpoint, ahead of preheat/window/continuous-AP/TSL9).
//        - Two-phase cadence: 20 Hz (50 ms) for first 5 s boot burst,
//          then 10 Hz (100 ms) for the rest of the 60 s window.
//        - Short 2 ms bounded barrier/TX wait so boot replay wins over
//          lower-priority traffic; ESP_ERR_TIMEOUT is counted as "busy"
//          (yield), not failure.
//   4) Rich live state & diagnostics for Web UI status display.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define EAP_NR_NS             "features"
#define EAP_NR_KEY_ON         "eapNrOn"    // independent toggle (default true)
#define EAP_NR_KEY_FRAME      "eapFrame"   // cached 0x331 payload (2..16 hex chars)
#define EAP_NR_WINDOW_MS      60000u
#define EAP_NR_FAST_WINDOW_MS 5000u
#define EAP_NR_FAST_PERIOD_MS 50u          // 20 Hz during first 5 s
#define EAP_NR_PERIOD_MS      100u         // 10 Hz during 5..60 s
#define EAP_NR_MAX_FRAME      650u
#define EAP_NR_STOCK_FRESH_MS 2000u

static volatile bool     eapNrEnabled = true;
static uint8_t           eapNrFrame[8] = {};
static volatile uint8_t  eapNrFrameLen = 0;
static volatile bool     eapNrFrameValid = false;
static volatile bool     eapNrPersisted = false;
static volatile bool     eapNrPersistPending = false;
static volatile bool     eapNrBootPrimeOk = false;
static volatile uint32_t eapNrStockRx = 0;
static volatile uint32_t eapNrStockMs = 0;
static volatile uint32_t eapNrReplayOk = 0;
static volatile uint32_t eapNrReplayFail = 0;
static volatile uint32_t eapNrReplayBusy = 0;
static volatile uint32_t eapNrReplaySkip = 0;
static volatile uint32_t eapNrLastReplayMs = 0;
static volatile int16_t  eapNrLastErr = 0;
static volatile uint32_t eapNrArmedMs = 0;
static volatile uint16_t eapNrBurst = 0;

static void eapNrLoad() {
  Preferences p;
  if (!p.begin(EAP_NR_NS, true)) return;
  const bool on = p.getBool(EAP_NR_KEY_ON, true);
  const String hex = p.getString(EAP_NR_KEY_FRAME, "");
  p.end();
  portENTER_CRITICAL(&serviceSettingsMux);
  eapNrEnabled = on;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const size_t hexLen = hex.length();
  if (hexLen < 2u || hexLen > 16u || (hexLen & 1u) != 0u) return;
  const uint8_t dlc = (uint8_t)(hexLen / 2u);
  auto nib = [](char c) -> int8_t {
    if (c >= '0' && c <= '9') return (int8_t)(c - '0');
    if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
    if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
    return -1;
  };
  uint8_t tmp[8] = {};
  for (uint8_t i = 0; i < dlc; i++) {
    const int8_t a = nib(hex[i * 2]), b = nib(hex[i * 2 + 1]);
    if (a < 0 || b < 0) return;
    tmp[i] = (uint8_t)((a << 4) | b);
  }
  for (uint8_t i = 0; i < dlc; i++) eapNrFrame[i] = tmp[i];
  eapNrFrameLen = dlc;
  eapNrFrameValid = true;
  eapNrPersisted = true;  // already on disk: do not rewrite this power cycle
}

static bool ultraFastBootSave();

static void eapNrPersistFrame() {
  if (eapNrPersisted || !eapNrFrameValid || eapNrFrameLen < 1u || eapNrFrameLen > 8u) return;
  char hex[17];
  const uint8_t len = eapNrFrameLen;
  for (uint8_t i = 0; i < len; i++)
    snprintf(hex + i * 2, 3, "%02X", eapNrFrame[i]);
  hex[len * 2] = '\0';
  Preferences p;
  if (!p.begin(EAP_NR_NS, false)) return;
  const size_t n = p.putString(EAP_NR_KEY_FRAME, hex);
  p.end();
  if (n > 0) {
    eapNrPersisted = true;
    eapNrPersistPending = false;
    (void)ultraFastBootSave();
  }
}

static void eapNrServicePersistInLoop() {
  if (eapNrPersistPending && !eapNrPersisted) {
    eapNrPersistFrame();
  }
}

static bool eapNrSetEnabled(bool on) {
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(100)) != pdTRUE)
    return false;
  Preferences p;
  bool saved = false;
  if (p.begin(EAP_NR_NS, false)) {
    saved = p.putBool(EAP_NR_KEY_ON, on) == sizeof(bool);
    p.end();
  }
  if (saved) {
    portENTER_CRITICAL(&serviceSettingsMux);
    eapNrEnabled = on;
    portEXIT_CRITICAL(&serviceSettingsMux);
    if (on) {
      if (eapNrFrameValid && !eapNrPersisted) eapNrPersistFrame();
      eapNrArmedMs = 0;
      eapNrBurst = 0;
      eapNrStockMs = 0;
      eapNrLastReplayMs = 0;
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
  if (saved) (void)ultraFastBootSave();
  return saved;
}

static esp_err_t eapNrTransmitChassisDirect(TickType_t txWait) {
  if (!p4CanHandles[P4_CHASSIS] || !p4CanOnline[P4_CHASSIS] ||
      eapNrFrameLen < 1u || eapNrFrameLen > 8u) {
    return ESP_ERR_INVALID_STATE;
  }
  twai_message_t f = {};
  f.identifier = 0x331u;
  f.extd = 0;
  f.rtr = 0;
  f.data_length_code = eapNrFrameLen;
  for (uint8_t i = 0; i < eapNrFrameLen; i++) f.data[i] = eapNrFrame[i];
  const esp_err_t err = twai_transmit_v2(p4CanHandles[P4_CHASSIS], &f, txWait);
  if (err == ESP_OK) __atomic_add_fetch(&p4CanTxAccepted[P4_CHASSIS], 1U, __ATOMIC_RELAXED);
  else __atomic_add_fetch(&p4CanTxRejected[P4_CHASSIS], 1U, __ATOMIC_RELAXED);
  return err;
}

// Earliest boot-time prime: called right after p4CanInstall() in setup(),
// before CAN tasks, Wi-Fi, BLE, or WebServer start, to beat MCU boot latch.
static void eapNrBootPrime() {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool active = chinaRestoreEnabled && eapNrEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (!active || !eapNrFrameValid || canUsbPassive() || canTxAdministrativeHold) return;
  if (!p4CanHandles[P4_CHASSIS] || !p4CanOnline[P4_CHASSIS]) return;

  const uint32_t now = (uint32_t)millis();
  if (eapNrArmedMs == 0) eapNrArmedMs = now ? now : 1u;
  const esp_err_t err = eapNrTransmitChassisDirect(pdMS_TO_TICKS(5));
  eapNrLastErr = (int16_t)err;
  if (err == ESP_OK) {
    eapNrBootPrimeOk = true;
    eapNrReplayOk++;
    eapNrBurst++;
    eapNrLastReplayMs = now ? now : 1u;
  } else if (err == ESP_ERR_TIMEOUT) {
    eapNrReplayBusy++;
  } else {
    eapNrReplayFail++;
  }
}

// Called next to chinaRestoreEcho() for every stock 0x331, on both CAN paths.
static void eapNrObserve331(uint8_t bus, uint32_t id, uint8_t dlc,
                            const uint8_t *data, uint32_t ms) {
  if (bus != P4_CHASSIS || id != 0x331u || dlc < 1 || dlc > 8 || !data) return;
  eapNrStockRx++;
  eapNrStockMs = ms ? ms : 1u;
  uint8_t patched[8] = {};
  for (uint8_t i = 0; i < dlc; i++) patched[i] = data[i];
  patched[0] = (uint8_t)((patched[0] & 0xC0u) | 0x1Bu);
  bool changed = (eapNrFrameLen != dlc) || !eapNrFrameValid;
  for (uint8_t i = 0; i < dlc && !changed; i++)
    if (eapNrFrame[i] != patched[i]) changed = true;
  if (!changed) return;
  for (uint8_t i = 0; i < dlc; i++) eapNrFrame[i] = patched[i];
  eapNrFrameLen = dlc;
  eapNrFrameValid = true;
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool persist = chinaRestoreEnabled && eapNrEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  // Defer NVS flash write out of the Core 1 CAN RX hot path to prevent cache stalls.
  if (persist) {
    eapNrPersisted = false;
    eapNrPersistPending = true;
  }
}

// High-priority continuous replay tick: called at the top of CAN-B service loop.
//   - First 5 s after power-on OR while parked in P-gear: 20 Hz (50 ms) high-priority
//     reinforcement so MCU's 0x331 mailbox stays saturated with 0x1B (prevents P-gear
//     config-mismatch reboots).
//   - While driving in D/R: 10 Hz (100 ms) steady reinforcement.
static void eapNrTick() {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool active = chinaRestoreEnabled && eapNrEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (!active) return;

  const uint32_t now = (uint32_t)millis();
  const uint32_t elapsed = eapNrArmedMs ? (uint32_t)(now - eapNrArmedMs) : 0u;
  const bool parkedFast = gateParked;
  const uint32_t periodMs = (elapsed < EAP_NR_FAST_WINDOW_MS || parkedFast)
      ? EAP_NR_FAST_PERIOD_MS : EAP_NR_PERIOD_MS;
  if (eapNrLastReplayMs && (uint32_t)(now - eapNrLastReplayMs) < periodMs) return;

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(2)) != pdTRUE) {
    eapNrReplayBusy++;   // another injector holds the barrier; yield, retry next tick
    return;
  }
  const uint32_t epoch = canTxEpochSnapshot();
  do {
    if (canTxAdministrativeHold || canUsbPassive() ||
        !p4CanOnline[P4_CHASSIS] || !p4CanHandles[P4_CHASSIS] ||
        epoch == 0u || epoch != canTxBarrierState.epoch) break;
    if (p4CanBusB() == P4_CHASSIS && !twaiNonSummonAdmissionOpen()) break;
    if (eapNrArmedMs == 0) eapNrArmedMs = now ? now : 1u;
    if (!eapNrFrameValid) { eapNrReplaySkip++; break; }

    const esp_err_t err = eapNrTransmitChassisDirect(pdMS_TO_TICKS(2));
    eapNrLastErr = (int16_t)err;
    if (err == ESP_ERR_TIMEOUT) { eapNrReplayBusy++; break; }
    eapNrLastReplayMs = now ? now : 1u;
    if (eapNrBurst < 65535u) eapNrBurst++;
    if (err == ESP_OK) eapNrReplayOk++; else eapNrReplayFail++;
  } while (0);
  xSemaphoreGive(canTxBarrierMutex);
}

static void eapNrStatsAppend(String &json) {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool on = eapNrEnabled;
  const bool prereq = chinaRestoreEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const uint32_t now = (uint32_t)millis();
  const bool stockFresh = eapNrStockMs != 0 &&
      (uint32_t)(now - eapNrStockMs) < EAP_NR_STOCK_FRESH_MS;
  const bool windowActive = true;

  const char *state = "off";
  if (!on) state = "off";
  else if (!prereq) state = "prereq";
  else if (!eapNrFrameValid) state = "wait_first";
  else state = "replaying";

  json += ",\"eap\":{\"enabled\":";
  json += on ? "true" : "false";
  json += ",\"prereq\":";
  json += prereq ? "true" : "false";
  json += ",\"state\":\""; json += state;
  json += "\",\"cacheValid\":";
  json += eapNrFrameValid ? "true" : "false";
  json += ",\"cacheLen\":"; json += String((unsigned)eapNrFrameLen);
  json += ",\"cacheHex\":\"";
  if (eapNrFrameValid) {
    for (uint8_t i = 0; i < eapNrFrameLen; i++) {
      char b[3]; snprintf(b, sizeof(b), "%02X", eapNrFrame[i]); json += b;
    }
  }
  json += "\",\"stockRx\":"; json += String((unsigned long)eapNrStockRx);
  json += ",\"stockFresh\":"; json += stockFresh ? "true" : "false";
  json += ",\"bootPrimeOk\":"; json += eapNrBootPrimeOk ? "true" : "false";
  json += ",\"windowActive\":"; json += windowActive ? "true" : "false";
  json += ",\"replayOk\":"; json += String((unsigned long)eapNrReplayOk);
  json += ",\"replayFail\":"; json += String((unsigned long)eapNrReplayFail);
  json += ",\"replayBusy\":"; json += String((unsigned long)eapNrReplayBusy);
  json += ",\"replaySkip\":"; json += String((unsigned long)eapNrReplaySkip);
  json += ",\"burst\":"; json += String((unsigned)eapNrBurst);
  json += ",\"lastErr\":"; json += String((int)eapNrLastErr);
  json += ",\"lastErrName\":\"";
  switch ((uint16_t)eapNrLastErr) {
    case 0: json += "OK"; break;
    case 0x107: json += "TX-busy"; break;
    case 0x103: json += "gate-closed"; break;
    case 0x10B: json += "send-failed"; break;
    default: json += "other"; break;
  }
  json += "\",\"epoch\":\""; json += canTxEpochSnapshot() ? "live" : "boot";
  json += "\"}";
}
