#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Configurable High-Beam Strobe (Feature 4)
//   - Real-car adaptive BODY 0x249 (SCCM_leftStalk) strobe engine:
//       * Supports BOTH 3-byte and 4-byte 0x249 frames automatically!
//       * AUTO-DETECTS the car's exact 0x249 checksum algorithm from live frames:
//           1 = CRC-8 (poly 0x2F ^ SCCM249_CKSUM_CTR, leftStalkChecksumPure)
//           2 = Additive (0x49 + 0x02 + d[1] + d[2]) & 0xFF  (3-byte Legacy)
//           3 = Additive (0x49 + 0x02 + d[1] + d[2] + d[3]) & 0xFF (4-byte)
//       * ZERO runaway counter! Always transmits with (stock_ctr + 1) & 0x0F
//         synchronized directly to each incoming real 0x249 frame (plus one
//         clean edge frame on each ON/OFF half-cycle flip), preventing VCFRONT
//         counter-sequence lockout!
//       * During ON half-cycle: overrides stock 0x249 with PULL (0x10).
//       * During OFF half-cycle: overrides stock 0x249 with IDLE (0x00) if
//         human is holding the stalk, or lets stock IDLE flow cleanly!
//   - 3 Trigger Modes (NVS persisted, ultra/hbStrMode):
//       0 = 短拉 + 长拉 (Default! Short pull 30..500 ms, then within 1.2 s
//           pull & hold >= 280 ms to fire; sec=0 -> release-to-stop)
//       1 = 三连拉 (3 pulls within 3 s starts, 1 pull stops)
//       2 = 仅网页手动 (gestures disabled, Web UI start/stop only)
//   - Configurable half-period (ultra/hbStrHalf): 70 / 110 / 150 ms (default 110 ms)
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "auto_blinker_pure.h"

#define ULTRA_STR_NS          "ultra"
#define ULTRA_STR_KEY_ON      "hbStrOn"
#define ULTRA_STR_KEY_MODE    "hbStrMode"   // 0=short+long, 1=triple, 2=web-only
#define ULTRA_STR_KEY_SEC     "hbStrSec"    // 0=hold-to-run / manual, 2..15 s
#define ULTRA_STR_KEY_HALF    "hbStrHalf"   // 40..250 ms half-period (default 110 ms)

static portMUX_TYPE ultraStrobeMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     uStrobeAuth = false;      // NVS persisted gesture enable
static volatile uint8_t  uStrobeMode = 0;          // 0=short+long, 1=triple, 2=web-only
static volatile uint8_t  uStrobeSec = 0;           // 0=release-to-stop / manual, 2..15 s
static volatile uint16_t uStrobeHalfMs = 110;      // half-cycle ms (default 110 ms ~= 4.5 Hz)
static volatile bool     uStrobeRunning = false;
static volatile bool     uStrobeHoldToRun = false; // true when active via short+long with sec==0
static uint32_t          uStrobeStartMs = 0;
static uint32_t          uStrobeLevelMs = 0;
static bool              uStrobePullHigh = true;
static uint32_t          uStrobeGestureAtMs = 0;

static uint8_t           uStrobeTpl[4] = {0, 0, 0, 0};
static uint8_t           uStrobeTplDlc = 4;
static bool              uStrobeTplValid = false;
static uint32_t          uStrobeTplMs = 0;
static uint8_t           uStrobeStockCtr = 0;
static uint8_t           uStrobeCkMode = 1;        // 1=CRC8(YL/M3), 2=Add3, 3=Add4
static uint8_t           uStrobeLastTx[4] = {0, 0, 0, 0};
static uint32_t          uStrobeLastTxMs = 0;
static volatile bool     uStrobeNeedEdgeTx = false;
static volatile bool     uStrobeNeedRxOverride = false;

// Human stalk state
static bool              uStrobeHumanPull = false;
static uint32_t          uStrobePullDownMs = 0;
static uint32_t          uStrobeShortReleaseMs = 0;
static bool              uStrobeWaitLong = false;
static uint32_t          uStrobePrevPullMs = 0;
static uint8_t           uStrobePulls = 0;
static uint32_t          uStrobeWindowMs = 0;

// Diagnostics
static volatile uint32_t uStrobeRx = 0;
static volatile uint32_t uStrobeCkBad = 0;
static volatile uint32_t uStrobeTxOk = 0;
static volatile uint32_t uStrobeTxFail = 0;
static volatile uint32_t uStrobePullEdges = 0;

static inline uint8_t ultraStrobeCalcChecksum(const uint8_t frame[4], uint8_t dlc,
                                              uint8_t ctr, uint8_t mode) {
  if (mode == 2u) {
    return (uint8_t)((0x49u + 0x02u + frame[1] + frame[2]) & 0xFFu);
  }
  if (mode == 3u) {
    return (uint8_t)((0x49u + 0x02u + frame[1] + frame[2] + (dlc >= 4u ? frame[3] : 0u)) & 0xFFu);
  }
  uint8_t tmp[4] = {frame[0], frame[1], frame[2], dlc >= 4u ? frame[3] : 0u};
  return leftStalkChecksumPure(tmp, ctr);
}

static inline uint8_t ultraStrobeDetectCkMode(const uint8_t *data, uint8_t dlc) {
  const uint8_t ctr = data[1] & 0x0Fu;
  uint8_t tmp[4] = {data[0], data[1], data[2], dlc >= 4u ? data[3] : 0u};
  if (data[0] == leftStalkChecksumPure(tmp, ctr)) return 1u;
  if (data[0] == (uint8_t)((0x49u + 0x02u + data[1] + data[2]) & 0xFFu)) return 2u;
  if (dlc >= 4u && data[0] == (uint8_t)((0x49u + 0x02u + data[1] + data[2] + data[3]) & 0xFFu)) return 3u;
  return 0u;
}

static void ultraStrobeLoad() {
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, true)) return;
  const bool on = p.getBool(ULTRA_STR_KEY_ON, false);
  uint8_t mode = p.getUChar(ULTRA_STR_KEY_MODE, 0);
  uint8_t sec = p.getUChar(ULTRA_STR_KEY_SEC, 0);
  uint16_t half = p.getUShort(ULTRA_STR_KEY_HALF, 110);
  p.end();
  if (mode > 2) mode = 0;
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 0;
  if (half < 40 || half > 250) half = 110;
  portENTER_CRITICAL(&ultraStrobeMux);
  uStrobeAuth = on;
  uStrobeMode = mode;
  uStrobeSec = sec;
  uStrobeHalfMs = half;
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static bool ultraStrobeSave(bool auth, uint8_t mode, uint8_t sec, uint16_t halfMs) {
  if (mode > 2) mode = 0;
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 0;
  if (halfMs < 40) halfMs = 40; else if (halfMs > 250) halfMs = 250;
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_STR_KEY_ON, auth) == sizeof(bool) &&
                  p.putUChar(ULTRA_STR_KEY_MODE, mode) == 1 &&
                  p.putUChar(ULTRA_STR_KEY_SEC, sec) == 1 &&
                  p.putUShort(ULTRA_STR_KEY_HALF, halfMs) == sizeof(uint16_t);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraStrobeMux);
    uStrobeAuth = auth;
    uStrobeMode = mode;
    uStrobeSec = sec;
    uStrobeHalfMs = halfMs;
    if (!auth) {
      uStrobeRunning = false;
      uStrobeHoldToRun = false;
      uStrobePulls = 0;
      uStrobeWaitLong = false;
    }
    portEXIT_CRITICAL(&ultraStrobeMux);
  }
  return ok;
}

static void ultraStrobeSetRunning(bool run) {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraStrobeMux);
  if (run) {
    uStrobeRunning = true;
    uStrobeHoldToRun = false;
    uStrobePullHigh = true;
    uStrobeStartMs = now ? now : 1u;
    uStrobeLevelMs = now ? now : 1u;
    uStrobeNeedEdgeTx = true;
    uStrobeGestureAtMs = 0;
    uStrobePulls = 0;
    uStrobeWaitLong = false;
  } else {
    uStrobeRunning = false;
    uStrobeHoldToRun = false;
    uStrobeNeedEdgeTx = false;
    uStrobeNeedRxOverride = false;
    uStrobePulls = 0;
    uStrobeWaitLong = false;
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static void ultraStrobeObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                               const uint8_t *data, uint32_t ms) {
  if (bus != P4_BODY || id != 0x249u || dlc < 3u || dlc > 4u || !data) return;
  const uint8_t ctr = data[1] & 0x0Fu;
  const uint8_t detCk = ultraStrobeDetectCkMode(data, dlc);

  portENTER_CRITICAL(&ultraStrobeMux);
  uStrobeRx++;
  if (detCk == 0u) uStrobeCkBad++;

  // Ignore loopback echo of our own TX if present
  const bool isOwnEcho = (uStrobeLastTxMs != 0 && (uint32_t)(ms - uStrobeLastTxMs) <= 30u &&
                          memcmp(data, uStrobeLastTx, dlc) == 0);
  if (isOwnEcho) {
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }

  // Latch exact DLC, template bytes, rolling counter, and auto-detected CRC mode!
  memset(uStrobeTpl, 0, sizeof(uStrobeTpl));
  memcpy(uStrobeTpl, data, dlc);
  uStrobeTplDlc = dlc;
  uStrobeTplValid = true;
  uStrobeTplMs = ms ? ms : 1u;
  uStrobeStockCtr = ctr;
  if (detCk != 0u) uStrobeCkMode = detCk;

  const uint8_t dir = (data[1] >> 4) & 0x03u; // 1 = PULL (flash), 2 = PUSH (highbeam)
  const bool pulled = (dir == 1u);
  const bool rising = pulled && !uStrobeHumanPull;
  const bool falling = !pulled && uStrobeHumanPull;
  uStrobeHumanPull = pulled;

  // If currently strobing and this stock 0x249 disagrees with our desired strobe
  // level, arm an immediate stock-synchronized (stock_ctr + 1) override frame!
  if (uStrobeRunning) {
    if ((uStrobePullHigh && dir != 1u) || (!uStrobePullHigh && dir == 1u)) {
      uStrobeNeedRxOverride = true;
    }
  }

  if (rising && (uint32_t)(ms - uStrobePrevPullMs) >= 35u) {
    uStrobePrevPullMs = ms;
    uStrobePullDownMs = ms;
    uStrobePullEdges++;

    if (uStrobeRunning && !uStrobeHoldToRun) {
      if (uStrobeGestureAtMs == 0 || (uint32_t)(ms - uStrobeGestureAtMs) >= 550u) {
        uStrobeRunning = false;
        uStrobePulls = 0;
        uStrobeWaitLong = false;
      }
    } else if (uStrobeAuth && uStrobeMode == 1u) {
      if (uStrobePulls == 0 || (uint32_t)(ms - uStrobeWindowMs) > 3000u) {
        uStrobeWindowMs = ms;
        uStrobePulls = 1;
      } else {
        uStrobePulls++;
      }
      if (uStrobePulls >= 3u) {
        uStrobeRunning = true;
        uStrobeHoldToRun = false;
        uStrobePullHigh = true;
        uStrobeStartMs = ms ? ms : 1u;
        uStrobeLevelMs = ms ? ms : 1u;
        uStrobeNeedEdgeTx = true;
        uStrobeGestureAtMs = ms;
        uStrobePulls = 0;
      }
    }
  }

  // Mode 0: Short pull (30..500 ms) followed within 1200 ms by Long pull (>= 280 ms)
  if (uStrobeAuth && uStrobeMode == 0u) {
    if (falling) {
      if (uStrobeRunning && uStrobeHoldToRun) {
        uStrobeRunning = false;
        uStrobeHoldToRun = false;
        uStrobeWaitLong = false;
      } else if (!uStrobeRunning) {
        const uint32_t dur = (uint32_t)(ms - uStrobePullDownMs);
        if (dur >= 30u && dur <= 500u) {
          uStrobeWaitLong = true;
          uStrobeShortReleaseMs = ms;
        } else {
          uStrobeWaitLong = false;
        }
      }
    } else if (pulled && !uStrobeRunning && uStrobeWaitLong) {
      if ((uint32_t)(uStrobePullDownMs - uStrobeShortReleaseMs) <= 1200u) {
        if ((uint32_t)(ms - uStrobePullDownMs) >= 280u) {
          uStrobeRunning = true;
          uStrobeHoldToRun = (uStrobeSec == 0u);
          uStrobePullHigh = true;
          uStrobeStartMs = ms ? ms : 1u;
          uStrobeLevelMs = ms ? ms : 1u;
          uStrobeNeedEdgeTx = true;
          uStrobeGestureAtMs = ms;
          uStrobeWaitLong = false;
        }
      } else {
        uStrobeWaitLong = false;
      }
    }
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

// Called from canTaskNativeA() (P4_BODY task, ~1 ms loop):
// Emits stock-synchronized (stock_ctr + 1) frames cleanly on half-cycle edges
// and immediately after disagreeing stock 0x249 frames — zero counter drift!
static void ultraStrobeTick() {
  const uint32_t now = (uint32_t)millis();
  bool sendNow = false;
  uint8_t frame[4] = {0, 0, 0, 0};
  uint8_t dlc = 4u;

  portENTER_CRITICAL(&ultraStrobeMux);
  if (uStrobeWaitLong && !uStrobeHumanPull && (uint32_t)(now - uStrobeShortReleaseMs) > 1200u) {
    uStrobeWaitLong = false;
  }
  if (uStrobeRunning && uStrobeHoldToRun && uStrobeTplValid &&
      (uint32_t)(now - uStrobeTplMs) > 600u) {
    uStrobeRunning = false;
    uStrobeHoldToRun = false;
  }
  if (uStrobeRunning) {
    const uint32_t maxMs = uStrobeSec == 0 ? 30000u : (uint32_t)uStrobeSec * 1000u;
    if ((uint32_t)(now - uStrobeStartMs) >= maxMs) {
      uStrobeRunning = false;
      uStrobeHoldToRun = false;
    } else {
      const uint16_t halfMs = uStrobeHalfMs;
      if (uStrobeLevelMs == 0 || (uint32_t)(now - uStrobeLevelMs) >= halfMs) {
        if (uStrobeLevelMs != 0) uStrobePullHigh = !uStrobePullHigh;
        uStrobeLevelMs = now ? now : 1u;
        uStrobeNeedEdgeTx = true;
      }
      if (uStrobeNeedEdgeTx || uStrobeNeedRxOverride) {
        uStrobeNeedEdgeTx = false;
        uStrobeNeedRxOverride = false;
        const bool pull = uStrobePullHigh;
        dlc = uStrobeTplValid ? uStrobeTplDlc : 4u;
        if (uStrobeTplValid && (uint32_t)(now - uStrobeTplMs) <= 300u) {
          memcpy(frame, uStrobeTpl, dlc);
        }
        const uint8_t nextCtr = (uint8_t)((uStrobeStockCtr + 1u) & 0x0Fu);
        frame[1] = (uint8_t)((frame[1] & 0xC0u) | (pull ? 0x10u : 0x00u) | nextCtr);
        frame[0] = ultraStrobeCalcChecksum(frame, dlc, nextCtr, uStrobeCkMode);
        memcpy(uStrobeLastTx, frame, dlc);
        uStrobeLastTxMs = now ? now : 1u;
        sendNow = true;
      }
    }
  }
  portEXIT_CRITICAL(&ultraStrobeMux);

  if (!sendNow) return;
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  const uint32_t epoch = canTxEpochSnapshot();
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      epoch != 0u && epoch == canTxBarrierState.epoch &&
      (P4_BODY != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = P4_BODY;
    out.can_id = 0x249u;
    out.can_dlc = dlc;
    memcpy(out.data, frame, dlc);
    const esp_err_t err = p4CanSendFrame(&out);
    if (err == ESP_OK) uStrobeTxOk++; else uStrobeTxFail++;
  }
  xSemaphoreGive(canTxBarrierMutex);
}

static String ultraStrobeStatsJson() {
  uint8_t tpl[4] = {};
  uint8_t dlc = 4, ckMode = 1;
  portENTER_CRITICAL(&ultraStrobeMux);
  const bool auth = uStrobeAuth, run = uStrobeRunning, holdRun = uStrobeHoldToRun;
  const uint8_t mode = uStrobeMode, sec = uStrobeSec;
  const uint16_t half = uStrobeHalfMs;
  const bool tplOk = uStrobeTplValid, waitL = uStrobeWaitLong;
  dlc = uStrobeTplDlc;
  ckMode = uStrobeCkMode;
  memcpy(tpl, uStrobeTpl, 4);
  portEXIT_CRITICAL(&ultraStrobeMux);

  char hex[13] = {};
  if (tplOk) {
    for (uint8_t i = 0; i < dlc && i < 4u; ++i) snprintf(hex + i * 2, 3, "%02X", tpl[i]);
  }
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("auth", auth);
  jw.u32("mode", mode);
  jw.u32("sec", sec);
  jw.u32("halfMs", half);
  jw.boolean("running", run);
  jw.boolean("holdToRun", holdRun);
  jw.boolean("waitLong", waitL);
  jw.boolean("tplValid", tplOk);
  jw.u32("tplDlc", dlc);
  jw.u32("ckMode", ckMode);
  jw.string("tplHex", hex);
  jw.u32("rx249", uStrobeRx);
  jw.u32("ckBad", uStrobeCkBad);
  jw.u32("pullEdges", uStrobePullEdges);
  jw.u32("txOk", uStrobeTxOk);
  jw.u32("txFail", uStrobeTxFail);
  jw.finish();
  return json;
}
