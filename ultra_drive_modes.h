#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Pro Kickdown & Track Modes (Features 1, 5, 6)
//
// 3 Intuitive Kickdown Presets (NVS persisted: ultra/kdPreset):
//   0 = 柔和 (Gentle):     depth >= 82% OR stomp >= 55% (+35%/220ms), sustain 35%, hold 2s, min 15 km/h
//   1 = 均衡 (Balanced):   depth >= 72% OR stomp >= 45% (+24%/220ms), sustain 28%, hold 3s, min 10 km/h
//   2 = 激进 (Aggressive): depth >= 60% OR stomp >= 35% (+16%/220ms), sustain 22%, hold 5s, min  5 km/h
//
// Live Drive Mode Tracking (P4_BODY 0x334 UI_powertrainControl bits 5..6):
//   0 = 舒适 (Chill)
//   1 = 运动 / 标准 (Sport / Standard)
//   2 = 狂暴 / 性能 (Performance / Boost)
//   255 = 未读取 (no 0x334 observed yet)
//
// Triple Safety Interlocks:
//   - D gear only (0x118 DI_gear == 4)
//   - Minimum speed floor per preset
//   - Instant release on Brake press (0x145 / 0x39D / 0x118) or AP / Summon
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "tesla_can_fields_pure.h"
#include "pedal_map_session_pure.h"
#include "lighting/lighting_reference_pure.h"

#define ULTRA_DRV_NS           "ultra"
#define ULTRA_DRV_KEY_KD_ON    "kdOn"
#define ULTRA_DRV_KEY_KD_MODE  "kdPreset" // 0=柔和, 1=均衡(default), 2=激进
#define ULTRA_DRV_KEY_KD_BST   "kdBst"

static portMUX_TYPE ultraDrvMux = portMUX_INITIALIZER_UNLOCKED;

struct UltraKdPresetSpec {
  uint8_t depthPct;     // static pedal depth threshold (%)
  uint8_t rateMinPct;   // min pedal depth for rapid stomp (%)
  uint8_t rateDeltaPct; // pedal jump within 220 ms (%)
  uint8_t sustainPct;   // hysteresis sustain floor (%)
  uint8_t holdSec;      // post-release hold countdown (s)
  uint8_t minKph;       // min speed safety floor (km/h)
};

static inline UltraKdPresetSpec ultraKdPresetSpec(uint8_t preset) {
  switch (preset) {
    case 0:  return {82u, 55u, 35u, 35u, 2u, 15u}; // 柔和
    case 2:  return {60u, 35u, 16u, 22u, 5u,  5u}; // 激进
    default: return {72u, 45u, 24u, 28u, 3u, 10u}; // 均衡 (1)
  }
}

// Kickdown config (NVS persisted)
static volatile bool     uKdEnabled = false;
static volatile uint8_t  uKdPreset = 1;       // 0=柔和, 1=均衡, 2=激进
static volatile bool     uKdUseBoost = false; // false=运动(1), true=狂暴(2)

// Kickdown & vehicle telemetry state
static volatile bool     uKdActive = false;
static volatile bool     uKdHolding = false;  // true while counting down below sustain
static volatile uint32_t uKdHoldStartMs = 0;
static volatile uint8_t  uKdPedalPct = 0;
static volatile uint8_t  uKdGear = 0;         // 1=P, 2=R, 3=N, 4=D
static volatile uint16_t uKdSpeedKph = 0;
static volatile bool     uKdBrakePressed = false;
static volatile uint32_t uKdBrakeMs = 0;
static volatile uint32_t uKdTriggers = 0;
static volatile uint8_t  uKdLastTriggerKind = 0; // 0=none, 1=depth, 2=rate

// Live vehicle drive mode (0=舒适, 1=运动, 2=狂暴, 255=未读取)
static volatile uint8_t  uStockDriveMode = 255;
static volatile uint32_t uStockDriveModeMs = 0;

// 220 ms pedal history ring for rapid-stomp detection (8 samples)
struct UltraPedalSample { uint32_t ms; uint8_t pct; };
static UltraPedalSample  uPedalHist[8] = {};
static uint8_t           uPedalHistIdx = 0;

// Cached stock 0x334 template on P4_BODY for instant preemptive burst on trigger
static uint8_t           u334Tpl[8] = {};
static volatile uint8_t  u334TplDlc = 0;
static volatile uint32_t u334TplMs = 0;
static uint8_t           u334LastTx[8] = {};
static volatile uint32_t u334LastTxMs = 0;
static volatile uint8_t  u334Counter = 0;
static volatile uint8_t  uKdPreemptLeft = 0;
static volatile uint32_t uKdPreemptLastMs = 0;

// Session-only track/offroad/boost (never persisted for safety)
// Traction control is sent via verified P4_BODY 0x293 UI_chassisControl (bits 2..4):
//   0=Normal, 1=Slip Start (free on/off anytime!), 5=Dyno/ESP-Off (P-gear only, latched),
//   6=Off-Road Assist (AWD only).
// Live Drive-Inverter confirmation is read back from P4_BODY 0x2B6 (bits 4..6).
static volatile bool     uSlipStartOn = false;
static volatile bool     uOffroadOn = false;
static volatile bool     uEspOffOn = false;
static volatile bool     uBoostOn = false;
static volatile uint32_t uTcRestoreUntilMs = 0; // send explicit mode=0 for 3 s when disabling
static volatile uint8_t  uDiTcMode = 255;       // 0..6 from 0x2B6, 255=not seen
static uint8_t           u293LastTx[8] = {};
static volatile uint32_t u293LastTxMs = 0;
static volatile uint32_t u293TxOk = 0;
static volatile uint32_t uDrvTxOk = 0;
static volatile uint32_t uDrvTxFail = 0;

static void ultraDriveLoad() {
  Preferences p;
  if (!p.begin(ULTRA_DRV_NS, true)) return;
  const bool on = p.getBool(ULTRA_DRV_KEY_KD_ON, false);
  uint8_t preset = p.getUChar(ULTRA_DRV_KEY_KD_MODE, 1);
  const bool bst = p.getBool(ULTRA_DRV_KEY_KD_BST, false);
  p.end();
  if (preset > 2u) preset = 1u;
  portENTER_CRITICAL(&ultraDrvMux);
  uKdEnabled = on;
  uKdPreset = preset;
  uKdUseBoost = bst;
  portEXIT_CRITICAL(&ultraDrvMux);
}

static bool ultraDriveSaveKickdown(bool on, uint8_t preset, bool bst) {
  if (preset > 2u) preset = 1u;
  Preferences p;
  if (!p.begin(ULTRA_DRV_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_DRV_KEY_KD_ON, on) == sizeof(bool) &&
                  p.putUChar(ULTRA_DRV_KEY_KD_MODE, preset) == 1 &&
                  p.putBool(ULTRA_DRV_KEY_KD_BST, bst) == sizeof(bool);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraDrvMux);
    uKdEnabled = on;
    uKdPreset = preset;
    uKdUseBoost = bst;
    if (!on) { uKdActive = false; uKdHolding = false; uKdPreemptLeft = 0; }
    portEXIT_CRITICAL(&ultraDrvMux);
  }
  return ok;
}

static void ultraDriveSetModes(int slipStart, int offroad, int espOff, int boost) {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraDrvMux);
  const bool wasTc = uSlipStartOn || uOffroadOn || uEspOffOn;
  if (slipStart >= 0) {
    uSlipStartOn = (slipStart != 0);
    if (uSlipStartOn) { uOffroadOn = false; uEspOffOn = false; }
  }
  if (offroad >= 0) {
    uOffroadOn = (offroad != 0);
    if (uOffroadOn) { uSlipStartOn = false; uEspOffOn = false; }
  }
  if (espOff >= 0) {
    uEspOffOn = (espOff != 0);
    if (uEspOffOn) { uSlipStartOn = false; uOffroadOn = false; }
  }
  const bool nowTc = uSlipStartOn || uOffroadOn || uEspOffOn;
  if (wasTc && !nowTc) {
    // Explicitly send TC_NORMAL_SELECTED (0) for 3 s to request clean exit
    uTcRestoreUntilMs = now + 3000u;
  } else if (nowTc) {
    uTcRestoreUntilMs = 0u;
  }
  if (boost >= 0) {
    uBoostOn = (boost != 0);
  }
  portEXIT_CRITICAL(&ultraDrvMux);
}

// Compute effective drive mode currently applied to the vehicle:
//   0 = 舒适 (Chill), 1 = 运动 (Sport/Standard), 2 = 狂暴 (Performance/Boost), 255 = 未知
static uint8_t ultraDriveEffectiveModeSnapshot(uint8_t &stockOut) {
  portENTER_CRITICAL(&ultraDrvMux);
  const uint8_t stock = uStockDriveMode;
  const bool kdAct = uKdEnabled && uKdActive;
  const bool kdBst = uKdUseBoost;
  const bool bst = uBoostOn;
  portEXIT_CRITICAL(&ultraDrvMux);

  portENTER_CRITICAL(&stateMux);
  const bool apOrSummon = gateAPActive || gateSummoning;
  portEXIT_CRITICAL(&stateMux);

  stockOut = stock;
  if (!apOrSummon && (bst || kdAct)) {
    return (bst || kdBst) ? PEDAL_MAP_RAW_PERFORMANCE : PEDAL_MAP_RAW_SPORT;
  }
  return stock;
}

static void ultraDriveSend334(const uint8_t *tpl, uint8_t dlc, bool forceBoost, uint32_t epoch) {
  if (!tpl || dlc != 8u) return;
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      epoch != 0u && epoch == canTxBarrierState.epoch &&
      (P4_BODY != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = P4_BODY; // VehicleBus (CAN1) on both Standard 3/Y and Model Y L
    out.can_id = 0x334u;
    out.can_dlc = 8u;
    memcpy(out.data, tpl, 8u);
    const uint8_t targetRaw = forceBoost ? PEDAL_MAP_RAW_PERFORMANCE : PEDAL_MAP_RAW_SPORT;
    out.data[0] = (uint8_t)((out.data[0] & 0x9Fu) | ((targetRaw & 0x03u) << 5));
    portENTER_CRITICAL(&ultraDrvMux);
    const uint8_t nextCtr = (uint8_t)((u334Counter + 1u) & 0x0Fu);
    u334Counter = nextCtr;
    portEXIT_CRITICAL(&ultraDrvMux);
    out.data[6] = (uint8_t)((out.data[6] & 0x0Fu) | (nextCtr << 4));
    out.data[7] = 0u;
    out.data[7] = teslaAdditiveChecksumPure(0x334u, out.data);
    const esp_err_t err = p4CanSendFrame(&out);
    if (err == ESP_OK) {
      const uint32_t txNow = (uint32_t)millis();
      portENTER_CRITICAL(&ultraDrvMux);
      memcpy(u334LastTx, out.data, 8u);
      u334LastTxMs = txNow ? txNow : 1u;
      uDrvTxOk++;
      portEXIT_CRITICAL(&ultraDrvMux);
    } else {
      uDrvTxFail++;
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
}

static void ultraDriveObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                              const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (!data || dlc < 3u) return;

  // Verified brake pedal detection on P4_CHASSIS (0x145 ESP_status, 0x39D IBST_status)
  if (bus == P4_CHASSIS && ((id == 0x39Du && dlc == 5u) || (id == 0x145u && dlc == 8u))) {
    const LightingBrakeSignalPure sig = (id == 0x145u)
        ? lightingDecodeBrake145Pure(data, dlc)
        : lightingDecodeBrake39DPure(data, dlc);
    portENTER_CRITICAL(&ultraDrvMux);
    uKdBrakePressed = sig.brake;
    uKdBrakeMs = ms;
    if (sig.brake && uKdActive) {
      uKdActive = false;
      uKdHolding = false;
      uKdPreemptLeft = 0;
    }
    portEXIT_CRITICAL(&ultraDrvMux);
    return;
  }

  // 0x257 ID257DIspeed on P4_BODY / P4_PARTY: DI_vehicleSpeed 12|12@1+ (0.08, -40)
  if ((bus == P4_BODY || bus == P4_PARTY) && id == 0x257u && dlc >= 4u) {
    const uint16_t raw = (uint16_t)(((data[1] >> 4) & 0x0Fu) | ((uint16_t)data[2] << 4));
    if (raw >= 0xFFFu) return; // SNA
    int32_t kphX100 = (int32_t)raw * 8 - 4000;
    if (kphX100 < 0) kphX100 = 0;
    const uint16_t kph = (uint16_t)((kphX100 + 50) / 100);
    if (kph <= 350u) {
      portENTER_CRITICAL(&ultraDrvMux);
      uKdSpeedKph = kph;
      portEXIT_CRITICAL(&ultraDrvMux);
    }
    return;
  }

  // 0x118 ID118DriveSystemStatus on P4_BODY / P4_CHASSIS
  if ((bus == P4_BODY || bus == P4_CHASSIS) && id == 0x118u && dlc == 8u) {
    const uint8_t gear = (uint8_t)((data[2] >> 5) & 0x07u);
    if (gear == 0u || gear == 7u || data[4] == 255u) return;
    const bool brk118 = (((data[2] >> 3) & 0x03u) == 1u);
    const uint16_t pctRaw = (uint16_t)((uint16_t)data[4] * 4u + 5u) / 10u;
    const uint8_t pct = pctRaw > 100u ? 100u : (uint8_t)pctRaw;

    portENTER_CRITICAL(&stateMux);
    const bool apOn = gateAPActive;
    portEXIT_CRITICAL(&stateMux);

    portENTER_CRITICAL(&ultraDrvMux);
    const UltraKdPresetSpec sp = ultraKdPresetSpec(uKdPreset);
    uKdGear = gear;
    uKdPedalPct = pct;

    // Record pedal sample every >= 35 ms into 8-slot history (~280 ms window)
    const uint8_t prevIdx = (uint8_t)((uPedalHistIdx + 7u) & 7u);
    if (uPedalHist[prevIdx].ms == 0 || (uint32_t)(ms - uPedalHist[prevIdx].ms) >= 35u) {
      uPedalHist[uPedalHistIdx] = {ms, pct};
      uPedalHistIdx = (uint8_t)((uPedalHistIdx + 1u) & 7u);
    }

    uint8_t minRecent = pct;
    for (uint8_t i = 0; i < 8u; ++i) {
      if (uPedalHist[i].ms != 0 && (uint32_t)(ms - uPedalHist[i].ms) <= 220u) {
        if (uPedalHist[i].pct < minRecent) minRecent = uPedalHist[i].pct;
      }
    }
    const uint8_t delta200 = pct >= minRecent ? (uint8_t)(pct - minRecent) : 0u;
    const bool brakeActive = brk118 || (uKdBrakePressed && (uint32_t)(ms - uKdBrakeMs) <= 500u);

    if (!uKdEnabled || gear != 4u || apOn || brakeActive) {
      uKdActive = false;
      uKdHolding = false;
      uKdPreemptLeft = 0;
    } else {
      const bool depthHit = pct >= sp.depthPct;
      const bool rateHit = (pct >= sp.rateMinPct) && (delta200 >= sp.rateDeltaPct);
      const bool speedOk = uKdSpeedKph >= sp.minKph;
      if (!uKdActive) {
        if (speedOk && (depthHit || rateHit)) {
          uKdActive = true;
          uKdHolding = false;
          uKdTriggers++;
          uKdLastTriggerKind = depthHit ? 1u : 2u;
          uKdPreemptLeft = 3u;
          uKdPreemptLastMs = 0;
        }
      } else {
        if (pct >= sp.sustainPct) {
          uKdHolding = false;
        } else {
          if (!uKdHolding) {
            uKdHolding = true;
            uKdHoldStartMs = ms;
          } else if ((uint32_t)(ms - uKdHoldStartMs) >= (uint32_t)sp.holdSec * 1000u) {
            uKdActive = false;
            uKdHolding = false;
          }
        }
      }
    }
    portEXIT_CRITICAL(&ultraDrvMux);
    return;
  }

  // 0x2B6 ID2B6DI_chassisControlStatus (READ-ONLY feedback from Drive Inverter!):
  //   DI_tractionControlModeUI : 4|3@1+ (0=Normal, 1=Slip Start, 5=Dyno, 6=Offroad)
  if (bus == P4_BODY && id == 0x2B6u && dlc >= 2u) {
    const uint8_t tcUi = (uint8_t)((data[0] >> 4) & 0x07u);
    if (tcUi <= 6u) {
      portENTER_CRITICAL(&ultraDrvMux);
      uDiTcMode = tcUi;
      portEXIT_CRITICAL(&ultraDrvMux);
    }
    return;
  }

  // 0x293 ID293UI_chassisControl on P4_BODY (REAL traction control command!):
  //   UI_tractionControlMode   : 2|3@1+  (0=Normal, 1=SlipStart, 5=Dyno/ESP-Off, 6=Offroad)
  //   UI_chassisControlCounter : 52|4@1+
  //   UI_chassisControlChecksum: 56|8@1+ (teslaAdditiveChecksumPure(0x293))
  if (bus == P4_BODY && id == 0x293u && dlc == 8u) {
    if (data[7] != teslaAdditiveChecksumPure(0x293u, data)) return;
    portENTER_CRITICAL(&ultraDrvMux);
    const bool isEcho = (u293LastTxMs != 0u && (uint32_t)(ms - u293LastTxMs) <= 120u &&
                         memcmp(data, u293LastTx, 6u) == 0);
    const bool slip = uSlipStartOn, off = uOffroadOn, esp = uEspOffOn;
    const bool restoring = (uTcRestoreUntilMs != 0u && (int32_t)(uTcRestoreUntilMs - ms) > 0);
    if (uTcRestoreUntilMs != 0u && !restoring) uTcRestoreUntilMs = 0u;
    portEXIT_CRITICAL(&ultraDrvMux);
    if (isEcho || (!slip && !off && !esp && !restoring)) return;

    // Never override traction control during AP or Summon
    portENTER_CRITICAL(&stateMux);
    const bool apOrSummon = gateAPActive || gateSummoning;
    portEXIT_CRITICAL(&stateMux);
    if (apOrSummon) return;

    const uint8_t targetTc = slip ? 1u : off ? 6u : esp ? 5u : 0u;
    if (!restoring && ((data[0] >> 2) & 0x07u) == targetTc) return;

    if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
    if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
        epoch != 0u && epoch == canTxBarrierState.epoch &&
        (P4_BODY != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
      CanFrame out = {};
      out.bus = P4_BODY;
      out.can_id = 0x293u;
      out.can_dlc = 8u;
      memcpy(out.data, data, 8u);
      out.data[0] = (uint8_t)((out.data[0] & 0xE3u) | ((targetTc & 0x07u) << 2));
      const uint8_t nextCtr = (uint8_t)(((out.data[6] >> 4) + 1u) & 0x0Fu);
      out.data[6] = (uint8_t)((out.data[6] & 0x0Fu) | (nextCtr << 4));
      out.data[7] = 0u;
      out.data[7] = teslaAdditiveChecksumPure(0x293u, out.data);
      const esp_err_t err = p4CanSendFrame(&out);
      if (err == ESP_OK) {
        const uint32_t txNow = (uint32_t)millis();
        portENTER_CRITICAL(&ultraDrvMux);
        memcpy(u293LastTx, out.data, 8u);
        u293LastTxMs = txNow ? txNow : 1u;
        u293TxOk++;
        uDrvTxOk++;
        portEXIT_CRITICAL(&ultraDrvMux);
      } else {
        uDrvTxFail++;
      }
    }
    xSemaphoreGive(canTxBarrierMutex);
    return;
  }

  // 0x334 UI_powertrainControl on P4_BODY: read stock drive mode & echo when active
  if (bus == P4_BODY && id == 0x334u && dlc == 8u) {
    if (data[7] != teslaAdditiveChecksumPure(0x334u, data)) return;
    portENTER_CRITICAL(&ultraDrvMux);
    const bool isEcho = (u334LastTxMs != 0u && (uint32_t)(ms - u334LastTxMs) <= 120u &&
                         memcmp(data, u334LastTx, 6u) == 0);
    if (!isEcho) {
      memcpy(u334Tpl, data, 8u);
      u334TplDlc = 8u;
      u334TplMs = ms;
      u334Counter = (uint8_t)((data[6] >> 4) & 0x0Fu);
      const uint8_t rawMode = (uint8_t)((data[0] >> 5) & 0x03u);
      if (rawMode <= PEDAL_MAP_RAW_PERFORMANCE) {
        uStockDriveMode = rawMode;
        uStockDriveModeMs = ms ? ms : 1u;
      }
    }
    const bool boost = uBoostOn;
    const bool kd = uKdEnabled && uKdActive;
    const bool kdBoost = uKdUseBoost;
    portEXIT_CRITICAL(&ultraDrvMux);
    if (isEcho || (!boost && !kd)) return;
    portENTER_CRITICAL(&stateMux);
    const bool apOrSummon = gateAPActive || gateSummoning;
    portEXIT_CRITICAL(&stateMux);
    if (apOrSummon) return;
    ultraDriveSend334(data, 8u, boost || kdBoost, epoch);
  }
}

// Called from CAN-B service loop: fires immediate 20 ms preemptive burst on trigger
static void ultraDriveTick() {
  const uint32_t now = (uint32_t)millis();
  uint8_t tpl[8] = {};
  uint8_t dlc = 0;
  bool fire = false, forceBoost = false;
  portENTER_CRITICAL(&ultraDrvMux);
  if (uKdPreemptLeft > 0u && uKdActive && u334TplDlc == 8u &&
      (uint32_t)(now - u334TplMs) <= 3000u &&
      (uKdPreemptLastMs == 0u || (uint32_t)(now - uKdPreemptLastMs) >= 20u)) {
    memcpy(tpl, u334Tpl, 8u);
    dlc = 8u;
    forceBoost = uBoostOn || uKdUseBoost;
    uKdPreemptLeft--;
    uKdPreemptLastMs = now ? now : 1u;
    fire = true;
  }
  portEXIT_CRITICAL(&ultraDrvMux);
  if (fire) ultraDriveSend334(tpl, dlc, forceBoost, canTxEpochSnapshot());
}

static String ultraDriveStatsJson() {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraDrvMux);
  const bool kdOn = uKdEnabled, kdAct = uKdActive, kdHold = uKdHolding, kdBst = uKdUseBoost;
  const uint8_t preset = uKdPreset;
  const UltraKdPresetSpec sp = ultraKdPresetSpec(preset);
  const uint8_t ped = uKdPedalPct, gear = uKdGear, trigKind = uKdLastTriggerKind;
  const uint16_t kph = uKdSpeedKph;
  const uint32_t trig = uKdTriggers;
  const bool brk = uKdBrakePressed && (uint32_t)(now - uKdBrakeMs) <= 500u;
  uint32_t holdRemMs = 0;
  if (kdAct && kdHold) {
    const uint32_t lim = (uint32_t)sp.holdSec * 1000u;
    const uint32_t el = (uint32_t)(now - uKdHoldStartMs);
    holdRemMs = el < lim ? (lim - el) : 0u;
  }
  const bool slip = uSlipStartOn, off = uOffroadOn, esp = uEspOffOn, bst = uBoostOn;
  const uint8_t diTc = uDiTcMode;
  const uint32_t tx293 = u293TxOk;
  portEXIT_CRITICAL(&ultraDrvMux);

  portENTER_CRITICAL(&stateMux);
  const bool apOn = gateAPActive;
  portEXIT_CRITICAL(&stateMux);

  uint8_t stockMode = 255;
  const uint8_t activeMode = ultraDriveEffectiveModeSnapshot(stockMode);

  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("kdEnabled", kdOn);
  jw.u32("kdPreset", preset);       // 0=柔和, 1=均衡, 2=激进
  jw.boolean("kdActive", kdAct);
  jw.boolean("kdHolding", kdHold);
  jw.u32("kdHoldRemMs", holdRemMs);
  jw.boolean("kdUseBoost", kdBst);
  jw.u32("kdTriggerKind", trigKind);
  jw.u32("stockMode", stockMode);   // 0=舒适, 1=运动, 2=狂暴, 255=未读取
  jw.u32("activeMode", activeMode); // 0=舒适, 1=运动, 2=狂暴, 255=未读取
  jw.boolean("brakePressed", brk);
  jw.boolean("apActive", apOn);
  jw.u32("pedalPct", ped);
  jw.u32("speedKph", kph);
  jw.u32("gear", gear);
  jw.u32("kdTriggers", trig);
  jw.boolean("slipStart", slip);
  jw.boolean("offroad", off);
  jw.boolean("espOff", esp);
  jw.boolean("boost", bst);
  jw.u32("diTcMode", diTc);
  jw.u32("tx293", tx293);
  jw.u32("txOk", uDrvTxOk);
  jw.u32("txFail", uDrvTxFail);
  jw.finish();
  return json;
}
