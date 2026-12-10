#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — ESP32-P4 Chip Thermal Monitor & Reboot Black-Box
//
// 1) Internal Hardware Temperature Sensor (driver/temperature_sensor.h):
//    - Auto-ranging between [-10, 80]°C (±1°C winter/daily precision)
//      and [20, 100]°C (summer hot cabin protection up to 100°C).
//    - Periodic 2 s sampling in loop(), tracks live temp, session peak,
//      and thermal alert level (0=Normal, 1=Warm >=65°C, 2=Hot >=78°C).
//
// 2) Persistent 12-Entry Reboot Black-Box ("ultra" / "rbLog"):
//    - Uses an RTC_NOINIT_ATTR CRC32-protected breadcrumb updated every
//      2 s so even after Panic / WDT / Brownout resets, the next boot
//      records exact pre-crash uptime, chip temperature, and free heap.
//    - Also records per-boot cold-start metrics (Fast-Boot hit flag,
//      CAN-ready latency in 0.1 ms, 0x331 boot-prime latency in 0.1 ms).
//    - Written once per boot AFTER CAN tasks are live (0 ms CAN impact).
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include <nvs.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <driver/temperature_sensor.h>
#include <string.h>

static constexpr const char *ULTRA_BOARD_NVS_NS  = "ultra";
static constexpr const char *ULTRA_BOARD_NVS_KEY = "rbLog";
static constexpr uint32_t ULTRA_BOARD_LOG_MAGIC  = 0x46344242u; // "F4BB"
static constexpr uint16_t ULTRA_BOARD_LOG_VER    = 1u;
static constexpr uint8_t  ULTRA_BOARD_LOG_CAP    = 12u;
static constexpr uint32_t ULTRA_RTC_BREAD_MAGIC  = 0x46343034u; // "F404"
static constexpr int16_t  ULTRA_TEMP_INVALID_X10 = -32768;

static constexpr uint8_t ULTRA_RB_FLAG_FASTBOOT  = 0x01u;
static constexpr uint8_t ULTRA_RB_FLAG_PREV_RTC  = 0x02u;
static constexpr uint8_t ULTRA_RB_FLAG_PRIME_OK  = 0x04u;

struct __attribute__((packed)) UltraRtcBreadcrumb {
  uint32_t magic;
  uint32_t bootSeq;
  uint32_t uptimeSec;
  int16_t  chipTempCx10;
  uint16_t freeHeapKb;
  uint16_t minFreeHeapKb;
  uint16_t reserved;
  uint32_t crc32;
};

struct __attribute__((packed)) UltraRebootEntry {
  uint32_t bootSeq;
  uint8_t  resetReason;
  uint8_t  flags;
  uint16_t bootCanMsX10;    // 0.1 ms units (e.g. 42 = 4.2 ms), 0xFFFF = N/A
  uint16_t bootPrimeMsX10;  // 0.1 ms units, 0xFFFF = not primed
  int16_t  prevTempCx10;    // 0.1 °C, ULTRA_TEMP_INVALID_X10 if unknown
  uint32_t prevUptimeSec;
  uint16_t prevHeapKb;
  uint16_t curFreeHeapKb;
};

struct __attribute__((packed)) UltraRebootLogBlob {
  uint32_t magic;
  uint16_t version;
  uint8_t  head;            // next write index [0..ULTRA_BOARD_LOG_CAP-1]
  uint8_t  count;           // valid entries [0..ULTRA_BOARD_LOG_CAP]
  uint32_t totalBoots;
  UltraRebootEntry entries[ULTRA_BOARD_LOG_CAP];
  uint32_t crc32;
};

static RTC_NOINIT_ATTR UltraRtcBreadcrumb uRtcBread;

static portMUX_TYPE uBoardMux = portMUX_INITIALIZER_UNLOCKED;
static temperature_sensor_handle_t uTempHandle = nullptr;
static bool     uTempHighRange    = false; // false=[-10,80], true=[20,100]
static bool     uTempValid        = false;
static int16_t  uChipTempCx10     = ULTRA_TEMP_INVALID_X10;
static int16_t  uChipPeakCx10     = ULTRA_TEMP_INVALID_X10;
static uint32_t uTempLastSampleMs = 0;
static uint32_t uBoardBootSeq     = 0;
static uint8_t  uBoardResetReason = 0;
static UltraRebootLogBlob uBoardLogCache = {};
static bool     uBoardLogLoaded   = false;

static uint32_t ultraBoardCrc32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

static const char *ultraBoardResetReasonZh(uint8_t r) {
  switch ((esp_reset_reason_t)r) {
    case ESP_RST_POWERON:   return "正常上电 (冷启动)";
    case ESP_RST_EXT:       return "外部引脚复位";
    case ESP_RST_SW:        return "软件重启 (主动/OTA)";
    case ESP_RST_PANIC:     return "异常崩溃 (Panic)";
    case ESP_RST_INT_WDT:   return "中断看门狗超时";
    case ESP_RST_TASK_WDT:  return "任务看门狗超时";
    case ESP_RST_WDT:       return "系统看门狗复位";
    case ESP_RST_DEEPSLEEP: return "深度睡眠唤醒";
    case ESP_RST_BROWNOUT:  return "供电欠压 (Brownout)";
    case ESP_RST_SDIO:      return "SDIO 复位";
    case ESP_RST_USB:       return "USB 触发复位";
    case ESP_RST_JTAG:      return "JTAG 调试复位";
    default:                return "其他 / 未知复位";
  }
}

static uint8_t ultraBoardResetSeverity(uint8_t r) {
  switch ((esp_reset_reason_t)r) {
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
    case ESP_RST_BROWNOUT:
      return 2u; // critical / fault
    case ESP_RST_SW:
    case ESP_RST_EXT:
    case ESP_RST_USB:
      return 1u; // intentional / soft
    default:
      return 0u; // normal power-on
  }
}

static uint8_t ultraBoardThermalLevel(int16_t tempCx10) {
  if (tempCx10 == ULTRA_TEMP_INVALID_X10) return 0u;
  if (tempCx10 >= 780) return 2u;
  if (tempCx10 >= 650) return 1u;
  return 0u;
}

static bool ultraBoardTempInstallRange(bool highRange) {
  if (uTempHandle) {
    (void)temperature_sensor_disable(uTempHandle);
    (void)temperature_sensor_uninstall(uTempHandle);
    uTempHandle = nullptr;
  }
  const int rMin = highRange ? 20 : -10;
  const int rMax = highRange ? 100 : 80;
  temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(rMin, rMax);
  if (temperature_sensor_install(&cfg, &uTempHandle) != ESP_OK || !uTempHandle) {
    uTempHandle = nullptr;
    return false;
  }
  if (temperature_sensor_enable(uTempHandle) != ESP_OK) {
    (void)temperature_sensor_uninstall(uTempHandle);
    uTempHandle = nullptr;
    return false;
  }
  uTempHighRange = highRange;
  return true;
}

static void ultraBoardSampleTempNow() {
  if (!uTempHandle) return;
  float celsius = 0.0f;
  esp_err_t err = temperature_sensor_get_celsius(uTempHandle, &celsius);
  if (err != ESP_OK && !uTempHighRange) {
    // Out-of-range in hot cabin: switch to [20, 100]°C and retry immediately.
    if (ultraBoardTempInstallRange(true)) {
      err = temperature_sensor_get_celsius(uTempHandle, &celsius);
    }
  }
  if (err != ESP_OK || !isfinite(celsius) || celsius < -40.0f || celsius > 130.0f) return;

  const int16_t tX10 = (int16_t)lroundf(celsius * 10.0f);
  portENTER_CRITICAL(&uBoardMux);
  uChipTempCx10 = tX10;
  if (!uTempValid || tX10 > uChipPeakCx10) uChipPeakCx10 = tX10;
  uTempValid = true;
  portEXIT_CRITICAL(&uBoardMux);

  // Hysteresis auto-ranging for optimal accuracy in both hot summer and cold winter.
  if (!uTempHighRange && tX10 >= 750) {
    (void)ultraBoardTempInstallRange(true);
  } else if (uTempHighRange && tX10 <= 620) {
    (void)ultraBoardTempInstallRange(false);
  }
}

static void ultraBoardTempInit() {
  if (!ultraBoardTempInstallRange(false)) {
    (void)ultraBoardTempInstallRange(true);
  }
  ultraBoardSampleTempNow();
  uTempLastSampleMs = (uint32_t)millis();
}

static void ultraBoardWriteRtcBreadcrumb() {
  int16_t tempSnap = ULTRA_TEMP_INVALID_X10;
  portENTER_CRITICAL(&uBoardMux);
  tempSnap = uTempValid ? uChipTempCx10 : ULTRA_TEMP_INVALID_X10;
  portEXIT_CRITICAL(&uBoardMux);

  UltraRtcBreadcrumb b{};
  b.magic         = ULTRA_RTC_BREAD_MAGIC;
  b.bootSeq       = uBoardBootSeq;
  b.uptimeSec     = (uint32_t)(millis() / 1000UL);
  b.chipTempCx10  = tempSnap;
  b.freeHeapKb    = (uint16_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024u);
  b.minFreeHeapKb = (uint16_t)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024u);
  b.crc32         = ultraBoardCrc32(reinterpret_cast<const uint8_t *>(&b),
                                    sizeof(b) - sizeof(b.crc32));
  uRtcBread = b;
}

static bool ultraBoardLoadLogFromNvs(UltraRebootLogBlob &out) {
  memset(&out, 0, sizeof(out));
  nvs_handle_t h;
  if (nvs_open(ULTRA_BOARD_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
  size_t sz = sizeof(out);
  const esp_err_t err = nvs_get_blob(h, ULTRA_BOARD_NVS_KEY, &out, &sz);
  nvs_close(h);
  if (err != ESP_OK || sz != sizeof(out)) return false;
  if (out.magic != ULTRA_BOARD_LOG_MAGIC ||
      out.version != ULTRA_BOARD_LOG_VER ||
      out.head >= ULTRA_BOARD_LOG_CAP ||
      out.count > ULTRA_BOARD_LOG_CAP) {
    return false;
  }
  const uint32_t crc = ultraBoardCrc32(reinterpret_cast<const uint8_t *>(&out),
                                       sizeof(out) - sizeof(out.crc32));
  return crc == out.crc32;
}

static bool ultraBoardSaveLogToNvs(UltraRebootLogBlob &blob) {
  blob.magic   = ULTRA_BOARD_LOG_MAGIC;
  blob.version = ULTRA_BOARD_LOG_VER;
  blob.crc32   = ultraBoardCrc32(reinterpret_cast<const uint8_t *>(&blob),
                                 sizeof(blob) - sizeof(blob.crc32));
  nvs_handle_t h;
  if (nvs_open(ULTRA_BOARD_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
  const esp_err_t w = nvs_set_blob(h, ULTRA_BOARD_NVS_KEY, &blob, sizeof(blob));
  const esp_err_t c = (w == ESP_OK) ? nvs_commit(h) : w;
  nvs_close(h);
  return c == ESP_OK;
}

static uint16_t ultraBoardUsToTenthsMs(uint32_t us) {
  if (us == 0u) return 0xFFFFu;
  const uint32_t tenths = (us + 50u) / 100u;
  return (tenths > 65534u) ? 65534u : (uint16_t)tenths;
}

// Call once per boot AFTER CAN controllers & tasks are already running
// (zero latency added to cold-boot CAN startup).
static void ultraBoardRecordBoot() {
  const esp_reset_reason_t reason = esp_reset_reason();
  uBoardResetReason = (uint8_t)reason;

  // Read pre-reboot RTC breadcrumb before overwriting it.
  bool prevRtcValid = false;
  UltraRtcBreadcrumb prev = uRtcBread;
  if (reason != ESP_RST_POWERON && prev.magic == ULTRA_RTC_BREAD_MAGIC) {
    const uint32_t crc = ultraBoardCrc32(reinterpret_cast<const uint8_t *>(&prev),
                                         sizeof(prev) - sizeof(prev.crc32));
    if (crc == prev.crc32) prevRtcValid = true;
  }

  UltraRebootLogBlob log{};
  if (!ultraBoardLoadLogFromNvs(log)) {
    memset(&log, 0, sizeof(log));
    log.magic   = ULTRA_BOARD_LOG_MAGIC;
    log.version = ULTRA_BOARD_LOG_VER;
  }
  log.totalBoots++;
  uBoardBootSeq = log.totalBoots;

  UltraRebootEntry e{};
  e.bootSeq        = log.totalBoots;
  e.resetReason    = uBoardResetReason;
  e.flags          = (uFastBootHit ? ULTRA_RB_FLAG_FASTBOOT : 0u) |
                     (prevRtcValid ? ULTRA_RB_FLAG_PREV_RTC : 0u) |
                     (eapNrBootPrimeOk ? ULTRA_RB_FLAG_PRIME_OK : 0u);
  e.bootCanMsX10   = ultraBoardUsToTenthsMs(uBootCanReadyUs);
  e.bootPrimeMsX10 = uBootPrimeRecorded ? ultraBoardUsToTenthsMs(uBootPrimeUs) : 0xFFFFu;
  e.prevTempCx10   = prevRtcValid ? prev.chipTempCx10 : ULTRA_TEMP_INVALID_X10;
  e.prevUptimeSec  = prevRtcValid ? prev.uptimeSec : 0u;
  e.prevHeapKb     = prevRtcValid ? prev.freeHeapKb : 0u;
  e.curFreeHeapKb  = (uint16_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024u);

  log.entries[log.head] = e;
  log.head = (uint8_t)((log.head + 1u) % ULTRA_BOARD_LOG_CAP);
  if (log.count < ULTRA_BOARD_LOG_CAP) log.count++;

  (void)ultraBoardSaveLogToNvs(log);

  portENTER_CRITICAL(&uBoardMux);
  uBoardLogCache  = log;
  uBoardLogLoaded = true;
  portEXIT_CRITICAL(&uBoardMux);

  // Start fresh breadcrumb for the current session.
  ultraBoardWriteRtcBreadcrumb();
}

static bool ultraBoardClearLog() {
  UltraRebootLogBlob log{};
  log.magic      = ULTRA_BOARD_LOG_MAGIC;
  log.version    = ULTRA_BOARD_LOG_VER;
  log.totalBoots = uBoardBootSeq;
  log.head       = 0;
  log.count      = 0;
  const bool ok = ultraBoardSaveLogToNvs(log);
  if (ok) {
    portENTER_CRITICAL(&uBoardMux);
    uBoardLogCache  = log;
    uBoardLogLoaded = true;
    portEXIT_CRITICAL(&uBoardMux);
  }
  return ok;
}

static void ultraBoardDiagTick() {
  const uint32_t now = (uint32_t)millis();
  if ((uint32_t)(now - uTempLastSampleMs) < 2000u) return;
  uTempLastSampleMs = now;
  ultraBoardSampleTempNow();
  ultraBoardWriteRtcBreadcrumb();
}

// Compact JSON snippet embedded into /api/snapshot?groups=home-fast and heartbeat
// so the header temperature pill stays live with zero extra HTTP requests.
static String ultraBoardPillJson() {
  bool valid = false;
  int16_t tX10 = ULTRA_TEMP_INVALID_X10;
  portENTER_CRITICAL(&uBoardMux);
  valid = uTempValid;
  tX10  = uChipTempCx10;
  portEXIT_CRITICAL(&uBoardMux);

  char buf[128];
  if (valid) {
    snprintf(buf, sizeof(buf),
             "{\"tempValid\":true,\"chipTempC\":%.1f,\"thermalLevel\":%u,\"fastBootHit\":%s,\"bootCanMs\":%.1f}",
             (double)tX10 / 10.0,
             (unsigned)ultraBoardThermalLevel(tX10),
             uFastBootHit ? "true" : "false",
             (double)uBootCanReadyUs / 1000.0);
  } else {
    snprintf(buf, sizeof(buf),
             "{\"tempValid\":false,\"chipTempC\":0,\"thermalLevel\":0,\"fastBootHit\":%s,\"bootCanMs\":%.1f}",
             uFastBootHit ? "true" : "false",
             (double)uBootCanReadyUs / 1000.0);
  }
  return String(buf);
}

static String ultraBoardStatsJson() {
  bool valid = false;
  int16_t tX10 = ULTRA_TEMP_INVALID_X10, peakX10 = ULTRA_TEMP_INVALID_X10;
  UltraRebootLogBlob log{};
  bool loaded = false;
  portENTER_CRITICAL(&uBoardMux);
  valid   = uTempValid;
  tX10    = uChipTempCx10;
  peakX10 = uChipPeakCx10;
  log     = uBoardLogCache;
  loaded  = uBoardLogLoaded;
  portEXIT_CRITICAL(&uBoardMux);

  const uint32_t freeHeapKb = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024u);
  const uint32_t minHeapKb  = (uint32_t)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024u);
  const uint32_t psramFreeKb = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024u);
  const uint32_t uptimeSec  = (uint32_t)(millis() / 1000UL);

  String j;
  j.reserve(1600);
  char hdr[512];
  snprintf(hdr, sizeof(hdr),
           "{\"ok\":true,\"tempValid\":%s,\"chipTempC\":%.1f,\"chipPeakC\":%.1f,"
           "\"thermalLevel\":%u,\"tempRange\":\"%s\","
           "\"fastBootHit\":%s,\"snapshotReady\":%s,"
           "\"bootCanUs\":%lu,\"bootPrimeUs\":%lu,\"bootPrimeOk\":%s,\"bootFullSetupUs\":%lu,"
           "\"resetReasonCode\":%u,\"resetReasonName\":\"%s\",\"resetSeverity\":%u,"
           "\"bootCount\":%lu,\"uptimeSec\":%lu,\"freeHeapKb\":%lu,\"minFreeHeapKb\":%lu,\"psramFreeKb\":%lu,"
           "\"records\":[",
           valid ? "true" : "false",
           valid ? ((double)tX10 / 10.0) : 0.0,
           valid ? ((double)peakX10 / 10.0) : 0.0,
           (unsigned)ultraBoardThermalLevel(tX10),
           uTempHighRange ? "20..100°C" : "-10..80°C",
           uFastBootHit ? "true" : "false",
           uFastBootSnapshotOk ? "true" : "false",
           (unsigned long)uBootCanReadyUs,
           (unsigned long)(uBootPrimeRecorded ? uBootPrimeUs : 0u),
           eapNrBootPrimeOk ? "true" : "false",
           (unsigned long)uBootFullSetupUs,
           (unsigned)uBoardResetReason,
           ultraBoardResetReasonZh(uBoardResetReason),
           (unsigned)ultraBoardResetSeverity(uBoardResetReason),
           (unsigned long)(loaded ? log.totalBoots : uBoardBootSeq),
           (unsigned long)uptimeSec,
           (unsigned long)freeHeapKb,
           (unsigned long)minHeapKb,
           (unsigned long)psramFreeKb);
  j += hdr;

  if (loaded && log.count > 0u) {
    // Emit newest first.
    for (uint8_t i = 0; i < log.count; ++i) {
      const uint8_t idx = (uint8_t)((log.head + ULTRA_BOARD_LOG_CAP - 1u - i) % ULTRA_BOARD_LOG_CAP);
      const UltraRebootEntry &e = log.entries[idx];
      if (i > 0u) j += ',';
      char row[260], canBuf[12], primeBuf[12], tempBuf[12];
      const bool hasCan   = (e.bootCanMsX10 != 0xFFFFu);
      const bool hasPrime = (e.bootPrimeMsX10 != 0xFFFFu);
      const bool hasPrev  = (e.flags & ULTRA_RB_FLAG_PREV_RTC) != 0u;
      const bool hasTemp  = hasPrev && (e.prevTempCx10 != ULTRA_TEMP_INVALID_X10);
      if (hasCan) snprintf(canBuf, sizeof(canBuf), "%.1f", (double)e.bootCanMsX10 / 10.0);
      else strcpy(canBuf, "null");
      if (hasPrime) snprintf(primeBuf, sizeof(primeBuf), "%.1f", (double)e.bootPrimeMsX10 / 10.0);
      else strcpy(primeBuf, "null");
      if (hasTemp) snprintf(tempBuf, sizeof(tempBuf), "%.1f", (double)e.prevTempCx10 / 10.0);
      else strcpy(tempBuf, "null");
      snprintf(row, sizeof(row),
               "{\"seq\":%lu,\"reasonCode\":%u,\"reason\":\"%s\",\"severity\":%u,"
               "\"fastBoot\":%s,\"primeOk\":%s,\"canMs\":%s,\"primeMs\":%s,"
               "\"prevValid\":%s,\"prevUptimeSec\":%lu,\"prevTempC\":%s,"
               "\"prevHeapKb\":%u,\"curHeapKb\":%u}",
               (unsigned long)e.bootSeq,
               (unsigned)e.resetReason,
               ultraBoardResetReasonZh(e.resetReason),
               (unsigned)ultraBoardResetSeverity(e.resetReason),
               (e.flags & ULTRA_RB_FLAG_FASTBOOT) ? "true" : "false",
               (e.flags & ULTRA_RB_FLAG_PRIME_OK) ? "true" : "false",
               canBuf,
               primeBuf,
               hasPrev ? "true" : "false",
               (unsigned long)e.prevUptimeSec,
               tempBuf,
               (unsigned)e.prevHeapKb,
               (unsigned)e.curFreeHeapKb);
      j += row;
    }
  }
  j += "]}";
  return j;
}
