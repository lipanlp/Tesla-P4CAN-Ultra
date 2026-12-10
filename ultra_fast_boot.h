#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — CAN-First Cold Boot & Fast-Boot Snapshot
//
// Stores a CRC32-verified, firmware-version-bound single NVS blob
// ("p4meta" / "fastboot") containing only the critical fields needed
// to bring up all 3 native TWAI CAN controllers and prime 0x331
// within ~3–8 ms of ESP32-P4 boot, ahead of full NVS config loading,
// ESP-Hosted C5/C6 SDIO init, Wi-Fi AP, and BLE.
//
// Safety guarantees:
//   - Bound to FW_VERSION hash: any OTA update invalidates snapshot
//     automatically and rebuilds it cleanly on first boot.
//   - Validated against vehicleProfileValid / Topology / Turn /
//     p4CanGpioMapValidPure + IEEE CRC32 before trusting any byte.
//   - Full authoritative NVS config loaders still run immediately
//     after CAN RX tasks start, ensuring zero schema drift.
//   - Stored in "p4meta" so Factory Reset & Keep-BLE Reset wipe it
//     automatically; profile/GPIO/settings resets invalidate it.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include <nvs.h>
#include <esp_timer.h>
#include <string.h>

static constexpr const char *ULTRA_FASTBOOT_NS  = "p4meta";
static constexpr const char *ULTRA_FASTBOOT_KEY = "fastboot";
static constexpr uint32_t ULTRA_FASTBOOT_MAGIC  = 0x50344642u; // "P4FB"
static constexpr uint16_t ULTRA_FASTBOOT_VER    = 1u;

struct __attribute__((packed)) UltraFastBootBlob {
  uint32_t magic;
  uint16_t version;
  uint16_t structSize;
  uint32_t fwHash;
  uint8_t  profile;
  uint8_t  topology;
  uint8_t  turnVariant;
  uint8_t  canTxPins[3];
  uint8_t  canRxPins[3];
  uint8_t  usbPassive;
  uint8_t  chinaRestore;
  uint8_t  eapNrOn;
  uint8_t  eapFrameValid;
  uint8_t  eapFrameLen;
  uint8_t  eapFrame[8];
  uint32_t crc32;
};

static volatile bool     uFastBootHit         = false;
static volatile bool     uFastBootSnapshotOk  = false;
static volatile uint32_t uBootCanReadyUs      = 0;
static volatile uint32_t uBootPrimeUs         = 0;
static volatile bool     uBootPrimeRecorded   = false;
static volatile uint32_t uBootFullSetupUs     = 0;

static uint32_t ultraFastBootFnv1a(const char *s) {
  uint32_t h = 2166136261u;
  if (!s) return h;
  while (*s) {
    h ^= (uint8_t)(*s++);
    h *= 16777619u;
  }
  return h;
}

static uint32_t ultraFastBootCrc32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

static bool ultraFastBootTryLoad(UltraFastBootBlob &out) {
  memset(&out, 0, sizeof(out));
  nvs_handle_t h;
  if (nvs_open(ULTRA_FASTBOOT_NS, NVS_READONLY, &h) != ESP_OK) return false;
  size_t sz = sizeof(out);
  const esp_err_t err = nvs_get_blob(h, ULTRA_FASTBOOT_KEY, &out, &sz);
  nvs_close(h);
  if (err != ESP_OK || sz != sizeof(out)) return false;
  if (out.magic != ULTRA_FASTBOOT_MAGIC ||
      out.version != ULTRA_FASTBOOT_VER ||
      out.structSize != sizeof(out)) return false;
  if (out.fwHash != ultraFastBootFnv1a(FW_VERSION)) return false;
  const uint32_t expectedCrc =
      ultraFastBootCrc32(reinterpret_cast<const uint8_t *>(&out),
                         sizeof(out) - sizeof(out.crc32));
  if (out.crc32 != expectedCrc) return false;

  if (!vehicleProfileValid(out.profile) ||
      !vehicleProfileTopologyValid(out.profile, out.topology) ||
      !vehicleProfileTurnValid(out.profile, out.topology, out.turnVariant)) {
    return false;
  }
  P4CanGpioMap map{};
  for (uint8_t i = 0; i < 3; ++i) {
    map.tx[i] = out.canTxPins[i];
    map.rx[i] = out.canRxPins[i];
  }
  if (!p4CanGpioMapValidPure(map)) return false;
  if (out.eapFrameLen > 8u) return false;
  return true;
}

static void ultraFastBootApply(const UltraFastBootBlob &b) {
  activeVehicleProfile    = b.profile;
  activeVehicleTopology   = b.topology;
  activeTurnSignalVariant = b.turnVariant;
  vehicleProfileSetupMode = false;
  vehicleProfileNvsError  = false;
  for (uint8_t i = 0; i < 3; ++i) {
    p4CanTxPins[i] = b.canTxPins[i];
    p4CanRxPins[i] = b.canRxPins[i];
  }
  p4CanGpioLastError = "";
  p4CanGpioValid = true;
  __atomic_store_n(&canUsbPassiveMode, b.usbPassive != 0u, __ATOMIC_RELEASE);

  portENTER_CRITICAL(&serviceSettingsMux);
  chinaRestoreEnabled = (b.chinaRestore != 0u);
  eapNrEnabled        = (b.eapNrOn != 0u);
  portEXIT_CRITICAL(&serviceSettingsMux);

  if (b.eapFrameValid && b.eapFrameLen >= 1u && b.eapFrameLen <= 8u) {
    for (uint8_t i = 0; i < b.eapFrameLen; ++i) eapNrFrame[i] = b.eapFrame[i];
    eapNrFrameLen   = b.eapFrameLen;
    eapNrFrameValid = true;
    eapNrPersisted  = true;
  }
  uFastBootHit        = true;
  uFastBootSnapshotOk = true;
}

static bool ultraFastBootSave() {
  if (vehicleProfileSetupMode || vehicleProfileNvsError || !p4CanGpioValid) return false;
  if (!vehicleProfileValid(activeVehicleProfile) ||
      !vehicleProfileTopologyValid(activeVehicleProfile, activeVehicleTopology) ||
      !vehicleProfileTurnValid(activeVehicleProfile, activeVehicleTopology, activeTurnSignalVariant)) {
    return false;
  }
  UltraFastBootBlob b{};
  b.magic       = ULTRA_FASTBOOT_MAGIC;
  b.version     = ULTRA_FASTBOOT_VER;
  b.structSize  = sizeof(b);
  b.fwHash      = ultraFastBootFnv1a(FW_VERSION);
  b.profile     = activeVehicleProfile;
  b.topology    = activeVehicleTopology;
  b.turnVariant = activeTurnSignalVariant;
  for (uint8_t i = 0; i < 3; ++i) {
    b.canTxPins[i] = (uint8_t)p4CanTxPins[i];
    b.canRxPins[i] = (uint8_t)p4CanRxPins[i];
  }
  b.usbPassive = canUsbPassive() ? 1u : 0u;

  portENTER_CRITICAL(&serviceSettingsMux);
  b.chinaRestore = chinaRestoreEnabled ? 1u : 0u;
  b.eapNrOn      = eapNrEnabled ? 1u : 0u;
  portEXIT_CRITICAL(&serviceSettingsMux);

  b.eapFrameValid = eapNrFrameValid ? 1u : 0u;
  b.eapFrameLen   = (eapNrFrameValid && eapNrFrameLen <= 8u) ? eapNrFrameLen : 0u;
  for (uint8_t i = 0; i < b.eapFrameLen; ++i) b.eapFrame[i] = eapNrFrame[i];

  b.crc32 = ultraFastBootCrc32(reinterpret_cast<const uint8_t *>(&b),
                               sizeof(b) - sizeof(b.crc32));

  // Avoid unnecessary flash wear if identical snapshot is already stored.
  UltraFastBootBlob existing{};
  if (ultraFastBootTryLoad(existing) && memcmp(&existing, &b, sizeof(b)) == 0) {
    uFastBootSnapshotOk = true;
    return true;
  }

  nvs_handle_t h;
  if (nvs_open(ULTRA_FASTBOOT_NS, NVS_READWRITE, &h) != ESP_OK) return false;
  const esp_err_t w = nvs_set_blob(h, ULTRA_FASTBOOT_KEY, &b, sizeof(b));
  const esp_err_t c = (w == ESP_OK) ? nvs_commit(h) : w;
  nvs_close(h);
  if (c == ESP_OK) {
    uFastBootSnapshotOk = true;
    return true;
  }
  return false;
}

static void ultraFastBootInvalidate() {
  uFastBootSnapshotOk = false;
  nvs_handle_t h;
  if (nvs_open(ULTRA_FASTBOOT_NS, NVS_READWRITE, &h) != ESP_OK) return;
  const esp_err_t e = nvs_erase_key(h, ULTRA_FASTBOOT_KEY);
  if (e == ESP_OK) (void)nvs_commit(h);
  nvs_close(h);
}
