#pragma once

// ============================================================
// OTA SAFETY GUARDS
// ============================================================
// 1. Board marker: every build carries "CRZ-FW-DEVICE:<FW_DEVICE_TYPE>;".
//    A downloaded image is installed only if it contains the same marker,
//    so firmware for another board (other pins, other relay polarity, or a
//    DTMS) can never be flashed onto this one.
// 2. Rollback: a new image that cannot reach the server within
//    OTA_VERIFY_TIMEOUT_MS of its first boot is rolled back by the
//    bootloader (when the core's bootloader has rollback enabled).
// 3. No reinstall loop: the MD5 of the last OTA-installed image is kept, and
//    the hourly check skips an image identical to it (happens when a build
//    is uploaded with a higher version label than the FW_VERSION inside it).
// ============================================================

#include <Arduino.h>
#include <Preferences.h>
#include <esp_ota_ops.h>
#include "firmware.h"

#ifndef FW_DEVICE_TYPE
#error "Define FW_DEVICE_TYPE in firmware.h"
#endif

static const char OTA_DEVICE_MARKER[] __attribute__((used)) = "CRZ-FW-DEVICE:" FW_DEVICE_TYPE ";";
static const size_t OTA_DEVICE_MARKER_LEN = sizeof(OTA_DEVICE_MARKER) - 1;

// Finds OTA_DEVICE_MARKER in a stream of chunks, including across chunk edges.
struct DeviceMarkerScan
{
  uint8_t tail[sizeof(OTA_DEVICE_MARKER)];
  size_t tailLen = 0;
  bool found = false;

  void feed(const uint8_t *data, size_t len)
  {
    if (found || len == 0) return;
    const size_t m = OTA_DEVICE_MARKER_LEN;

    if (tailLen > 0)
    {
      uint8_t joined[2 * sizeof(OTA_DEVICE_MARKER)];
      size_t take = (len < m - 1) ? len : m - 1;
      memcpy(joined, tail, tailLen);
      memcpy(joined + tailLen, data, take);
      for (size_t i = 0; i + m <= tailLen + take; i++)
        if (memcmp(joined + i, OTA_DEVICE_MARKER, m) == 0) { found = true; return; }
    }

    for (size_t i = 0; i + m <= len; i++)
      if (data[i] == (uint8_t)OTA_DEVICE_MARKER[0] && memcmp(data + i, OTA_DEVICE_MARKER, m) == 0)
      { found = true; return; }

    if (len >= m - 1)
    {
      memcpy(tail, data + len - (m - 1), m - 1);
      tailLen = m - 1;
    }
    else
    {
      size_t keep = (tailLen + len > m - 1) ? m - 1 - len : tailLen;
      memmove(tail, tail + tailLen - keep, keep);
      memcpy(tail + keep, data, len);
      tailLen = keep + len;
    }
  }
};

// ---------------- installed-image memory ----------------

inline String otaInstalledMd5()
{
  Preferences p;
  p.begin("swapper", true);
  String v = p.getString("otaMd5", "");
  p.end();
  return v;
}

inline void otaRememberMd5(const String &md5)
{
  Preferences p;
  p.begin("swapper", false);
  p.putString("otaMd5", md5);
  p.end();
}

// ---------------- rollback ----------------

// Overrides the Arduino core's weak default, so the core does not mark a new
// image valid at boot; otaConfirmImage() does that after server contact.
// extern "C" is required for the override to link.
extern "C" bool verifyRollbackLater() { return true; }

inline bool otaImagePendingVerify()
{
  const esp_partition_t *running = esp_ota_get_running_partition();
  esp_ota_img_states_t state;
  return running && esp_ota_get_state_partition(running, &state) == ESP_OK &&
         state == ESP_OTA_IMG_PENDING_VERIFY;
}

// Call after any 2xx from the server.
inline void otaConfirmImage()
{
  static bool done = false;
  if (done) return;
  done = true;
  if (!otaImagePendingVerify()) return;
  if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK)
    Serial.println("[OTA] New firmware confirmed (server reachable)");
}

// Call from loop(). Rolls back an unconfirmed new image after the timeout.
inline void otaRollbackCheck(unsigned long now)
{
  static bool checked = false, pending = false;
  if (!checked) { checked = true; pending = otaImagePendingVerify(); }
  if (!pending || now < OTA_VERIFY_TIMEOUT_MS) return;
  if (!otaImagePendingVerify()) { pending = false; return; }

  Serial.println("[OTA] New firmware never reached the server -- rolling back");
  delay(200);
  esp_ota_mark_app_invalid_rollback_and_reboot();
  Serial.println("[OTA] Rollback not possible -- keeping this firmware");
  pending = false;
}
