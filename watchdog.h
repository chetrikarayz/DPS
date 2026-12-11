#pragma once

// ============================================================
// TASK WATCHDOG + IDLE HOOK
// ============================================================
// If loop() stops making progress for WATCHDOG_TIMEOUT_S, the ESP32 reboots
// (heartbeat then reports restart_reason "task_wdt"). This catches hangs
// that no timeout in our own code can, e.g. a library call that never returns.
//
// Every long wait in this firmware (modem bring-up, HTTP requests, OTA
// download) calls gsmIdle() instead of delay(1). gsmIdle() feeds the
// watchdog and runs the idle hook, which the sketch uses to keep the relay
// safety checks running while the modem is busy.
// ============================================================

#include <Arduino.h>
#include <esp_task_wdt.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#ifndef WATCHDOG_TIMEOUT_S
#define WATCHDOG_TIMEOUT_S 120
#endif

inline bool &watchdogArmed()
{
  static bool armed = false;
  return armed;
}

// Arms the watchdog for the calling task. Call once from setup().
inline bool watchdogBegin(uint32_t timeoutS = WATCHDOG_TIMEOUT_S)
{
  esp_err_t err;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  // Arduino core 3.x+ (ESP-IDF 5): the core has usually started the
  // watchdog already, so reconfigure it and only initialise if needed.
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = timeoutS * 1000;
  cfg.idle_core_mask = (portNUM_PROCESSORS > 1) ? (1 << 0) : 0;
  cfg.trigger_panic = true;
  err = esp_task_wdt_reconfigure(&cfg);
  if (err == ESP_ERR_INVALID_STATE)
    err = esp_task_wdt_init(&cfg);
#else
  // Arduino core 2.x (ESP-IDF 4): init also reconfigures a running watchdog.
  err = esp_task_wdt_init(timeoutS, true);
#endif

  if (err != ESP_OK)
  {
    Serial.printf("[WDT] Could not configure watchdog (err %d), running without it\n", (int)err);
    return false;
  }

  err = esp_task_wdt_add(NULL);
  if (err != ESP_OK && err != ESP_ERR_INVALID_ARG)   // INVALID_ARG: already subscribed
  {
    Serial.printf("[WDT] Could not watch the loop task (err %d), running without it\n", (int)err);
    return false;
  }

  watchdogArmed() = true;
  Serial.printf("[WDT] Watchdog armed: reboot if the loop stalls for %u s\n", (unsigned)timeoutS);
  return true;
}

inline void watchdogFeed()
{
  if (watchdogArmed()) esp_task_wdt_reset();
}

// Work to run while the firmware waits on the modem. Keep it short and never
// talk to the modem from it.
inline void (*&idleHook())()
{
  static void (*hook)() = nullptr;
  return hook;
}

// Replacement for delay(1) inside wait loops: yields, feeds the watchdog and
// runs the idle hook about every 20 ms.
inline void gsmIdle()
{
  delay(1);
  watchdogFeed();

  static unsigned long lastHook = 0;
  static bool inHook = false;
  void (*hook)() = idleHook();
  if (hook && !inHook && millis() - lastHook >= 20)
  {
    lastHook = millis();
    inHook = true;
    hook();
    inHook = false;
  }
}

// delay() that keeps the watchdog fed and the idle hook running.
inline void idleDelay(unsigned long ms)
{
  unsigned long start = millis();
  while (millis() - start < ms) gsmIdle();
}
