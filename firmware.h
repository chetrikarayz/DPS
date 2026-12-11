#pragma once

// ============================================================
// CHEtrika Rayz SWAPPER - CENTRAL FIRMWARE CONFIGURATION
// ============================================================
// IMPORTANT:
// ALL hardware pins are configured ONLY in this file.
// Do not define/change pins anywhere else.
// ============================================================

#ifndef FW_VERSION
#define FW_VERSION "1.3.0"
#endif

#define FW_CHANNEL "stable"

// Board identity for OTA. An update is installed only if the downloaded image
// contains "CRZ-FW-DEVICE:" FW_DEVICE_TYPE ";". This board drives its relays
// ACTIVE HIGH on GPIO 18/17/16; images built for other swapper boards (such as
// the dps-firmware repo, which drives relays ACTIVE LOW) would switch every
// contactor on at boot here, so they must never install. Keep this string
// unique to this hardware.
#define FW_DEVICE_TYPE "DPS-AH1"

// ============================================================
// SERVER / DEVICE
// ============================================================

#ifndef API_SERVER
#define API_SERVER "https://api.chetrikarayz.in"
#endif

// The device ID is the ESP32 eFuse MAC as 12 hex digits (device_id.h).

// SECURITY: every device that ships without DEVICE_API_KEY overridden at
// build time (e.g. -DDEVICE_API_KEY=\"...\") will authenticate to the API
// with this SAME shared placeholder key. That means any device flashed
// without a real per-device (or at minimum per-batch) key can read/command
// any other such device on the same key. This must be overridden per
// device/batch before field deployment. setup() prints a warning when the
// placeholder is still in use (it does not block the connection).
#ifndef DEVICE_API_KEY
#define DEVICE_API_KEY "cms-device-key-default"
#endif

// ============================================================
// RELAY OUTPUT PINS
// ============================================================
// Active LOW relay logic:
// LOW  = Relay ON
// HIGH = Relay OFF
#ifndef RELAY_ACTIVE_LOW
#define RELAY_ACTIVE_LOW false
#endif

#define RELAY_R_PIN 18
#define RELAY_Y_PIN 17
#define RELAY_B_PIN 16

// ============================================================
// CONTACTOR / RELAY FEEDBACK INPUT PINS
// ============================================================
// ACTIVE LOW:
// LOW  = Contactor ON
// HIGH = Contactor OFF
//
// GPIO 34, 35 and 39 are input-only on ESP32.

#define FB_R 36
#define FB_Y 39
#define FB_B 34

#define FEEDBACK_ON  LOW
#define FEEDBACK_OFF HIGH

// ============================================================
// PZEM UART
// ============================================================

#define PZEM_RX_PIN 27
#define PZEM_TX_PIN 26

// ============================================================
// SIMCOM / A7677S UART
// ============================================================
// ESP32 RX <- A7677S TX
// ESP32 TX -> A7677S RX

#define GSM_RX_PIN 33
#define GSM_TX_PIN 32
#define GSM_BAUD 921600

// ============================================================
// STATUS LED
// ============================================================
// Onboard LED: solid when GSM/cloud is ready, blinking while
// offline / not provisioned.

#define LED_PIN 2

// ============================================================
// USB SERIAL
// ============================================================

#define SERIAL_BAUD 115200

// ============================================================
// SWITCHING / FEEDBACK TIMING
// ============================================================

#define DEFAULT_SWITCH_DELAY_MS 3000
#define FEEDBACK_TIMEOUT_MS 1500
#define FEEDBACK_SETTLE_MS 100

// A feedback check must read the same value this many times, this many ms
// apart, so one contact bounce cannot pass or fail it.
#define FEEDBACK_SAMPLES 3
#define FEEDBACK_SAMPLE_GAP_MS 5

// A disagreement between feedback and the commanded phase must last this
// long before it is treated as a fault.
#define FEEDBACK_MISMATCH_DEBOUNCE_MS 1000

// ============================================================
// LOOP TIMING
// ============================================================
// Each PZEM read is 6 Modbus transactions at 9600 baud; once a second is plenty.
#define PZEM_READ_INTERVAL_MS 1000UL

// The PZEM is powered from the switched output, so it stops answering when
// the output is off. After this many failed reads in a row the readings are
// reported as 0 instead of repeating the last values.
#define PZEM_MAX_FAILED_READS 3

// Network cadence. Only one HTTP request runs per loop pass. Telemetry used
// to be sent back to back with no pause (several POSTs a second over
// cellular); 10 s matches the DTMS and the backend's energy integration.
#ifndef TELEMETRY_INTERVAL_MS
#define TELEMETRY_INTERVAL_MS 10000UL
#endif
#ifndef COMMAND_POLL_INTERVAL_MS
#define COMMAND_POLL_INTERVAL_MS 3000UL
#endif
#define HEARTBEAT_INTERVAL_MS 60000UL
#define GSM_RETRY_INTERVAL_MS 30000UL

// The modem is re-initialised only after this many requests in a row fail
// without any HTTP answer. A 4xx/5xx reply proves the link is up.
#define GSM_MAX_TRANSPORT_FAILURES 3

// A new OTA image must reach the server (any 2xx) within this time after its
// first boot, otherwise the bootloader rolls back to the previous image.
#define OTA_VERIFY_TIMEOUT_MS (30UL * 60UL * 1000UL)

// How often to ask the backend for a firmware update. Kept short so a failed
// range download self-heals once the (sometimes flaky) radio link recovers —
// one attempt an hour used to make recovery a 60-minute lottery.
#define OTA_CHECK_INTERVAL_MS 3600000UL  // 1 hour

// ============================================================
// GSM / APN
// ============================================================

#define DEFAULT_GSM_APN "airtelgprs.com"

// ============================================================
// API PATHS
// ============================================================

#define API_DATA_PATH       "/api/data?api_key=" DEVICE_API_KEY
#define API_HEARTBEAT_PATH  "/api/heartbeat?api_key=" DEVICE_API_KEY
#define API_FW_CHECK_PATH   "/api/iot/firmware/check?api_key=" DEVICE_API_KEY
#define API_FW_STATUS_PATH  "/api/iot/firmware/status?api_key=" DEVICE_API_KEY
#define API_COMMANDS_PATH   "/api/commands"
#define API_RESET_ENERGY_PATH "/api/iot/reset-energy?api_key=" DEVICE_API_KEY

// ============================================================
// FINAL PIN MAP (matches the defines above)
// ============================================================
//
// GPIO 18  -> R relay OUTPUT   (ACTIVE HIGH: HIGH = relay on)
// GPIO 17  -> Y relay OUTPUT
// GPIO 16  -> B relay OUTPUT
//
// GPIO 36  <- R feedback INPUT, LOW = contactor closed
// GPIO 39  <- Y feedback INPUT, LOW = contactor closed
// GPIO 34  <- B feedback INPUT, LOW = contactor closed
//   (34/36/39 are input-only with no internal pull-ups; the board has
//    external ones)
//
// GPIO 27  <- PZEM TX  (ESP32 RX)
// GPIO 26  -> PZEM RX  (ESP32 TX)
//
// GPIO 33  <- A7677S TX (ESP32 RX)
// GPIO 32  -> A7677S RX (ESP32 TX)
//
// GPIO 2   -> STATUS LED
//
// USB Serial -> 115200 baud
// ============================================================
