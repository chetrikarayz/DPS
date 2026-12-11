#include <Arduino.h>
#include <Preferences.h>
#include <PZEM004Tv30.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <esp_system.h>

#include "firmware.h"
#include "watchdog.h"
#include "device_id.h"
#include "pzem_local.h"
#include "swapper_relay.h"
#include "simcom_gsm.h"
#include "ota_guard.h"

// ============================================================
// CHETRIKA RAYZ - SIM ONLY PHASE SWAPPER
// ============================================================
// Network:
//   SIMCOM / A7677S ONLY
//
// USB Serial:
//   R
//   Y
//   B
//   OFF
//   SWAP R
//   SWAP Y
//   SWAP B
//   STATUS
//   APN <apn>
//   DELAY <milliseconds>
//   CLEAR
//   DATA
//   GSM
//   RESTART
//   HELP
//
// Safety:
//   - Break-before-make
//   - Only one relay may be ON
//   - Physical feedback is verified
//   - Feedback is ACTIVE LOW
//   - Any feedback failure forces all relays OFF
//   - A contactor that closes without being commanded opens all relays
//   - Relay checks keep running while the modem is busy (idle hook)
//   - Task watchdog reboots a hung loop
//   - Repeated quick reboots stop the automatic phase restore
//
// ALL HARDWARE PINS ARE DEFINED ONLY IN firmware.h.
// All headers live in this sketch folder (no shared ../include).
// ============================================================

String deviceID;
String gsmAPN = DEFAULT_GSM_APN;

char activePhase = 'N';
unsigned long switchDelayMs = DEFAULT_SWITCH_DELAY_MS;

HardwareSerial SerialPZEM_N(2);
PZEM004Tv30 pzemN(SerialPZEM_N, PZEM_RX_PIN, PZEM_TX_PIN);
HardwareSerial SerialGSM(1);

float voltage = 0;
float current = 0;
float power = 0;
float energy = 0;
float frequency = 0;
float pf = 0;
bool meterValid = false;

// Telemetry reports max(0, energy - energyOffset); the reset_energy
// cloud command re-zeros the counter without touching the meter. Kept in NVS
// so a reset survives a reboot.
float energyOffset = 0;

uint32_t bootCount = 0;
// Boots that happened within QUICK_BOOT_WINDOW_MS of the previous one. After
// MAX_QUICK_BOOTS of them the saved phase is not restored automatically:
// a contactor that browns out the supply when it closes would otherwise make
// the board close it, reset, and close it again forever.
uint32_t quickBoots = 0;
bool restoreBlocked = false;
const unsigned long QUICK_BOOT_WINDOW_MS = 5UL * 60UL * 1000UL;
const uint32_t MAX_QUICK_BOOTS = 3;

int transportFailures = 0;           // requests in a row with no HTTP answer
unsigned long lastServerContact = 0; // last 2xx
bool everConnected = false;
int gsmInitFailures = 0;
bool telemetryNow = false;           // send telemetry on the next pass

bool gsmReady = false;
unsigned long lastGSMRetry = 0;
unsigned long lastSend = 0;
unsigned long lastCommandPoll = 0;
unsigned long lastHeartbeat = 0;
unsigned long lastPZEMRead = 0;
unsigned long lastOTACheck = 0;

// Cloud link arming flag. Devices flashed with the placeholder API key
// still connect (matching the fleet's existing behaviour); boot only prints
// a provisioning WARNING instead of blocking. See checkProvisioning().
bool cloudArmed = true;

// Intervals are in firmware.h. If the server has not answered with a 2xx
// for this long after having been reachable, the modem is reset.
const unsigned long LINK_STALL_RESET_MS = 20UL * 60UL * 1000UL;

String serialLine;

// Forward declarations: these are referenced before they are defined,
// and not every build system runs the IDE's auto-prototype pass.
bool performOTA(const String &url, size_t expectedSize, const String &expectedMd5, String *why = nullptr);

// True if s is exactly 32 lowercase/uppercase hex characters (an MD5 hex
// digest). Used to sanity-check a backend-supplied hash before handing it
// to Update.setMD5(), which itself just returns false on anything invalid.
bool isValidMd5Hex(const String &s)
{
  if (s.length() != 32) return false;
  for (size_t i = 0; i < s.length(); i++)
    if (!isHexadecimalDigit(s.charAt(i))) return false;
  return true;
}
void fetchDeviceConfig();

// ============================================================
// SETTINGS
// ============================================================

void loadSettings()
{
  Preferences p;
  p.begin("swapper", false);

  gsmAPN = p.getString("apn", DEFAULT_GSM_APN);
  switchDelayMs = p.getULong("delay", DEFAULT_SWITCH_DELAY_MS);
  energyOffset = p.getFloat("eoff", 0.0f);
  bootCount = p.getUInt("boots", 0);
  quickBoots = p.getUInt("quick", 0);

  p.end();

  if (gsmAPN.length() == 0)
    gsmAPN = DEFAULT_GSM_APN;

  if (switchDelayMs < 500 || switchDelayMs > 30000)
    switchDelayMs = DEFAULT_SWITCH_DELAY_MS;
}

// Counts this boot. A boot is "quick" if the previous one did not reach
// QUICK_BOOT_WINDOW_MS of uptime (markBootStable() clears the counter then).
// Power-on boots never count: a power cut is not a crash loop.
void recordBoot()
{
  esp_reset_reason_t r = esp_reset_reason();
  bool crashLike = (r == ESP_RST_BROWNOUT || r == ESP_RST_PANIC ||
                    r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT);

  bootCount++;
  quickBoots = crashLike ? quickBoots + 1 : 0;
  restoreBlocked = quickBoots >= MAX_QUICK_BOOTS;

  Preferences p;
  p.begin("swapper", false);
  p.putUInt("boots", bootCount);
  p.putUInt("quick", quickBoots);
  p.end();
}

void markBootStable()
{
  static bool done = false;
  if (done || millis() < QUICK_BOOT_WINDOW_MS) return;
  done = true;
  if (quickBoots == 0) return;
  quickBoots = 0;
  Preferences p;
  p.begin("swapper", false);
  p.putUInt("quick", 0);
  p.end();
}

const char *resetReasonName()
{
  switch (esp_reset_reason())
  {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    default:                return "unknown";
  }
}

void saveEnergyOffset()
{
  Preferences p;
  p.begin("swapper", false);
  p.putFloat("eoff", energyOffset);
  p.end();
}

void saveAPN()
{
  Preferences p;
  p.begin("swapper", false);
  p.putString("apn", gsmAPN);
  p.end();
}

void saveDelay()
{
  Preferences p;
  p.begin("swapper", false);
  p.putULong("delay", switchDelayMs);
  p.end();
}

void savePhase(char phase)
{
  Preferences p;
  p.begin("swapper", false);
  p.putString("lastPhase", String(phase));
  p.end();
}

char loadPhase()
{
  Preferences p;
  p.begin("swapper", true);
  String phase = p.getString("lastPhase", "N");
  p.end();

  // A single-char value is this firmware's own; anything longer is a
  // legacy entry such as "NONE" and simply means all-off.
  if (phase.length() != 1)
    return 'N';

  char c = toupper(phase.charAt(0));
  return (c == 'R' || c == 'Y' || c == 'B') ? c : 'N';
}

// ============================================================
// GSM
// ============================================================

bool startSIM()
{
  Serial.println("[SIM] Starting A7677S...");
  Serial.printf("[SIM] APN: %s\n", gsmAPN.c_str());

  SerialGSM.end();
  delay(100);

  SerialGSM.begin(
    GSM_BAUD,
    SERIAL_8N1,
    GSM_RX_PIN,
    GSM_TX_PIN
  );

  delay(300);

  gsmReady = initGSM();
  transportFailures = 0;

  if (gsmReady)
  {
    gsmInitFailures = 0;
    Serial.println("[SIM] GSM READY");
    return true;
  }

  Serial.println("[SIM] GSM initialization FAILED");

  // A modem that keeps failing bring-up is often wedged; a soft reset clears
  // it without touching the ESP32 or the relays.
  if (++gsmInitFailures % 3 == 0)
    gsmModemReset();

  return false;
}

// ============================================================
// REQUEST OUTCOME
// ============================================================
// A 2xx proves the server is reachable. A 4xx/5xx means the server answered,
// so the radio link is up and the modem must not be restarted (the old code
// restarted it on any failure, which turned a server error into minutes of
// modem bring-up). Only repeated requests with no HTTP answer at all count
// as a link failure.

void noteResult(const char *what, bool ok)
{
  if (ok)
  {
    transportFailures = 0;
    lastServerContact = millis();
    everConnected = true;
    otaConfirmImage();
    return;
  }

  int status = lastHttpStatus();
  if (status >= 400 && status < 600)
  {
    transportFailures = 0;
    Serial.printf("[NET] %s rejected by server (HTTP %d), link is up\n", what, status);
    return;
  }

  if (++transportFailures >= GSM_MAX_TRANSPORT_FAILURES)
  {
    Serial.printf("[NET] %s failed %d times with no answer, restarting modem\n", what, transportFailures);
    gsmReady = false;
    lastGSMRetry = millis();
  }
}

// Resets the modem if the server has been unreachable for a long time even
// though requests appear to go out. Never reboots the ESP32.
void linkStallCheck(unsigned long now)
{
  if (!everConnected || !gsmReady) return;
  if (now - lastServerContact < LINK_STALL_RESET_MS) return;
  Serial.println("[NET] No server answer for 20 min, resetting modem");
  lastServerContact = now;
  gsmModemReset();
  gsmReady = false;
  lastGSMRetry = 0;
}

void maintainSIM(unsigned long now)
{
  if (gsmReady)
    return;

  if (now - lastGSMRetry >= GSM_RETRY_INTERVAL_MS)
  {
    lastGSMRetry = now;
    if (startSIM())
      fetchDeviceConfig();
  }
}

// ============================================================
// LOCAL PHASE COMMAND
// ============================================================

bool executePhaseCommand(const String &phaseText)
{
  String phase = phaseText;
  phase.trim();
  phase.toUpperCase();

  char requested = 'N';

  if (phase == "OFF" || phase == "NONE" || phase == "N" || phase == "0")
    requested = 'N';
  else if (phase == "R")
    requested = 'R';
  else if (phase == "Y")
    requested = 'Y';
  else if (phase == "B")
    requested = 'B';
  else
    return false;

  bool ok = switchToPhase(requested);
  printRelayStatus();

  // Save what the relays actually are. On failure switchToPhase() has
  // opened everything; keeping the old phase would re-close it at boot.
  savePhase(activePhase);
  telemetryNow = true;

  return ok;
}

// ============================================================
// SERIAL COMMANDS
// ============================================================

void executeLocalCommand(const String &command)
{
  String cmd = command;
  cmd.trim();

  if (cmd.length() == 0)
    return;

  String upper = cmd;
  upper.toUpperCase();

  // ----------------------------------------------------------
  // HELP
  // ----------------------------------------------------------

  if (upper == "HELP")
  {
    Serial.println();
    Serial.println("========== SWAPPER SERIAL COMMANDS ==========");
    Serial.println("R               -> Switch to R phase");
    Serial.println("Y               -> Switch to Y phase");
    Serial.println("B               -> Switch to B phase");
    Serial.println("OFF             -> Turn all phases OFF");
    Serial.println("SWAP R          -> Switch to R");
    Serial.println("SWAP Y          -> Switch to Y");
    Serial.println("SWAP B          -> Switch to B");
    Serial.println("STATUS          -> Relay + feedback + GSM");
    Serial.println("DATA            -> Print PZEM data");
    Serial.println("GSM             -> Show GSM status");
    Serial.println("APN <apn>       -> Change SIM APN");
    Serial.println("DELAY <ms>      -> Change switching delay");
    Serial.println("CLEAR           -> Clear a fault (if feedback is healthy)");
    Serial.println("RESTART         -> Restart ESP32");
    Serial.println("=============================================");
    return;
  }

  // ----------------------------------------------------------
  // STATUS
  // ----------------------------------------------------------

  if (upper == "STATUS")
  {
    printRelayStatus();

    Serial.println();
    Serial.println("===== NETWORK STATUS =====");
    Serial.println("Network Mode : SIM ONLY");
    Serial.printf("GSM Status   : %s\n", gsmReady ? "READY" : "OFFLINE");
    Serial.printf("APN          : %s\n", gsmAPN.c_str());
    Serial.printf("GSM RX Pin   : %d\n", GSM_RX_PIN);
    Serial.printf("GSM TX Pin   : %d\n", GSM_TX_PIN);
    Serial.printf("GSM Baud     : %lu\n", (unsigned long)GSM_BAUD);
    Serial.printf("Switch Delay : %lu ms\n", switchDelayMs);
    Serial.printf("Boot         : #%lu (%s)%s\n", (unsigned long)bootCount, resetReasonName(),
                  restoreBlocked ? " -- phase restore BLOCKED (quick reboots)" : "");
    Serial.printf("Firmware     : %s (%s)\n", FW_VERSION, FW_DEVICE_TYPE);
    if (lastHttpStatus()) Serial.printf("Last HTTP    : %d\n", lastHttpStatus());
    Serial.println("==========================");

    Serial.printf(
      "Meter V/I/P/E: %.2f V / %.3f A / %.2f W / %.2f Wh\n",
      voltage,
      current,
      power,
      energy
    );
    Serial.printf("Meter        : %s\n", meterValid ? "OK" : "NOT ANSWERING");

    return;
  }

  // ----------------------------------------------------------
  // CLEAR FAULT
  // ----------------------------------------------------------

  if (upper == "CLEAR")
  {
    if (!faultActive()) Serial.println("[FAULT] No fault");
    else if (clearFault()) { Serial.println("[FAULT] Cleared"); telemetryNow = true; }
    else Serial.println("[FAULT] Still present: " + faultReason());
    return;
  }

  // ----------------------------------------------------------
  // GSM
  // ----------------------------------------------------------

  if (upper == "GSM")
  {
    Serial.printf(
      "[GSM] Status: %s | APN: %s\n",
      gsmReady ? "READY" : "OFFLINE",
      gsmAPN.c_str()
    );

    if (!gsmReady && cloudArmed)
      startSIM();

    return;
  }

  // ----------------------------------------------------------
  // DATA
  // ----------------------------------------------------------

  if (upper == "DATA")
  {
    Serial.printf(
      "V=%.2f V, I=%.3f A, P=%.2f W, E=%.2f Wh, F=%.2f Hz, PF=%.3f\n",
      voltage,
      current,
      power,
      energy,
      frequency,
      pf
    );

    return;
  }

  // ----------------------------------------------------------
  // PHASE COMMANDS
  // ----------------------------------------------------------

  if (
    upper == "R" ||
    upper == "Y" ||
    upper == "B" ||
    upper == "OFF" ||
    upper == "NONE"
  )
  {
    bool ok = executePhaseCommand(upper);

    Serial.println(
      ok ? "[SERIAL] PHASE COMMAND OK"
         : "[SERIAL] PHASE COMMAND FAILED"
    );

    return;
  }

  // ----------------------------------------------------------
  // SWAP COMMAND
  // ----------------------------------------------------------

  if (upper.startsWith("SWAP "))
  {
    String phase = cmd.substring(5);
    phase.trim();

    bool ok = executePhaseCommand(phase);

    Serial.println(
      ok ? "[SERIAL] SWAP OK"
         : "[SERIAL] SWAP FAILED"
    );

    return;
  }

  // ----------------------------------------------------------
  // APN
  // ----------------------------------------------------------

  if (upper.startsWith("APN "))
  {
    gsmAPN = cmd.substring(4);
    gsmAPN.trim();

    if (gsmAPN.length() == 0)
    {
      Serial.println("[SIM] APN cannot be empty");
      return;
    }

    // The APN is embedded unescaped into an AT+CGDCONT="...","...""
    // command string later — reject characters that could break out of
    // that quoted field and corrupt/inject AT commands.
    for (size_t i = 0; i < gsmAPN.length(); i++)
    {
      char c = gsmAPN.charAt(i);
      if (c == '"' || c == '\\' || c == '\r' || c == '\n' || (unsigned char)c < 0x20)
      {
        Serial.println("[SIM] APN contains an invalid character");
        return;
      }
    }

    saveAPN();

    Serial.printf(
      "[SIM] APN saved: %s\n",
      gsmAPN.c_str()
    );

    gsmReady = false;
    startSIM();

    return;
  }

  // ----------------------------------------------------------
  // SWITCH DELAY
  // ----------------------------------------------------------

  if (upper.startsWith("DELAY "))
  {
    unsigned long d =
      strtoul(cmd.substring(6).c_str(), nullptr, 10);

    if (d < 500 || d > 30000)
    {
      Serial.println(
        "[DELAY] Valid range: 500 - 30000 ms"
      );

      return;
    }

    switchDelayMs = d;
    saveDelay();

    Serial.printf(
      "[DELAY] Set to %lu ms\n",
      switchDelayMs
    );

    return;
  }

  // ----------------------------------------------------------
  // RESTART
  // ----------------------------------------------------------

  if (upper == "RESTART")
  {
    Serial.println("[SERIAL] Restarting...");
    delay(300);
    ESP.restart();
    return;
  }

  Serial.println(
    "[SERIAL] Unknown command. Type HELP."
  );
}

void handleSerial()
{
  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\r')
      continue;

    if (c == '\n')
    {
      executeLocalCommand(serialLine);
      serialLine = "";
    }
    else
    {
      if (serialLine.length() < 160)
        serialLine += c;
    }
  }
}

// ============================================================
// BOOT CONFIG FETCH
// ============================================================
// Server-side source of truth for the switching delay and the phase
// the device should be on right after boot / GSM recovery.

void fetchDeviceConfig()
{
  if (!gsmReady)
    return;

  String endpoint =
    String("/api/device/phase?device_id=") + deviceID +
    "&api_key=" DEVICE_API_KEY;

  String response;
  bool fetched = httpGet(endpoint, &response);
  noteResult("Config fetch", fetched);
  if (!fetched)
  {
    Serial.println("[CONFIG] Fetch failed");
    return;
  }

  JsonDocument doc;
  if (deserializeJson(doc, response))
  {
    Serial.println("[CONFIG] JSON parse failed");
    return;
  }

  uint32_t delayVal = doc["switch_delay"] | 0;
  if (delayVal >= 500 && delayVal <= 30000 && delayVal != switchDelayMs)
  {
    switchDelayMs = delayVal;
    saveDelay();
    Serial.printf("[CONFIG] Switch delay: %u ms\n", (unsigned)switchDelayMs);
  }

  // Only R/Y/B are applied: "NONE" is also what the server returns when it
  // has no record for this device. Nothing is switched while a fault is
  // latched or after repeated quick reboots; an operator decides then.
  const char *phase = doc["phase"];
  if (phase && strlen(phase) == 1 &&
      (phase[0] == 'R' || phase[0] == 'Y' || phase[0] == 'B') &&
      !(phase[0] == activePhase && rawPhaseFeedback(activePhase)))
  {
    if (faultActive())
    {
      Serial.println("[CONFIG] Server phase not applied: fault active (" + faultReason() + ")");
      return;
    }
    if (restoreBlocked)
    {
      Serial.println("[CONFIG] Server phase not applied: repeated quick reboots, waiting for a command");
      return;
    }
    Serial.print("[CONFIG] Applying server phase ");
    Serial.println(phase);
    executePhaseCommand(phase);
  }
}

// ============================================================
// CLOUD COMMAND RESULT
// ============================================================

void sendCommandResult(
  const String &commandId,
  bool ok,
  const String &result
)
{
  if (!gsmReady || commandId.length() == 0)
    return;

  JsonDocument doc;

  doc["status"] = ok ? "executed" : "failed";
  doc["result"] = result;

  String payload;
  serializeJson(doc, payload);

  String path =
    "/api/commands/" +
    commandId +
    "/result?api_key=" +
    String(DEVICE_API_KEY);

  noteResult("Command result", httpPost(path, payload, nullptr));
}

// ============================================================
// CLOUD COMMAND PROCESSOR
// ============================================================

void processCloudCommand(
  const String &commandId,
  const String &cmdType,
  JsonVariant params
)
{
  if (cmdType == "restart")
  {
    sendCommandResult(
      commandId,
      true,
      "Restarting"
    );

    delay(500);
    ESP.restart();

    return;
  }

  if (cmdType == "swap_phase")
  {
    String phase =
      params["phase"] | "NONE";

    phase.toUpperCase();

    bool ok =
      executePhaseCommand(phase);

    // An explicit command from an operator also lifts the quick-reboot block.
    if (ok) restoreBlocked = false;

    sendCommandResult(
      commandId,
      ok,
      ok
        ? "Switched to " + phaseKey()
        : (faultActive() ? "Switch failed: " + faultReason()
                         : "Switch failed: invalid phase " + phase)
    );

    return;
  }

  if (cmdType == "set_switch_delay")
  {
    unsigned long d =
      params["delay_ms"] |
      (unsigned long)DEFAULT_SWITCH_DELAY_MS;

    if (d < 500 || d > 30000)
    {
      sendCommandResult(
        commandId,
        false,
        "delay_ms must be 500..30000"
      );

      return;
    }

    switchDelayMs = d;
    saveDelay();

    sendCommandResult(
      commandId,
      true,
      "Switch delay updated"
    );

    return;
  }

  if (cmdType == "clear_fault")
  {
    if (!faultActive())
    {
      sendCommandResult(commandId, true, "No fault");
      return;
    }

    String reason = faultReason();

    // Feedback already matches the commanded phase: just clear it.
    if (clearFault())
    {
      telemetryNow = true;
      sendCommandResult(commandId, true, "Fault cleared (" + reason + ")");
      return;
    }

    // Otherwise open everything (as before) and clear only if every
    // contactor then reads open.
    allRelaysOff();
    savePhase('N');
    idleDelay(FEEDBACK_TIMEOUT_MS);
    bool ok = clearFault() && safetyCheck();
    telemetryNow = true;

    sendCommandResult(
      commandId,
      ok,
      ok
        ? "Relays switched off, fault cleared (" + reason + ")"
        : "Fault remains: " + faultReason()
    );

    return;
  }

  if (cmdType == "reset_energy")
  {
    // Without a valid reading, `energy` may be stale or 0; using it as the
    // offset would bring the full total back later.
    if (!meterValid)
    {
      sendCommandResult(commandId, false, "Meter not answering, energy not reset");
      return;
    }

    energyOffset = energy;
    saveEnergyOffset();

    // The backend keeps its own energy total from power readings, so it has
    // to be reset too.
    String body = "{\"device_id\":\"" + deviceID + "\"}";
    bool serverOk = httpPost(API_RESET_ENERGY_PATH, body, nullptr);
    noteResult("Energy reset", serverOk);

    sendCommandResult(
      commandId,
      serverOk,
      serverOk ? "Energy reset (device + server)"
               : "Device reset, server reset failed"
    );

    return;
  }

  if (cmdType == "ota")
  {
    String fwUrl = params["firmware_url"] | "";
    String version = params["version"] | "";
    size_t fwSize = (size_t)((unsigned long)(params["size"] | 0UL));
    String fwMd5 = params["md5"] | "";

    if (fwUrl.length() == 0 || version.length() == 0 || fwSize == 0)
    {
      sendCommandResult(
        commandId,
        false,
        "OTA params incomplete - push a firmware version first"
      );

      return;
    }

    // Do not start flashing while a relay fault is active — a mid-swap or
    // interlock-violation condition is not the moment to also be reflashing
    // the MCU driving that hardware.
    if (!safetyCheck() || faultActive())
    {
      sendCommandResult(
        commandId,
        false,
        "Relay fault active, OTA refused: " + faultReason()
      );

      reportFirmwareStatus("failed", "relay safety check failed before OTA");

      return;
    }

    Serial.printf(
      "[CMD] OTA: %s v%s (%u bytes)\n",
      fwUrl.c_str(),
      version.c_str(),
      (unsigned)fwSize
    );

    // Ack now — flash + reboot below ends this session anyway.
    sendCommandResult(commandId, true, "OTA update starting");

    String why;
    bool ok = performOTA(fwUrl, fwSize, fwMd5, &why);

    reportFirmwareStatus(ok ? "success" : "failed", ok ? version : version + ": " + why);

    if (ok)
    {
      Serial.println("[OTA] Restarting into new firmware...");
      delay(500);
      ESP.restart();
    }

    return;
  }

  sendCommandResult(
    commandId,
    false,
    "Unsupported command"
  );
}

// ============================================================
// CLOUD POLLING
// ============================================================

void pollCloudCommands()
{
  if (!gsmReady)
    return;

  String path =
    String(API_COMMANDS_PATH) +
    "/" +
    deviceID +
    "?device_id=" +
    deviceID +
    "&api_key=" +
    String(DEVICE_API_KEY);

  String body;

  bool ok = httpGet(path, &body);
  noteResult("Command poll", ok);
  if (!ok)
    return;

  if (body.length() == 0)
  {
    // The server marks a command delivered before replying, so a reply we
    // could not read may have carried one.
    Serial.println("[CLOUD] Poll reply unreadable, a queued command may be lost");
    return;
  }

  JsonDocument doc;

  DeserializationError err =
    deserializeJson(doc, body);

  if (err)
    return;

  if (doc["command"].isNull())
    return;

  String commandId =
    doc["command"]["id"] | "";

  String commandType =
    doc["command"]["type"] | "";

  if (commandType.length() == 0)
    return;

  Serial.printf(
    "[CLOUD] Command: %s (%s)\n",
    commandType.c_str(),
    commandId.c_str()
  );

  processCloudCommand(
    commandId,
    commandType,
    doc["command"]["params"]
  );
}

// ============================================================
// DATA PAYLOAD
// ============================================================

// The cloud API keys off "current_phase" (values R/Y/B/NONE): it routes the
// single-phase meter fields into the right phase slot and syncs
// Device/PhaseSwapper state from it. "active_phase" is kept for local
// debugging only.
String phaseKey()
{
  return (activePhase == 'N') ? String("NONE") : String(activePhase);
}

String buildDataPayload()
{
  JsonDocument doc;

  String phaseStr = phaseKey();

  doc["device_id"] = deviceID;
  doc["fw_version"] = FW_VERSION;
  doc["mode"] = "SIM";
  doc["active_phase"] = phaseStr;
  doc["current_phase"] = phaseStr;

  doc["voltage"] = voltage;
  doc["current"] = current;
  doc["power"] = power;
  doc["energy"] = max(0.0f, energy - energyOffset);
  doc["frequency"] = frequency;
  doc["pf"] = pf;
  doc["meter_valid"] = meterValid;
  bool fault = !safetyCheck() || faultActive();
  doc["fault"] = fault;
  if (fault) doc["fault_reason"] = faultReason();

  doc["fb_r"] =
    digitalRead(FB_R) == FEEDBACK_ON;

  doc["fb_y"] =
    digitalRead(FB_Y) == FEEDBACK_ON;

  doc["fb_b"] =
    digitalRead(FB_B) == FEEDBACK_ON;

  String payload;

  serializeJson(doc, payload);

  return payload;
}

// ============================================================
// SEND DATA THROUGH SIM
// ============================================================

void sendData()
{
  if (!gsmReady)
    return;

  String payload =
    buildDataPayload();

  bool ok =
    httpPost(
      API_DATA_PATH,
      payload,
      nullptr
    );

  Serial.println(
    ok
      ? "[DATA] SIM SEND OK"
      : "[DATA] SIM SEND FAILED"
  );

  noteResult("Telemetry", ok);
}

// ============================================================
// HEARTBEAT THROUGH SIM
// ============================================================

void sendHeartbeat()
{
  if (!gsmReady)
    return;

  JsonDocument doc;

  doc["device_id"] = deviceID;
  doc["fw_version"] = FW_VERSION;
  doc["mode"] = "SIM";
  doc["phase"] = phaseKey();
  doc["active_phase"] = String(activePhase);
  doc["fault"] = !safetyCheck() || faultActive();
  doc["free_heap"] = ESP.getFreeHeap();
  doc["uptime"] = millis() / 1000;
  doc["rssi"] = gsmSignalDbm();
  doc["restart_reason"] = resetReasonName();
  doc["boot_count"] = bootCount;

  doc["fb_r"] =
    digitalRead(FB_R) == FEEDBACK_ON;

  doc["fb_y"] =
    digitalRead(FB_Y) == FEEDBACK_ON;

  doc["fb_b"] =
    digitalRead(FB_B) == FEEDBACK_ON;

  String payload;

  serializeJson(doc, payload);

  bool ok =
    httpPost(
      API_HEARTBEAT_PATH,
      payload,
      nullptr
    );

  Serial.println(
    ok
      ? "[HEARTBEAT] SIM OK"
      : "[HEARTBEAT] SIM FAILED"
  );

  noteResult("Heartbeat", ok);
}

// ============================================================
// OTA UPDATE
// ============================================================
// checkOTAUpdate() and gsmDownloadStream() (simcom_gsm.h) already existed
// in this codebase but nothing ever called them — a device could never
// actually receive a firmware update over the air. This wires them up to
// the ESP32 OTA flash partition via the core Update library.

bool performOTA(const String &url, size_t expectedSize, const String &expectedMd5, String *why)
{
  auto fail = [why](const String &msg) {
    Serial.println("[OTA] " + msg);
    if (why) *why = msg;
    return false;
  };

  if (expectedSize == 0)
    return fail("refused: unknown/zero size");

  // The backend always sends an MD5 now. Flashing an unverified image onto
  // the controller of live phase contactors is not allowed any more.
  if (!isValidMd5Hex(expectedMd5))
    return fail("refused: missing or malformed md5");
  Serial.printf("[OTA] Expecting MD5: %s\n", expectedMd5.c_str());

  if (!Update.begin(expectedSize))
    return fail(String("Update.begin failed: ") + Update.errorString());

  if (!Update.setMD5(expectedMd5.c_str()))
  {
    Update.abort();
    return fail("Update.setMD5 rejected the hash");
  }

  Serial.printf("[OTA] Downloading %u bytes...\n", (unsigned)expectedSize);

  bool writeFailed = false;
  DeviceMarkerScan marker;

  bool streamOk = gsmDownloadStream(
    url,
    expectedSize,
    [&writeFailed, &marker](uint8_t *data, size_t len, size_t totalWritten, size_t totalSize) -> bool
    {
      marker.feed(data, len);
      size_t written = Update.write(data, len);
      if (written != len)
      {
        Serial.printf(
          "[OTA] Flash write failed at %u/%u bytes\n",
          (unsigned)totalWritten,
          (unsigned)totalSize
        );
        writeFailed = true;
        return false; // abort the download
      }

      // Local serial control stays available during the download; the relay
      // checks run through the idle hook.
      handleSerial();
      return true;
    }
  );

  if (!streamOk || writeFailed)
  {
    Update.abort();
    return fail("download/flash failed");
  }

  // Checked before Update.end(): an image for another board (other pins,
  // other relay polarity) must never become bootable here.
  if (!marker.found)
  {
    Update.abort();
    return fail("refused: image is not a " FW_DEVICE_TYPE " build");
  }

  if (!Update.end(true))
    return fail(String("Update.end failed: ") + Update.errorString());

  String md5 = expectedMd5;
  md5.toLowerCase();
  otaRememberMd5(md5);

  Serial.println("[OTA] Flash complete.");
  return true;
}

void checkAndPerformOTA()
{
  if (!gsmReady)
    return;

  String url, version, md5;
  size_t size = 0;

  bool answered = checkOTAUpdate(url, version, size, md5);
  if (!answered && lastHttpStatus() == 0) noteResult("OTA check", false);
  if (!answered)
    return; // no update available, or the check itself failed
  noteResult("OTA check", true);

  if (version.length() == 0 || version == FW_VERSION)
  {
    Serial.println("[OTA] Reported version matches running version, skipping");
    return;
  }

  // Same image as the last one installed over the air: its FW_VERSION was
  // not raised before upload. Installing it again would loop every hour.
  String lower = md5;
  lower.toLowerCase();
  if (lower.length() == 32 && lower == otaInstalledMd5())
  {
    Serial.println("[OTA] Offered image is already installed (FW_VERSION inside it was not raised), skipping");
    return;
  }

  if (size == 0)
  {
    Serial.println("[OTA] No usable size in firmware-check response, skipping");
    reportFirmwareStatus("failed", "missing size in firmware check response");
    return;
  }

  Serial.printf(
    "[OTA] Update available: %s -> %s (%u bytes)\n",
    FW_VERSION,
    version.c_str(),
    (unsigned)size
  );

  // Do not start flashing while a relay fault is active.
  if (!safetyCheck() || faultActive())
  {
    Serial.println("[OTA] Aborting: relay fault active");
    reportFirmwareStatus("failed", "relay fault active: " + faultReason());
    return;
  }

  reportFirmwareStatus("downloading", version);

  String why;
  bool ok = performOTA(url, size, md5, &why);

  reportFirmwareStatus(ok ? "success" : "failed", ok ? version : version + ": " + why);

  if (ok)
  {
    Serial.println("[OTA] Restarting into new firmware...");
    delay(500);
    ESP.restart();
  }
}

// ============================================================
// PROVISIONING CHECK
// ============================================================
// WARNING ONLY: a device still running the placeholder API key connects
// to the cloud like any other unit. All such devices share one credential,
// so replace DEVICE_API_KEY with a unique key per unit before field
// deployment.

void checkProvisioning()
{
  if (String(DEVICE_API_KEY) == "cms-device-key-default")
  {
    Serial.println();
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    Serial.println("[PROVISIONING] WARNING: DEVICE_API_KEY is the DEFAULT key.");
    Serial.println("[PROVISIONING] Cloud will connect, but this key is shared");
    Serial.println("[PROVISIONING] by every un-provisioned unit. Rebuild with");
    Serial.println("[PROVISIONING] -DDEVICE_API_KEY=\"<unique-key>\" before");
    Serial.println("[PROVISIONING] field deployment.");
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
  }
}

// ============================================================
// RELAY SAFETY WHILE THE MODEM IS BUSY
// ============================================================
// Modem bring-up, HTTP requests and OTA downloads can block loop() for
// seconds to minutes. They all call gsmIdle(), which runs this, so the
// output interlock and the feedback monitor never stop.

void relaySafetyDuringWaits()
{
  safetyCheck();
  monitorFeedback();
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
  // Relays OFF before anything else: until this runs the relay pins float,
  // and with ACTIVE HIGH drivers a floating pin can pull a contactor in.
  initRelays();
  allRelaysOff();

  Serial.begin(SERIAL_BAUD);
  delay(500);

  watchdogBegin();
  idleHook() = relaySafetyDuringWaits;

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  loadSettings();
  recordBoot();

  deviceID = getDeviceID();

  Serial.println();
  Serial.println("==============================================");
  Serial.println("       CHETRIKA RAYZ - PHASE SWAPPER");
  Serial.println("                SIM ONLY");
  Serial.println("==============================================");
  Serial.printf("Device ID : %s\n", deviceID.c_str());
  Serial.printf("Firmware  : %s (%s)\n", FW_VERSION, FW_DEVICE_TYPE);
  Serial.printf("Boot      : #%lu (%s)\n", (unsigned long)bootCount, resetReasonName());
  Serial.println();
  Serial.println("PIN CONFIGURATION FROM firmware.h");
  Serial.printf("Relay R   : GPIO %d (%s)\n", RELAY_R_PIN, RELAY_ACTIVE_LOW ? "LOW=ON" : "HIGH=ON");
  Serial.printf("Relay Y   : GPIO %d\n", RELAY_Y_PIN);
  Serial.printf("Relay B   : GPIO %d\n", RELAY_B_PIN);
  Serial.printf("FB R      : GPIO %d (LOW=ON)\n", FB_R);
  Serial.printf("FB Y      : GPIO %d (LOW=ON)\n", FB_Y);
  Serial.printf("FB B      : GPIO %d (LOW=ON)\n", FB_B);
  Serial.printf("PZEM RX   : GPIO %d\n", PZEM_RX_PIN);
  Serial.printf("PZEM TX   : GPIO %d\n", PZEM_TX_PIN);
  Serial.printf("GSM RX    : GPIO %d\n", GSM_RX_PIN);
  Serial.printf("GSM TX    : GPIO %d\n", GSM_TX_PIN);
  Serial.printf("GSM Baud  : %lu\n", (unsigned long)GSM_BAUD);
  Serial.printf("LED       : GPIO %d\n", LED_PIN);
  Serial.printf("Delay     : %lu ms\n", switchDelayMs);
  Serial.println("Network   : SIMCOM / A7677S ONLY");
  Serial.println("==============================================");

  initLocalPZEM();
  readMeter(pzemN, voltage, current, power, energy, frequency, pf);
  lastPZEMRead = millis();

  // Restore the phase from before the reboot, before the modem starts (which
  // can take a minute), so the load comes back quickly. The switch verifies
  // feedback; a stuck contactor fails safely and leaves everything OFF.
  char restoredPhase = loadPhase();
  if (restoredPhase != 'N')
  {
    if (restoreBlocked)
    {
      Serial.printf("[NVS] %lu quick reboots in a row (%s): NOT restoring phase %c.\n",
                    (unsigned long)quickBoots, resetReasonName(), restoredPhase);
      Serial.println("[NVS] Staying OFF until a swap command or serial R/Y/B.");
    }
    else
    {
      Serial.print("[NVS] Restoring last phase ");
      Serial.println(restoredPhase);
      if (!switchToPhase(restoredPhase))
      {
        Serial.println("[NVS] Restore failed, staying OFF: " + faultReason());
        savePhase('N');
      }
    }
  }

  checkProvisioning();

  if (cloudArmed)
  {
    startSIM();

    if (gsmReady)
      fetchDeviceConfig();
  }

  unsigned long now = millis();
  lastGSMRetry = now;
  lastCommandPoll = now;
  lastHeartbeat = now;
  lastOTACheck = now;
  lastServerContact = now;
  telemetryNow = true;

  Serial.println();
  Serial.println("SIM ONLY MODE READY.");
  Serial.println("Type HELP for serial commands.");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
  watchdogFeed();

  unsigned long now = millis();

  // Serial control is always available.
  handleSerial();

  // Maintain SIM connection.
  if (cloudArmed)
    maintainSIM(now);

  if (now - lastPZEMRead >= PZEM_READ_INTERVAL_MS)
  {
    lastPZEMRead = now;
    readMeter(pzemN, voltage, current, power, energy, frequency, pf);
  }

  // Continuous safety checks.
  safetyCheck();
  monitorFeedback();

  markBootStable();
  otaRollbackCheck(now);

  if (cloudArmed && gsmReady)
  {
    // One HTTP request per pass. A poll or heartbeat overdue by a full extra
    // interval goes first, so slow requests can never starve them.
    const bool pollDue       = now - lastCommandPoll >= COMMAND_POLL_INTERVAL_MS;
    const bool heartbeatDue  = now - lastHeartbeat >= HEARTBEAT_INTERVAL_MS;
    const bool pollStarved   = now - lastCommandPoll >= 2 * COMMAND_POLL_INTERVAL_MS + 5000UL;
    const bool hbStarved     = now - lastHeartbeat >= 2 * HEARTBEAT_INTERVAL_MS;
    const bool telemetryDue  = telemetryNow || now - lastSend >= TELEMETRY_INTERVAL_MS;

    if (pollStarved)
    {
      pollCloudCommands();
      lastCommandPoll = millis();
    }
    else if (hbStarved)
    {
      sendHeartbeat();
      lastHeartbeat = millis();
    }
    else if (telemetryDue)
    {
      telemetryNow = false;
      lastSend = now;
      sendData();
    }
    else if (pollDue)
    {
      pollCloudCommands();
      lastCommandPoll = millis();
    }
    else if (heartbeatDue)
    {
      sendHeartbeat();
      lastHeartbeat = millis();
    }
    else if (now - lastOTACheck >= OTA_CHECK_INTERVAL_MS)
    {
      lastOTACheck = now;
      checkAndPerformOTA();
    }

    linkStallCheck(millis());
  }

  // LED indicator: solid when cloud link is up, blinking otherwise
  // (fast blink while a relay fault is latched).
  if (faultActive())
    digitalWrite(LED_PIN, (now / 150) % 2);
  else
    digitalWrite(LED_PIN, gsmReady ? HIGH : ((now / 500) % 2));

  delay(10);
}
