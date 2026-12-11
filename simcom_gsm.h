#pragma once

#include <functional>
#include <HardwareSerial.h>
#include "firmware.h"
#include "device_id.h"
#include "watchdog.h"

#define GSM_RX GSM_RX_PIN
#define GSM_TX GSM_TX_PIN

extern HardwareSerial SerialGSM;

inline String httpCmd(const String &cmd, unsigned long waitTime, bool exitOnOk = true);
extern bool gsmReady;
extern unsigned long lastGSMRetry;
extern String gsmAPN;

// HTTP status of the most recent httpPost()/httpGet(): 0 when no HTTP answer
// arrived at all (modem or network problem), otherwise the server's status.
// The sketch uses it to tell "server said no" (link fine) from "link down".
inline int &lastHttpStatus()
{
  static int status = 0;
  return status;
}

// TLS settings. sslversion 4 (all versions) is what this firmware has always
// used in the field. Build with -DGSM_SSL_VERSION=3 to pin TLS 1.2 once it has
// been checked against the server.
#ifndef GSM_SSL_VERSION
#define GSM_SSL_VERSION 4
#endif

inline void gsmConfigureTls()
{
  httpCmd("AT+CSSLCFG=\"sslversion\",0," + String(GSM_SSL_VERSION), 500);
#ifdef GSM_CA_CERT_FILE
  // Verify the server certificate against a CA already stored on the modem
  // (upload once with AT+CCERTDOWN). Without it the link is encrypted but
  // not authenticated. Test on one unit first: a wrong certificate cuts the
  // device off until it is reflashed over USB.
  httpCmd("AT+CSSLCFG=\"cacert\",0,\"" GSM_CA_CERT_FILE "\"", 500);
  httpCmd("AT+CSSLCFG=\"authmode\",0,1", 500);
#else
  httpCmd("AT+CSSLCFG=\"authmode\",0,0", 500);
#endif
  httpCmd("AT+CSSLCFG=\"ignorelocaltime\",0,1", 500);
  httpCmd("AT+CSSLCFG=\"enableSNI\",0,1", 500);
}

// Received signal strength in dBm, or 0 when unknown (AT+CSQ 0..31, 99 = none).
inline int gsmSignalDbm()
{
  if (!gsmReady) return 0;
  while (SerialGSM.available()) SerialGSM.read();
  String resp = httpCmd("AT+CSQ", 1500);
  int idx = resp.indexOf("+CSQ:");
  if (idx < 0) return 0;
  int comma = resp.indexOf(',', idx);
  if (comma < 0) return 0;
  int raw = resp.substring(idx + 5, comma).toInt();
  if (raw < 0 || raw > 31) return 0;
  return -113 + 2 * raw;
}

// Soft-resets the modem (radio and protocol stack). Used when bring-up keeps
// failing; the ESP32 itself, and so the relays, are not touched.
inline void gsmModemReset()
{
  Serial.println("[GSM] Resetting modem (AT+CFUN=1,1)");
  while (SerialGSM.available()) SerialGSM.read();
  SerialGSM.println("AT+CFUN=1,1");
  idleDelay(15000);   // the A7677S takes ~10 s to come back
  while (SerialGSM.available()) SerialGSM.read();
}

// Registration state from a +CREG:/+CEREG: reply: true for 1 (home) or
// 5 (roaming), whatever the URC mode n is.
inline bool registrationOk(const String &resp, const char *tag)
{
  int idx = resp.indexOf(tag);
  if (idx < 0) return false;
  int comma = resp.indexOf(',', idx);
  if (comma < 0) return false;
  int stat = resp.substring(comma + 1).toInt();
  return stat == 1 || stat == 5;
}

inline void sendAT(const String &cmd, unsigned int waitTime = 2000)
{
  SerialGSM.println(cmd);
  unsigned long start = millis();
  String resp;
  while (millis() - start < waitTime)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      resp += c;
      if (resp.endsWith("OK\r\n") || resp.endsWith("ERROR\r\n"))
        goto done;
    }
    gsmIdle();   // yield, feed the watchdog, keep relay checks running
 }
done:;
}

inline bool initGSM()
{
  Serial.println("[GSM] Initializing A7677S...");
  delay(500);

  {
    const int baudTable[] = { 921600, 115200 };
    int activeBaud = 0;

    for (int b = 0; b < 2; b++)
    {
      if (b > 0)
      {
        Serial.printf("[GSM] Retrying at %d baud...\n", baudTable[b]);
        SerialGSM.end(); delay(100);
        SerialGSM.begin(baudTable[b], SERIAL_8N1, GSM_RX, GSM_TX);
        delay(200);
      }
      while (SerialGSM.available()) SerialGSM.read();
      for (int i = 0; i < 3; i++)
      {
        SerialGSM.println("AT");
        String r;
        unsigned long t = millis();
        while (millis() - t < 2000)
        {
          while (SerialGSM.available())
          {
            char c = SerialGSM.read(); r += c;
          }
          gsmIdle(); // yield, feed watchdog, run relay checks
        }
        if (r.indexOf("OK") >= 0) { activeBaud = baudTable[b]; goto baud_found; }
        delay(500);
      }
    }
    Serial.println("[GSM] Module not responding!");
    return false;

baud_found:
    Serial.printf("[GSM] Module found at %d baud\n", activeBaud);
    if (activeBaud == 115200)
    {
      sendAT("AT+IPREX=921600", 1000);
      delay(100); SerialGSM.flush(); SerialGSM.end(); delay(100);
      SerialGSM.begin(921600, SERIAL_8N1, GSM_RX, GSM_TX);
      delay(200);
      Serial.println("[GSM] Upgraded to 921600 baud");
    }
    while (SerialGSM.available()) SerialGSM.read();
  }

  SerialGSM.println("AT+CPIN?");
  {
    String cpinResp;
    unsigned long t = millis();
    while (millis() - t < 5000)
    {
      while (SerialGSM.available())
      {
        char c = SerialGSM.read();
        cpinResp += c;
      }
      gsmIdle(); // yield, feed watchdog, run relay checks
    }
    if (cpinResp.indexOf("+CPIN: READY") < 0)
    {
      Serial.println("[GSM] No SIM detected!");
      return false;
    }
  }

  sendAT("ATE0");

  Serial.println("[GSM] Checking network...");
  for (int r = 0; r < 20; r++)
  {
    while (SerialGSM.available()) SerialGSM.read();
    SerialGSM.println("AT+CREG?");
    String resp;
    unsigned long t = millis();
    while (millis() - t < 2000)
    {
      while (SerialGSM.available())
      {
        char c = SerialGSM.read();
        resp += c;
      }
      gsmIdle(); // yield, feed watchdog, run relay checks
    }
    if (registrationOk(resp, "+CREG:"))
    {
      Serial.println("[GSM] Network registered!");
      break;
    }
    if (r == 19)
    {
      Serial.println("[GSM] Network registration failed");
      return false;
    }
    idleDelay(3000);
  }

  sendAT("AT+CGDCONT=1,\"IP\",\"" + gsmAPN + "\"", 3000);
  sendAT("AT+CGATT=1", 5000);

  Serial.println("[GSM] Activating PDP context...");
  for (int r = 0; r < 5; r++)
  {
    sendAT("AT+CGACT=1,1", 15000);
    while (SerialGSM.available()) SerialGSM.read();
    SerialGSM.println("AT+CGACT?");
    String actResp;
    unsigned long t = millis();
    while (millis() - t < 3000)
    {
      while (SerialGSM.available())
      {
        char c = SerialGSM.read();
        actResp += c;
      }
      gsmIdle(); // yield, feed watchdog, run relay checks
    }
    if (actResp.indexOf("+CGACT: 1,1") >= 0) break;
    if (r == 4)
    {
      Serial.println("[GSM] PDP context activation failed");
      return false;
    }
  }

  sendAT("AT+CGPADDR=1", 3000);

  sendAT("AT+HTTPTERM", 1000);
  delay(100);
  String initResp = httpCmd("AT+HTTPINIT", 3000);
  if (initResp.indexOf("ERROR") >= 0)
  {
    Serial.println("[GSM] HTTPINIT failed");
    return false;
  }

  gsmConfigureTls();

  return true;
}

inline String httpCmd(const String &cmd, unsigned long waitTime, bool exitOnOk)
{
  SerialGSM.println(cmd);
  unsigned long start = millis();
  String resp;
  while (millis() - start < waitTime)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      resp += c;
      if (exitOnOk && (resp.endsWith("OK\r\n") || resp.endsWith("ERROR\r\n")))
        goto done;
    }
    gsmIdle(); // yield, feed watchdog, run relay checks — waitTime here can be tens of seconds
  }
done:
  return resp;
}

inline String httpActionCmd(int method, unsigned long timeout)
{
  String cmd = "AT+HTTPACTION=" + String(method);
  SerialGSM.println(cmd);
  unsigned long start = millis();
  String resp;
  int actionIdx = -1;
  while (millis() - start < timeout)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      resp += c;
      if (actionIdx < 0) actionIdx = resp.lastIndexOf("+HTTPACTION:");
      if (actionIdx >= 0 && resp.endsWith("\r\n"))
      {
        delay(5);
        while (SerialGSM.available())
        {
          char d = SerialGSM.read();
          resp += d;
        }
        goto done;
      }
    }
    gsmIdle(); // yield, feed watchdog, run relay checks — timeout here can be up to 120s (OTA download)
  }
done:
  return resp;
}

inline bool waitPrompt(unsigned long timeout)
{
  unsigned long t = millis();
  String buf;
  while (millis() - t < timeout)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      buf += c;
      if (c == '>' || buf.indexOf("DOWNLOAD") >= 0) return true;
    }
    gsmIdle(); // yield, feed watchdog, run relay checks
  }
  Serial.println("[HTTP] Prompt timeout");
  return false;
}

inline bool httpSetupSession();

inline bool httpPost(const String &path, const String &payload, String *responseBody = nullptr)
{
  lastHttpStatus() = 0;
  if (!gsmReady) return false;

  String currentUrl = String(API_SERVER) + path;

  // NOTE: AT+HTTPPARA="REDIR",1 tells the modem to follow HTTP redirects
  // itself, so there is no application-level redirect handling to do here.
  // This function retries the whole POST up to 3 times on transient
  // failure, resetting the modem's HTTP session before the final retry.
  for (int retry = 0; retry < 3; retry++)
  {
    httpCmd("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 200);
    httpCmd("AT+HTTPPARA=\"REDIR\",1", 200);

    String urlResp = httpCmd("AT+HTTPPARA=\"URL\",\"" + currentUrl + "\"", 500);
    if (urlResp.indexOf("ERROR") >= 0)
    {
      Serial.println("[HTTP] URL setup failed");
      goto http_fail;
    }

    while (SerialGSM.available()) SerialGSM.read();
    SerialGSM.print("AT+HTTPDATA=");
    SerialGSM.print(payload.length());
    SerialGSM.println(",1000");

    if (!waitPrompt(5000))
    {
      Serial.println("[HTTP] No prompt after HTTPDATA");
      goto http_fail;
    }

    // Exactly payload.length() bytes, as declared to AT+HTTPDATA. println()
    // added a CR LF that the modem then read as a stray AT line.
    SerialGSM.print(payload);

    {
      String dataConfirm;
      unsigned long t = millis();
      while (millis() - t < 500)
      {
        while (SerialGSM.available())
        {
          char c = SerialGSM.read();
          dataConfirm += c;
          if (dataConfirm.endsWith("OK\r\n") || dataConfirm.endsWith("ERROR\r\n"))
            goto data_done;
        }
        gsmIdle(); // yield, feed watchdog, run relay checks
      }
      data_done: ;
    }

    {
      String resp = httpActionCmd(1, 60000);

      int code = 0;
      int idx = resp.indexOf("+HTTPACTION:");
      if (idx >= 0)
      {
        int c1 = resp.indexOf(',', idx + 12);
        int c2 = resp.indexOf(',', c1 + 1);
        if (c2 > 0)
          code = resp.substring(c1 + 1, c2).toInt();
      }
      if (code >= 100 && code < 600) lastHttpStatus() = code;

      if (code >= 200 && code < 300)
      {
        if (responseBody != nullptr)
        {
          String readResp = httpCmd("AT+HTTPREAD=0,4096", 3000, false);
          int rIdx = readResp.indexOf("+HTTPREAD:");
          if (rIdx >= 0)
          {
            int nl = readResp.indexOf("\r\n", rIdx);
            if (nl >= 0)
            {
              int endIdx = readResp.indexOf("\r\n+HTTPREAD: 0", nl + 2);
              int okIdx = readResp.indexOf("\r\nOK\r\n", nl + 2);
              int cut = -1;
              if (endIdx >= 0 && okIdx >= 0) cut = (endIdx < okIdx) ? endIdx : okIdx;
              else if (endIdx >= 0) cut = endIdx;
              else if (okIdx >= 0) cut = okIdx;
              if (cut >= 0)
                *responseBody = readResp.substring(nl + 2, cut);
            }
          }
        }
        return true;
      }

      if (code >= 400 && code < 500)
      {
        Serial.printf("[HTTP] Rejected by server: %d\n", code);
        return false;
      }
    }

    http_fail:
    if (retry == 0) { delay(200); continue; }
    if (retry == 1)
    {
      if (!httpSetupSession()) { gsmReady = false; return false; }
      delay(200);
      continue;
    }
    break;
  }

  return false;
}

inline bool httpGet(const String &path, String *responseBody = nullptr)
{
  lastHttpStatus() = 0;
  if (!gsmReady) return false;

  String currentUrl = String(API_SERVER) + path;

  // See the note in httpPost() — redirects are handled by the modem itself
  // via AT+HTTPPARA="REDIR",1; this loop is a retry-on-failure loop only.
  for (int retry = 0; retry < 3; retry++)
  {
    httpCmd("AT+HTTPPARA=\"REDIR\",1", 200);

    String urlResp = httpCmd("AT+HTTPPARA=\"URL\",\"" + currentUrl + "\"", 500);
    if (urlResp.indexOf("ERROR") >= 0) goto http_get_fail;

    {
      String resp = httpActionCmd(0, 30000);

      int code = 0;
      int idx = resp.indexOf("+HTTPACTION:");
      if (idx >= 0)
      {
        int c1 = resp.indexOf(',', idx + 12);
        int c2 = resp.indexOf(',', c1 + 1);
        if (c2 > 0) code = resp.substring(c1 + 1, c2).toInt();
      }
      if (code >= 100 && code < 600) lastHttpStatus() = code;

      if (code >= 200 && code < 300)
      {
        if (responseBody != nullptr)
        {
          String readResp = httpCmd("AT+HTTPREAD=0,4096", 3000, false);
          int rIdx = readResp.indexOf("+HTTPREAD:");
          if (rIdx >= 0)
          {
            int nl = readResp.indexOf("\r\n", rIdx);
            if (nl >= 0)
            {
              int endIdx = readResp.indexOf("\r\n+HTTPREAD: 0", nl + 2);
              int okIdx = readResp.indexOf("\r\nOK\r\n", nl + 2);
              int cut = -1;
              if (endIdx >= 0 && okIdx >= 0) cut = (endIdx < okIdx) ? endIdx : okIdx;
              else if (endIdx >= 0) cut = endIdx;
              else if (okIdx >= 0) cut = okIdx;
              if (cut >= 0)
                *responseBody = readResp.substring(nl + 2, cut);
            }
          }
        }
        return true;
      }

      if (code >= 400 && code < 500) return false;
    }

    http_get_fail:
    if (retry == 0) { delay(200); continue; }
    if (retry == 1)
    {
      if (!httpSetupSession()) { gsmReady = false; return false; }
      delay(200);
      continue;
    }
    break;
  }

  return false;
}

// ==================== HTTP Session Helpers ====================

// ==================== Serial helpers ====================

static void drainSerial()
{
  while (SerialGSM.available()) { SerialGSM.read(); delay(1); }
}

// Abort any in-flight HTTP transfer and clear the serial line. A stall timeout
// leaves the modem still streaming the aborted body; without teardown, later AT
// commands (range retries, DIAG, telemetry POSTs) are answered around those
// leftover bytes — responses desync (DIAG shows the previous command's reply),
// retries steadily lose throughput, and telemetry ends up wedged in repeated
// "URL setup failed" / "SIM SEND FAILED" until reboot.
static void httpTeardown()
{
  SerialGSM.print("AT+HTTPTERM\r\n");
  delay(120);
  drainSerial();
}

static void consumeOK(unsigned long timeout_ms)
{
  unsigned long t = millis();
  const char pattern[] = "OK\r\n";
  int match = 0;
  while (millis() - t < timeout_ms)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      if (c == pattern[match]) { match++; if (pattern[match] == 0) return; }
      else { match = (c == pattern[0]) ? 1 : 0; }
    }
    gsmIdle(); // yield, feed watchdog, run relay checks
  }
}

inline bool httpSetupSession()
{
  // Clear leftover streaming bytes from a previous aborted download first, so
  // they cannot corrupt the response to this HTTPINIT.
  drainSerial();

  httpCmd("AT+HTTPTERM", 500);
  delay(100);
  if (httpCmd("AT+HTTPINIT", 3000).indexOf("ERROR") >= 0) return false;
  gsmConfigureTls();
  httpCmd("AT+HTTPPARA=\"REDIR\",1", 200);
  httpCmd("AT+HTTPPARA=\"TIMEOUT\",180", 200);
  httpCmd("AT+HTTPPARA=\"BREAK\",0", 200);
  httpCmd("AT+HTTPPARA=\"BUFFER\",0", 200);
  return true;
}

// ==================== Streaming Binary Download ====================
// Reads entire HTTP body via a single AT+HTTPREAD=0,total call, handling the
// modem's multi-segment "+HTTPREAD: <len>" framing until a "+HTTPREAD: 0"
// terminator. Feeds raw binary data to the callback without String buffering.

typedef std::function<bool(uint8_t *data, size_t len, size_t totalWritten, size_t totalSize)> StreamCallback;

inline bool gsmDownloadStreamOnce(const String &url, StreamCallback cb)
{
  if (!gsmReady) return false;

  // Hoisted so the http_fail gotos below cannot leap across any initialized
  // declaration (C++ forbids jumping past one that is still in scope).
  String resp;
  int code = 0, contentLen = 0;
  int p = -1;

  if (!httpSetupSession()) return false;

  if (httpCmd("AT+HTTPPARA=\"URL\",\"" + url + "\"", 500).indexOf("ERROR") >= 0) goto http_fail;
  httpCmd("AT+HTTPPARA=\"CONTENT\",\"application/octet-stream\"", 200);

  // Ranged (206) requests are tiny and arrive fast; a long 60s wait just
  // burns time inside a connection the network may already have killed.
  resp = httpActionCmd(0, 25000);

  p = resp.indexOf("+HTTPACTION:");
  if (p >= 0)
  {
    int c1 = resp.indexOf(',', p + 12);
    int c2 = resp.indexOf(',', c1 + 1);
    int c3 = resp.indexOf(',', c2 + 1);
    if (c1 > 0 && c2 > 0)
    {
      code = resp.substring(c1 + 1, c2).toInt();
      if (c3 > 0) contentLen = resp.substring(c2 + 1, c3).toInt();
      else contentLen = resp.substring(c2 + 1).toInt();
    }
  }
  if ((code != 200 && code != 206) || contentLen <= 0) goto http_fail;

  while (SerialGSM.available()) SerialGSM.read();
  SerialGSM.print("AT+HTTPREAD=0,");
  SerialGSM.println(contentLen);

  {
    size_t total = 0;
    unsigned long last = millis();
    // A 4KB range arrives in seconds on a healthy link, so 20s of total
    // silence means the connection is dead — bail out and let the wrapper
    // back off + retry rather than sit in a corpse of a session.
    const unsigned long STALL_TIMEOUT = 20000;
    const unsigned long HEADER_LINE_TIMEOUT = 5000;

    uint8_t buf[1024];
    const char prefix[] = "+HTTPREAD: ";
    size_t pPos = 0;
    size_t segRemain = 0;
    bool readingHeader = true;

    while (total < (size_t)contentLen)
    {
      if (millis() - last > STALL_TIMEOUT)
      {
        Serial.printf("[HTTP] Stream stalled at %u/%d bytes\n",
                       (unsigned)total, contentLen);
        goto http_fail;
      }

      if (segRemain > 0)
      {
        size_t want = segRemain > sizeof(buf) ? sizeof(buf) : segRemain;
        size_t got = SerialGSM.readBytes(buf, want);
        if (got > 0)
        {
          last = millis();
          if (!cb(buf, got, total, contentLen)) goto http_fail;
          segRemain -= got;
          total += got;
        }
        else
        {
          gsmIdle();
        }
        continue;
      }

      if (readingHeader && SerialGSM.available())
      {
        char c = SerialGSM.read();
        last = millis();

        if (c == prefix[pPos])
        {
          pPos++;
          if (pPos == strlen(prefix))
          {
            pPos = 0;

            String line;
            unsigned long ls = millis();
            bool gotNL = false;
            while (millis() - ls < HEADER_LINE_TIMEOUT)
            {
              if (SerialGSM.available())
              {
                c = SerialGSM.read();
                last = millis();
                ls = millis();
                if (c == '\n') { gotNL = true; break; }
                line += c;
              }
              else
              {
                gsmIdle(); // yield, feed watchdog, run relay checks
              }
            }
            if (!gotNL) goto http_fail;

            int comma = line.indexOf(',');
            String ns = (comma >= 0) ? line.substring(0, comma) : line;
            ns.trim();
            bool numeric = ns.length() > 0;
            for (size_t i = 0; i < ns.length() && numeric; i++)
              if (!isDigit(ns[i])) numeric = false;
            if (!numeric) goto http_fail;

            size_t segLen = (size_t)ns.toInt();
            if (segLen == 0)
              readingHeader = false;
            else
              segRemain = segLen;
          }
        }
        else
        {
          pPos = (c == prefix[0]) ? 1 : 0;
        }
      }
      else
      {
        gsmIdle(); // yield, feed watchdog, run relay checks when nothing is currently available
      }
    }

    consumeOK(3000);
    return true;
  }

http_fail:
  httpTeardown();
  return false;
}

// ==================== Range-based OTA Download (Resume-Safe) ====================
// Cat-1 links (A7677S) routinely drop a single long-lived HTTP stream mid-way
// (observed stalling around 50% of a 333KB image). Instead of one big download,
// pull the firmware in 8KB ranges, each over its own HTTP session. If a range
// stalls or returns incomplete, gsmDownloadStreamOnce tears the session down
// cleanly (AT+HTTPTERM + serial drain) so every retry starts from a pristine
// modem state, then this wrapper re-attempts just that range a few times
// instead of aborting the entire OTA.

inline bool gsmDownloadStream(const String &url, size_t expectedSize, StreamCallback cb)
{
  if (expectedSize == 0) return false;

  // Field observed behavior (A7677S): the network reliably kills a downlink
  // connection somewhere in the 5-23KB range regardless of session, and takes
  // 10-30s to recover after a kill. Keep ranges small enough that a transfer
  // almost always finishes inside that healthy window, so each range is a win
  // rather than a coin-flip. Retry each range hard with growing gaps.
  const size_t RANGE_SIZE = 4096;
  const int RANGE_RETRIES = 5;

  // Whole-range buffer. A range is only handed to the flash callback once it
  // has arrived fully intact: ESP32 Update.write appends at an internal cursor
  // and CANNOT rewind, so flashing partial bytes from a retried range shifts
  // every later write out of alignment and silently corrupts the image (the
  // byte counter still reaches 100% while the flash holds garbage). Buffering
  // per range guarantees each byte is written to its exact offset exactly once.
  uint8_t *rangeBuf = (uint8_t *)malloc(RANGE_SIZE);
  if (!rangeBuf)
  {
    Serial.println("[OTA] Out of memory for download buffer");
    return false;
  }

  size_t total = 0;

  while (total < expectedSize)
  {
    size_t end = min(total + RANGE_SIZE, expectedSize);
    size_t rangeLen = end - total;
    String rangeUrl = url;
    rangeUrl += (url.indexOf('?') >= 0) ? "&start=" : "?start=";
    rangeUrl += total;
    rangeUrl += "&end=";
    rangeUrl += end;

    bool gotRange = false;

    for (int attempt = 0; attempt < RANGE_RETRIES && !gotRange; attempt++)
    {
      if (attempt > 0)
      {
        Serial.printf(
          "[OTA] Retrying range %u-%u (attempt %d/%d)\n",
          (unsigned)total, (unsigned)end, attempt + 1, RANGE_RETRIES
        );
        // Exponential backoff (3s/12s/27s/48s): the network needs ~10-30s to
        // recover after killing a connection, so immediate retries fail on a
        // dead link. Spacing them out lands each retry in a fresh healthy
        // window. delay() also yields, feeding the idle task.
        idleDelay(3000UL * (unsigned long)attempt * (unsigned long)attempt);
      }

      // Each attempt re-downloads the whole range into the buffer from scratch;
      // nothing is flashed until the range is complete, so partial attempts are
      // thrown away and cannot disturb the Update cursor.
      size_t filled = 0;

      bool ok = gsmDownloadStreamOnce(
        rangeUrl,
        [rangeBuf, &filled, rangeLen](uint8_t *data, size_t len, size_t, size_t) -> bool
        {
          if (filled + len > rangeLen) return false;
          memcpy(rangeBuf + filled, data, len);
          filled += len;
          return true;
        }
      );

      if (ok && filled == rangeLen)
        gotRange = true;
    }

    if (!gotRange)
    {
      Serial.printf(
        "[OTA] Giving up on range %u-%u after %d attempts\n",
        (unsigned)total, (unsigned)end, RANGE_RETRIES
      );
      // Network diagnostics: repeated mid-transfer stalls usually mean a weak
      // or slow radio link. Print signal strength + current network mode so a
      // field engineer can tell GPRS/2G fallback from a genuine coverage issue.
      drainSerial();
      Serial.printf("[DIAG] CSQ: %s\n", httpCmd("AT+CSQ", 1000).c_str());
      Serial.printf("[DIAG] CNMP: %s\n", httpCmd("AT+CNMP?", 1000).c_str());
      Serial.printf("[DIAG] COPS: %s\n", httpCmd("AT+COPS?", 1000).c_str());
      free(rangeBuf);
      return false;
    }

    if (!cb(rangeBuf, rangeLen, total, expectedSize))
    {
      free(rangeBuf);
      return false;
    }
    total += rangeLen;

    // Cumulative progress for the field log.
    int pct = (int)((total * 100UL) / expectedSize);
    Serial.printf(
      "[OTA] %d%% (%u/%u KB)\n",
      pct, (unsigned)(total / 1024), (unsigned)(expectedSize / 1024)
    );
  }

  free(rangeBuf);
  return total == expectedSize;
}

// ==================== OTA Check ====================

// Extracts a quoted string value for "key" from a flat JSON response, e.g.
// extractJsonString(resp, "version") on {"version":"1.2.3"} -> "1.2.3".
// Returns "" if the key isn't present. Not a general JSON parser — same
// assumption the rest of this file already makes about the backend's
// flat, single-level response shape.
inline String extractJsonString(const String &response, const String &key)
{
  String needle = "\"" + key + "\":\"";
  int start = response.indexOf(needle);
  if (start < 0) return "";
  start += needle.length();
  int end = response.indexOf("\"", start);
  if (end < 0) return "";
  return response.substring(start, end);
}

inline bool checkOTAUpdate(String &outUrl, String &outVersion, size_t &outSize, String &outMd5)
{
  if (!gsmReady) return false;

  String payload = "{";
  payload += "\"device_id\":\"" + deviceID + "\",";
  payload += "\"current_version\":\"" FW_VERSION "\",";
  payload += "\"channel\":\"" FW_CHANNEL "\"";
  payload += "}";

  String response;
  if (!httpPost(API_FW_CHECK_PATH, payload, &response))
    return false;

  if (response.indexOf("\"update_available\":true") < 0)
    return false;

  outUrl = extractJsonString(response, "firmware_url");
  if (outUrl.length() == 0) return false;

  outVersion = extractJsonString(response, "version");
  if (outVersion.length() == 0) return false;

  // Optional: not every backend deployment will have this populated yet.
  // Empty just means performOTA() proceeds without integrity verification
  // (it logs and reports that loudly rather than silently skipping it).
  outMd5 = extractJsonString(response, "md5");

  Serial.printf("[OTA] check response: \"%s\"\n", response.c_str());

  int sizeColon = response.indexOf("\"size\":");
  if (sizeColon >= 0)
  {
    int p = sizeColon + 7;
    while (p < (int)response.length() && (response.charAt(p) == ' ' || response.charAt(p) == '\t')) p++;
    int sizeEnd = p;
    while (sizeEnd < (int)response.length() && isDigit(response.charAt(sizeEnd))) sizeEnd++;
    if (sizeEnd > p)
      outSize = (size_t)response.substring(p, sizeEnd).toInt();
    else
    {
      outSize = 0;
      Serial.println("[OTA] WARNING: no size digits found after \"size\":");
    }
  }
  else
  {
    outSize = 0;
    Serial.println("[OTA] WARNING: \"size\": not found in response!");
  }

  return true;
}

inline String jsonEscape(const String &in)
{
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); i++)
  {
    char c = in.charAt(i);
    switch (c)
    {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n";  break;
      case '\r': out += "\\r";  break;
      case '\t': out += "\\t";  break;
      default:
        if ((unsigned char)c < 0x20)
        {
          // Skip other control characters rather than emit invalid JSON.
        }
        else
        {
          out += c;
        }
    }
  }
  return out;
}

inline void reportFirmwareStatus(const String &status, const String &detail)
{
  if (!gsmReady) return;

  String payload = "{";
  payload += "\"device_id\":\"" + jsonEscape(deviceID) + "\",";
  payload += "\"current_version\":\"" FW_VERSION "\",";
  payload += "\"status\":\"" + jsonEscape(status) + "\",";
  payload += "\"detail\":\"" + jsonEscape(detail) + "\"";
  payload += "}";

  httpPost(API_FW_STATUS_PATH, payload, nullptr);
}
