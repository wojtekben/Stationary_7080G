
#include "logging.h"
#include "rtc_shared.h"     // provides extern rtc (ESP32Time rtc)
#include "utilities.h"
#include "helpers.h"

#include "esp_task_wdt.h"
#include "esp_system.h"
constexpr int WDT_TIMEOUT_S = 30;   // choose 10–30s depending on worst-case work

#define XPOWERS_CHIP_AXP2101
#include "XPowersLib.h"     // PMU for hard power-cycle
#define MODEM_SERVER_IP   "3.75.223.188"
#define MODEM_SERVER_PORT 38411
#define CID 0
#include "modem.h"



// ---- Externals provided by your project ----
extern int  globalRetry;
extern char responseBuffer[256];
extern bool timeUpdatedFromNetwork;
extern XPowersPMU PMU;

// ---- Local configuration ----
static const char* SERVER_IP   = MODEM_SERVER_IP;
static const uint16_t SERVER_PORT = MODEM_SERVER_PORT;
static const int UDP_CID = CID;

static volatile bool g_socketOpen = false;

// ---- Small helpers ----
static inline void feedWDT() {
  // Call is safe even if WDT not initialized (no-op in ROM on some builds)
  esp_task_wdt_reset();
}

static void flushUart() {
  // Drain any pending bytes (URCs/leftovers) before sending new command
  unsigned long t0 = millis();
  while ((millis() - t0) < 20) {
    while (Serial1.available()) { (void)Serial1.read(); t0 = millis(); }
    vTaskDelay(1);
  }
}

// Replace/ADD these helpers in modem.cpp

// Wait for any of the tokens; return index (>=0) or -1 on timeout/error.
static int readUntilAny(const char* const* tokens, size_t ntok, uint32_t timeout_ms) {
  unsigned long t0 = millis();
  size_t n = 0;
  responseBuffer[0] = '\0';

  while ((millis() - t0) < timeout_ms) {
    while (Serial1.available()) {
      char c = Serial1.read();
      if (n < sizeof(responseBuffer) - 1) responseBuffer[n++] = c;
      responseBuffer[n] = '\0';

      if (strstr(responseBuffer, "ERROR") || strstr(responseBuffer, "+CME ERROR"))
        return -1;

      for (size_t i = 0; i < ntok; ++i) {
        if (tokens[i] && strstr(responseBuffer, tokens[i])) return (int)i;
      }
    }
    esp_task_wdt_reset();
    vTaskDelay(1);
  }
  return -1;
}

static bool caopenQueryShowsOpen(int cid) {
  // Your proven fallback: AT+CAOPEN?
  flushUart();
  Serial1.println("AT+CAOPEN?");
  // Look for our cid tuple; give it a second
  const char* toks[] = {"OK"};
  (void)readUntilAny(toks, 1, 1200);

  // quick scan of the buffer
  char pattern[24];
  snprintf(pattern, sizeof(pattern), "%d,0,UDP", cid);
  return strstr(responseBuffer, pattern) != nullptr;
}



static bool readUntilOneOf(const char* a, const char* b, uint32_t timeout_ms, bool* matchedA) {
  unsigned long t0 = millis();
  size_t n = 0;
  responseBuffer[0] = '\0';
  *matchedA = false;

  while ((millis() - t0) < timeout_ms) {
    while (Serial1.available()) {
      char c = Serial1.read();
      if (n < sizeof(responseBuffer) - 1) responseBuffer[n++] = c;
      responseBuffer[n] = '\0';

      if (strstr(responseBuffer, "ERROR") || strstr(responseBuffer, "+CME ERROR")) {
        return false;
      }
      if (a && strstr(responseBuffer, a)) { *matchedA = true; return true; }
      if (b && strstr(responseBuffer, b)) { *matchedA = false; return true; }
    }
    feedWDT();
    vTaskDelay(1);
  }
  return false;
}

static bool readUntil(const char* token, uint32_t timeout_ms) {
  bool dummy;
  return readUntilOneOf(token, nullptr, timeout_ms, &dummy);
}

static bool atExpect(const char* cmd, const char* expect, uint32_t timeout_ms) {
  flushUart();
  Serial1.println(cmd);
  return readUntil(expect, timeout_ms);
}

static bool waitForOK(uint32_t timeout_ms) {
  return readUntil("OK", timeout_ms);
}

// ---- Power control ----
void modemReset() {
  logMessage("Modem PWRKEY pulse (soft reset)...");
  pinMode(BOARD_MODEM_PWR_PIN, OUTPUT);
  digitalWrite(BOARD_MODEM_PWR_PIN, LOW);
  delay(100);
  digitalWrite(BOARD_MODEM_PWR_PIN, HIGH);
  delay(1200);                   // typical PWRKEY low duration
  digitalWrite(BOARD_MODEM_PWR_PIN, LOW);
  delay(3000);
  logMessage("Modem reset completed.");
}

void hardModemPowerCycle() {
  logMessage("Hard modem power-cycle via AXP2101 DC3...");
  // Cut main rail
  PMU.disableDC3();
  digitalWrite(BOARD_MODEM_PWR_PIN, LOW);
  delay(2000);
  // Restore rail
  PMU.enableDC3();
  delay(100);
  // Boot with proper PWRKEY pulse
  pinMode(BOARD_MODEM_PWR_PIN, OUTPUT);
  digitalWrite(BOARD_MODEM_PWR_PIN, LOW);
  delay(1200);
  digitalWrite(BOARD_MODEM_PWR_PIN, HIGH);
  delay(3000);
  digitalWrite(BOARD_MODEM_PWR_PIN, LOW);
  // Clear DTR to avoid PSM during init
  pinMode(BOARD_MODEM_DTR_PIN, OUTPUT);
  digitalWrite(BOARD_MODEM_DTR_PIN, LOW);
  g_socketOpen = false;
}

// ---- Socket helpers ----
static void tryCloseSocket() {
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "AT+CACLOSE=%d", UDP_CID);
  atExpect(cmd, "OK", 5000);   // ignore result
  g_socketOpen = false;
}

static bool openUdpSocket() {
  if (g_socketOpen) return true;

  tryCloseSocket();

  char cmd[96];
  snprintf(cmd, sizeof(cmd), "AT+CAOPEN=%d,0,\"UDP\",\"%s\",%u", UDP_CID, SERVER_IP, SERVER_PORT);

  flushUart();
  Serial1.println(cmd);

  // We will accept any order of:
  //   - immediate "OK"
  //   - URC "+CAOPEN: <cid>,<err>"
  // Some FW emits only the URC.
  bool sawOK = false, sawURC = false, urcSuccess = false;
  unsigned long deadline = millis() + 20000;

  while (millis() < deadline && !(sawURC && (sawOK || urcSuccess))) {
    const char* toks[] = {"OK", "+CAOPEN:"};
    int idx = readUntilAny(toks, 2, 2000);
    if (idx == 0) {        // OK
      sawOK = true;
    } else if (idx == 1) { // +CAOPEN:
      // Parse last +CAOPEN: we saw
      int urcCid = -1, err = -1;
      char* p = strstr(responseBuffer, "+CAOPEN:");
      char* last = p;
      while (p) { last = p; p = strstr(p + 1, "+CAOPEN:"); }
      if (last && sscanf(last, "+CAOPEN: %d,%d", &urcCid, &err) == 2 && urcCid == UDP_CID && err == 0) {
        urcSuccess = true;
      }
      sawURC = true;
    } else {
      // timeout slice; keep looping until deadline
    }
  }

  // Success if URC explicitly says success OR (OK and query shows open)
  if (urcSuccess || (sawOK && caopenQueryShowsOpen(UDP_CID))) {
    g_socketOpen = true;
    return true;
  }

  // Final fallback: tiny settle + query
  vTaskDelay(pdMS_TO_TICKS(500));
  if (caopenQueryShowsOpen(UDP_CID)) {
    g_socketOpen = true;
    return true;
  }

  logMessage("CAOPEN failed (no OK/URC success)");
  return false;
}


// ---- Public functions ----
bool testAT() {
  return atExpect("AT", "OK", 1000);
}

void modemStartupProcedure() {
  int retry = 0;
  while (!testAT()) {
    if (++retry > 6) {
      globalRetry++;
      logMessage("AT test failed → soft reset modem");
      modemReset();
      retry = 0;
      if (globalRetry > 10) {
        logMessage("Too many AT failures → HARD power cycle");
        hardModemPowerCycle();
        globalRetry = 0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(300));
  }
}

bool modemInit() {
  // Disable sleep during bring-up for stability
  atExpect("AT+CSCLK=0", "OK", 5000);
  atExpect("AT+CPSMS=0", "OK", 5000);
  atExpect("AT+CEDRXS=0", "OK", 5000);

  // SIM ready
  if (!atExpect("AT+CPIN?", "READY", 6000)) { logMessage("CPIN? failed"); return false; }

  // LTE-M (Cat-M1)
  if (!atExpect("AT+CNMP=38", "OK", 7000)) { logMessage("CNMP failed"); return false; }

  // Full RF
  if (!atExpect("AT+CFUN=1", "OK", 15000)) { logMessage("CFUN failed"); return false; }

  // Attach can take time
  if (!atExpect("AT+CGATT?", "1", 30000)) { logMessage("CGATT? not attached"); return false; }

  // APN config (adjust "IOT" if your operator requires a specific APN)
  atExpect("AT+CGNAPN", "OK", 5000);
  if (!atExpect("AT+CNCFG=0,1,\"IOT\"", "OK", 5000)) { logMessage("CNCFG failed"); return false; }

  // Activate PDP
  if (!atExpect("AT+CNACT=0,1", "OK", 20000)) { logMessage("CNACT=0,1 failed"); return false; }
  if (!atExpect("AT+CNACT?", "+CNACT: 0,1", 8000)) { logMessage("CNACT? not active"); return false; }

  // Registration (not fatal if PDP is up)
  if (!atExpect("AT+CREG?", "0,1", 4000)) {
    (void)atExpect("AT+CREG?", "0,5", 4000);
  }

  // Time sync now so your main can skip it until tomorrow
  timeUpdatedFromNetwork = setTime();

  g_socketOpen = false;
  return true;
}

void modemInitProcedure() {
  int attempts = 0;
  while (!modemInit()) {
    globalRetry++;
    attempts++;
    logMessage("modemInit() failed, retrying...");
    if (globalRetry > 5 || attempts > 3) {
      logMessage("Too many init failures → HARD power cycle");
      hardModemPowerCycle();
      attempts = 0;
      globalRetry = 0;
    } else {
      modemReset();
    }
  }
}

bool sendUDP(const uint8_t* data, size_t len) {
  if (!openUdpSocket()) {
    logMessage("Socket open failed");
    return false;
  }

  char cmd[32];
  snprintf(cmd, sizeof(cmd), "AT+CASEND=%d,%u", UDP_CID, (unsigned)len);

  // Wait for prompt
  flushUart();
  Serial1.println(cmd);

  // ❌ (const char*[]){ ">"}  // C99 only
  // ✅ C++-friendly local array:
  const char* promptTok[] = { ">" };
  if (readUntilAny(promptTok, 1, 7000) < 0) {
    logMessage("CASEND: no prompt");
    g_socketOpen = false;
    return false;
  }

  Serial1.write(data, len);

  // Accept any of these success indicators
  const char* okTokens[] = { "SEND OK", "OK", "+CASEND:" };
  int which = readUntilAny(okTokens, 3, 12000);
  if (which >= 0) return true;

  logMessage("CASEND: no success token");
  g_socketOpen = false;
  return false;
}

bool isConnectionOpen() {
  return g_socketOpen || caopenQueryShowsOpen(UDP_CID);
}

// ---- Time utilities ----
bool extractTimestamp(char inputBuffer[256], char outputBuffer[100], size_t outputBufferSize) {
  const char* startToken = "+CCLK: \"";
  char* startPtr = strstr(inputBuffer, startToken);
  if (!startPtr) {
    strncpy(outputBuffer, "ERR: TOKEN NOT FOUND", outputBufferSize - 1);
    outputBuffer[outputBufferSize - 1] = '\0';
    logMessage(outputBuffer);
    return false;
  }
  startPtr += strlen(startToken);
  char* endPtr = strchr(startPtr, '\"');
  if (!endPtr) {
    strncpy(outputBuffer, "ERR: NO END QUOTE", outputBufferSize - 1);
    outputBuffer[outputBufferSize - 1] = '\0';
    logMessage(outputBuffer);
    return false;
  }
  size_t length = (size_t)(endPtr - startPtr);
  if (length >= outputBufferSize) {
    strncpy(outputBuffer, "ERR: TOO LARGE", outputBufferSize - 1);
    outputBuffer[outputBufferSize - 1] = '\0';
    logMessage(outputBuffer);
    return false;
  }
  strncpy(outputBuffer, startPtr, length);
  outputBuffer[length] = '\0';
  return true;
}

bool setTime() {
  // 1) Configure and trigger NTP
  atExpect("AT+CNTP=\"pool.ntp.org\",0,0,2", "OK", 5000);
  vTaskDelay(pdMS_TO_TICKS(200));

  flushUart();
  Serial1.println("AT+CNTP");

  // Wait up to ~15s for either immediate OK and/or the URC "+CNTP: <rc>,..."
  bool ntpSucceeded = false;
  unsigned long deadline = millis() + 15000;
  while (millis() < deadline) {
    const char* ntpToks[] = { "OK", "+CNTP:" };
    int idx = readUntilAny(ntpToks, 2, 2000);
    if (idx < 0) break;        // timeout slice
    if (idx == 1) {            // saw +CNTP:
      // Success usually indicated by "+CNTP: 1"
      if (strstr(responseBuffer, "+CNTP: 1")) ntpSucceeded = true;
      break; // we can proceed to CCLK?
    }
    // if idx == 0 we saw OK; keep looping for URC or until deadline
  }

  // 2) Query clock; IMPORTANT: read until OK so we have the full line
  flushUart();
  Serial1.println("AT+CCLK?");
  const char* okTok[] = { "OK" };
  if (readUntilAny(okTok, 1, 3000) < 0) {
    logMessage("CCLK? no OK");
    return false;
  }

  // 3) Extract the quoted timestamp
  char stamp[100];
  if (!extractTimestamp(responseBuffer, stamp, sizeof(stamp))) {
    logMessage("extractTimestamp failed");
    return false;
  }

  // Expected like: "yy/MM/dd,hh:mm:ss+zz" (timezone tail optional)
  int yy, MM, dd, hh, mm, ss;
  if (sscanf(stamp, "%d/%d/%d,%d:%d:%d", &yy, &MM, &dd, &hh, &mm, &ss) != 6) {
    logMessage("NTP parse fail");
    return false;
  }

  // Sanity: SIM modems report yy in 00..60 (for 2000..2060)
  if (yy > 60) {
    logMessage("No update from network (yy>60)");
    return false;
  }

  struct tm t{};
  t.tm_year = (yy + 2000) - 1900; // years since 1900
  t.tm_mon  = MM - 1;             // 0-based
  t.tm_mday = dd;
  t.tm_hour = hh;
  t.tm_min  = mm;
  t.tm_sec  = ss;
  t.tm_isdst = -1;

  setRTCTimeStruct(t);
  logMessage("Network time set");
  return true;
}

// ---- Legacy wrappers to keep your other code working ----
bool sendATCommand(const char* command, const char* expectedResponse,
                   unsigned long timeout_ms, int retries, bool test) {
  for (int attempt = 0; attempt < (retries < 1 ? 1 : retries); ++attempt) {
    flushUart();
    Serial1.println(command);

    if (test) {
      if (readUntil(expectedResponse, timeout_ms)) return true;
    } else {
      bool matchedA = false; // 
      if (readUntilOneOf(expectedResponse, "OK", timeout_ms, &matchedA)) return true;
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
  logMessage("sendATCommand failed");
  return false;
}


bool getATResponse(const char* expectedResponse) {
  // Wait a short while to collect any trailing response
  unsigned long t0 = millis();
  size_t n = 0;
  responseBuffer[0] = '\0';

  while ((millis() - t0) < 200) {
    while (Serial1.available()) {
      char c = Serial1.read();
      if (n < sizeof(responseBuffer) - 1) responseBuffer[n++] = c;
      responseBuffer[n] = '\0';
    }
    vTaskDelay(1);
  }
  return (strstr(responseBuffer, expectedResponse) != nullptr);
}

// ---- RTC wrappers (match your previous signatures) ----
String getRTCTime()   { return rtc.getTime(); }
int    getRTCHour()   { return rtc.getHour(true); }
void   setRTCTimeStruct(struct tm timeinfo) { rtc.setTimeStruct(timeinfo); }
unsigned long getEpoch() { return rtc.getEpoch(); }
