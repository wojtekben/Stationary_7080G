#include "logging.h"
#include <SD_MMC.h>
#include "rtc_shared.h"          // rtc.getEpoch()
#include "utilities.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <freertos/queue.h>

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// --------- Flush & remount policy ---------
#ifndef LOG_FLUSH_EVERY_LINES
#define LOG_FLUSH_EVERY_LINES 8
#endif
#ifndef LOG_FLUSH_EVERY_MS
#define LOG_FLUSH_EVERY_MS 1000
#endif
#ifndef LOG_REMOUNT_BACKOFF_MS
#define LOG_REMOUNT_BACKOFF_MS 10000
#endif

// --------- State ---------
static File                 logFile;
static char                 logFileName[] = "/log0.txt";
static bool                 sdCardInitialized = false;
static bool                 logRotOK = false;

static SemaphoreHandle_t    s_logMutex = nullptr;    // guards file/rotate
static QueueHandle_t        s_logQ     = nullptr;    // producers -> writer
static TaskHandle_t         s_logTask  = nullptr;

static size_t               s_curFileSize = 0;       // tracked size of /log0.txt
static uint32_t             s_linesSinceFlush = 0;
static uint32_t             s_lastFlushMs = 0;
static uint32_t             s_lastMountAttemptMs = 0;
static bool                 s_rotationInProgress = false;

// Runtime fallback: when true, logger prints to Serial only (no SD ops)
static volatile bool        s_serialOnly = (LOG_TO_SERIAL_ONLY != 0);

// Each enqueued line (payload only; timestamp added in writer)
struct LogLine {
  char text[LOG_LINE_MAX];
};

// --------- Helpers ---------
static void tsNow(char out[24]) {
  out[0] = 0;
  time_t epoch = rtc.getEpoch();
  if (epoch > 0) {
    struct tm t; localtime_r(&epoch, &t);
    strftime(out, 24, "%Y-%m-%d %H:%M:%S", &t);
  } else {
    snprintf(out, 24, "Uptime %10lu", (unsigned long)millis());
  }
}

static bool openLogFileUnlocked() {
  if (!sdCardInitialized) return false;
  if (logFile) logFile.close();
  // Append mode (create if missing)
  logFile = SD_MMC.open(logFileName, FILE_APPEND);
  if (!logFile) { sdCardInitialized = false; return false; }
  s_curFileSize = logFile.size();  // initialize tracked size
  s_linesSinceFlush = 0;
  s_lastFlushMs = millis();
  return true;
}

bool openLogFile() {  // legacy API (mutex-guarded)
  if (!s_logMutex) return false;
  xSemaphoreTake(s_logMutex, portMAX_DELAY);
  bool ok = openLogFileUnlocked();
  xSemaphoreGive(s_logMutex);
  return ok;
}

static void safeFlushUnlocked() {
  uint32_t now = millis();
  if (s_linesSinceFlush >= LOG_FLUSH_EVERY_LINES ||
      (now - s_lastFlushMs) >= LOG_FLUSH_EVERY_MS) {
    logFile.flush();
    s_linesSinceFlush = 0;
    s_lastFlushMs = now;
  }
}

bool sdInitialized() { return sdCardInitialized; }

static bool mountSDIfNeeded(bool forceNow = false) {
  if (s_serialOnly) return false;
  uint32_t now = millis();
  if (sdCardInitialized) return true;
  if (!forceNow && (now - s_lastMountAttemptMs) < LOG_REMOUNT_BACKOFF_MS) return false;

  s_lastMountAttemptMs = now;

  // Your board uses 1-bit mode pins (must be defined in your project)
  SD_MMC.setPins(SDMMC_CLK, SDMMC_CMD, SDMMC_DATA);

  if (!SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_PROBING)) {
    Serial.println("SD: mount failed");
    sdCardInitialized = false;
    return false;
  }
  sdCardInitialized = true;
  Serial.println("SD: mounted");
  return true;
}

// Rotate chain (mutex must be held by caller; writer task only)
static bool rotateLogsUnlockedSafe() {
  // Close current
  if (logFile) logFile.close();

  // Shift: /log{n-1}.txt -> /log{n}.txt (delete dest first)
  for (int i = MAX_LOG_FILES - 1; i >= 1; --i) {
    char dst[20], src[20];
    snprintf(dst, sizeof(dst), "/log%d.txt", i);
    snprintf(src, sizeof(src), "/log%d.txt", i - 1);

    if (SD_MMC.exists(dst)) SD_MMC.remove(dst);
    if (SD_MMC.exists(src)) {
      if (!SD_MMC.rename(src, dst)) {
        Serial.printf("SD: rename %s -> %s failed\n", src, dst);
        sdCardInitialized = false;   // mark broken; writer will fallback
        return false;
      }
    }
  }

  // Fresh /log0.txt
  logFile = SD_MMC.open("/log0.txt", FILE_WRITE); // truncate/create
  if (!logFile) {
    sdCardInitialized = false;
    return false;
  }

  s_curFileSize = 0;
  s_linesSinceFlush = 0;
  s_lastFlushMs = millis();
  logRotOK = true;
  return true;
}

void rotateLogs() { // legacy (mutex-guarded)
  if (!s_logMutex) return;
  xSemaphoreTake(s_logMutex, portMAX_DELAY);
  (void)rotateLogsUnlockedSafe();
  xSemaphoreGive(s_logMutex);
}

// --------- Writer task (the ONLY code that touches SD/FS) ---------
static void logWriterTask(void*) {
  // Small delay so the rest of the system can come up first
  static uint16_t mountRetries = 0;
  vTaskDelay(pdMS_TO_TICKS(2000));

    // Let the rest of the system boot first
  vTaskDelay(pdMS_TO_TICKS(2000));

  uint32_t nextTryMs      = 0;
  uint8_t  failStreak     = 0;
  uint32_t backoffMs      = 2000;  // 2s → 4s → 8s … up to 60s
  const    uint8_t MAX_FAILS = 5;
  const    uint32_t MAX_BACKOFF_MS = 60000;

  for (;;) {
    // Mount/open only when:
    //  - we're not in Serial-only mode
    //  - SD isn't mounted
    //  - backoff window has elapsed
    if (!s_serialOnly && !sdCardInitialized && (millis() >= nextTryMs)) {

      // IMPORTANT: do NOT pass 'true' here; honor the helper’s internal backoff
      bool mounted = mountSDIfNeeded(false);

      if (mounted) {
        // Try to open (append) /log0.txt
        if (openLogFileUnlocked()) {
          // success: reset streak + backoff
          failStreak = 0;
          backoffMs  = 2000;
        } else {
          // open failed after a mount
          sdCardInitialized = false;
          failStreak++;
          Serial.println("SD: open failed → will retry later");
        }
      } else {
        // mount failed
        failStreak++;
        // (mountSDIfNeeded already prints "SD: mount failed" once per attempt)
      }

      if (failStreak >= MAX_FAILS) {
        Serial.println("SD: too many failures → switching to Serial-only");
        s_serialOnly = true;               // permanently stop touching SD
      } else {
        // schedule next attempt with backoff
        nextTryMs = millis() + backoffMs;
        if (backoffMs < MAX_BACKOFF_MS) backoffMs <<= 1;
      }
    }
    // Drain queue (burst)
    LogLine line;
    while (xQueueReceive(s_logQ, &line, 0) == pdTRUE) {
      // Serial-only or SD unavailable: print to Serial with timestamp
      if (s_serialOnly || !sdCardInitialized || !logFile) {
        char ts[24]; tsNow(ts);
        Serial.print(ts); Serial.print(" - "); Serial.println(line.text);
        continue;
      }

      // Write under mutex (serialize against rotation)
      if (s_logMutex) xSemaphoreTake(s_logMutex, portMAX_DELAY);

      char ts[24]; tsNow(ts);
      char out[LOG_LINE_MAX + 48]; // timestamp + " - " + payload + NL
      int n = snprintf(out, sizeof(out), "%s - %s", ts, line.text);
      if (n < 0) n = 0;
      if (n >= (int)sizeof(out)) { out[sizeof(out)-2] = '\n'; out[sizeof(out)-1] = '\0'; }

      size_t wrote = logFile.println(out);
      if (wrote == 0) {
        // Write error: mark SD down and fallback
        sdCardInitialized = false;
        Serial.print("[LOG write fail] "); Serial.println(out);
        if (s_logMutex) xSemaphoreGive(s_logMutex);
        break; // exit burst; remount after backoff
      }

      s_curFileSize += wrote;     // track growth
      s_linesSinceFlush++;
      safeFlushUnlocked();

      // Rotate if threshold exceeded
      if (!s_rotationInProgress && s_curFileSize > MAX_LOG_FILE_SIZE) {
        s_rotationInProgress = true;

        bool ok = rotateLogsUnlockedSafe();
        if (!ok) {
          Serial.println("SD: rotation failed -> Serial-only");
          s_serialOnly = true;
          s_rotationInProgress = false;
          if (s_logMutex) xSemaphoreGive(s_logMutex);
          break;
        }

        // Open fresh /log0.txt
        if (!openLogFileUnlocked()) {
          Serial.println("SD: reopen after rotation failed -> Serial-only");
          sdCardInitialized = false;
          s_serialOnly = true;
          s_rotationInProgress = false;
          if (s_logMutex) xSemaphoreGive(s_logMutex);
          break;
        }

        s_rotationInProgress = false;
      }

      if (s_logMutex) xSemaphoreGive(s_logMutex);
    }

    // Sleep a bit; remount handled with backoff
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// --------- Public API ---------
void initLogging() {
  if (!s_logMutex) s_logMutex = xSemaphoreCreateMutex();
  if (!s_logQ)     s_logQ     = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogLine));

  // Start writer task (low prio; DO NOT register it with the WDT)
  if (!s_logTask) {
    xTaskCreatePinnedToCore(logWriterTask, "LogWriter", 4096, nullptr, 1, &s_logTask, 1);
  }
}

void setLogToSerialOnly(bool on) {
  s_serialOnly = on;
  if (on) {
    // close file to release SD resources quickly
    if (s_logMutex && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (logFile) logFile.close();
      sdCardInitialized = false;
      xSemaphoreGive(s_logMutex);
    }
  }
}

void logMessage(const char* message) {
  if (!message || !*message) return;

  // Try to enqueue quickly; if queue not ready or full, fallback to Serial
  LogLine l{};
  strncpy(l.text, message, sizeof(l.text) - 1);

  if (!s_logQ || xQueueSend(s_logQ, &l, 0) != pdTRUE) {
    char ts[24]; tsNow(ts);
    Serial.print(ts); Serial.print(" - "); Serial.println(l.text);
    return;
  }
}

void logf(const char* fmt, ...) {
  if (!fmt) return;
  char buf[LOG_LINE_MAX];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  buf[sizeof(buf)-1] = '\0';
  logMessage(buf);
}

void handleShutdown() {
  // Best effort: drain a little
  uint32_t t0 = millis();
  while (s_logQ && (uxQueueMessagesWaiting(s_logQ) > 0) && (millis() - t0 < 200)) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (s_logMutex && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (logFile) { logFile.flush(); logFile.close(); }
    xSemaphoreGive(s_logMutex);
  }
}
void handleRestart() { handleShutdown(); }
