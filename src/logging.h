#ifndef LOGGING_H
#define LOGGING_H

// --------- Tuning (override via build flags if desired) ---------

// Max size of /log0.txt before rotation (bytes)
#ifndef MAX_LOG_FILE_SIZE
#define MAX_LOG_FILE_SIZE 1000000 // ~1 MB   !!!!!!!!!!!!!! change for production THIS IS FOR TESTING ONLY !!!!!!!!!!!!!!
#endif

// Number of rotated files kept: /log0.txt ... /log{MAX_LOG_FILES-1}.txt
#ifndef MAX_LOG_FILES
#define MAX_LOG_FILES 6
#endif

// Compile-time hard override: when 1, SD is never touched; log to Serial only.
#ifndef LOG_TO_SERIAL_ONLY
#define LOG_TO_SERIAL_ONLY 0
#endif

// Queue capacity (number of pending lines)
#ifndef LOG_QUEUE_LEN
#define LOG_QUEUE_LEN 64
#endif

// Max length of a single log line payload (before timestamp is added)
#ifndef LOG_LINE_MAX
#define LOG_LINE_MAX 192
#endif

// --------- API ---------

bool sdInitialized();                    // whether SD is currently mounted (best-effort)
void initLogging();                      // start async log writer task

// Non-blocking logging (enqueues). If queue is full or SD is down, prints to Serial.
void logMessage(const char* message);

// printf-style convenience (formats then calls logMessage).
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf,1,2)))
#endif
void logf(const char* fmt, ...);

// Clean shutdown (drain briefly; flush/close)
void handleShutdown();
void handleRestart();

// Runtime switch: force Serial-only (e.g., after repeated SD failures).
void setLogToSerialOnly(bool on);

// Legacy APIs kept for compatibility (used internally by writer; safe to ignore)
bool openLogFile();
void rotateLogs();

#endif // LOGGING_H
