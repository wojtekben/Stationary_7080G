#include <Arduino.h>
#include "wind_data_collection.h"
#include "shared_data_Wi-Fi.h"
#include "logging.h"
#include "rtc_shared.h"
extern QueueHandle_t windDataQueue; // created in main.cpp  input queue with measurements
extern QueueHandle_t xQueueSendData; // created in main.cpp  output queue for averaged data

void calculateAverages(float speed, float angle, float& avgSpeed, float& avgDirection,
                       float& minWindSpeed, float& maxWindSpeed,
                       float& sinSum, float& cosSum, float& speedSum, int& avgIndex) {
    avgIndex++;
    maxWindSpeed = max(maxWindSpeed, speed);
    minWindSpeed = min(minWindSpeed, speed);

    speedSum += speed;
    avgSpeed = speedSum / avgIndex;

    if (!isnan(angle)) {
        float radian = radians(angle);
        sinSum += sin(radian) * speed;
        cosSum += cos(radian) * speed;
    }

    if (cosSum != 0 || sinSum != 0) {
        avgDirection = atan2(sinSum, cosSum) * 180 / PI;
        if (avgDirection < 0) avgDirection += 360;
    } else {
        avgDirection = -1.0f;  // no valid direction samples
    }
}


void windDataCollection(void* pvParameters) {
    uint32_t lastWindow = millis();
    float minWindSpeed = FLT_MAX;
    float maxWindSpeed = FLT_MIN;
    float avgSpeed = 0.0, avgDirection = 0.0;
    float sinSum = 0, cosSum = 0, speedSum = 0;
    int bufferIndex = 0;
    WindMeasurement m;
    for (;;) {
        if (xQueueReceive(windDataQueue, &m, portMAX_DELAY) == pdTRUE) {
            calculateAverages(m.speed, m.direction,
                              avgSpeed, avgDirection,
                              minWindSpeed, maxWindSpeed,
                              sinSum, cosSum, speedSum,
                              bufferIndex);

            if (millis() - lastWindow >= 5000) {
                WindDataPacket packet;
                lastWindow = millis();
                packet.timestamp     = rtc.getEpoch();   

                packet.windSpeed     = (avgSpeed >= 0.5f) ? avgSpeed : 0.0f;
                packet.windDirection = (avgSpeed >= 0.5f) ? avgDirection : -1.0f;
                packet.minSpeed      = (avgSpeed >= 0.5f) ? minWindSpeed : 0.0f;
                packet.maxSpeed      = (avgSpeed >= 0.5f) ? maxWindSpeed : 0.0f;

                printf("📦 avg: %.2f, dir: %.2f, min: %.2f, max: %.2f, timeStamp: %s\n",
                       packet.windSpeed, packet.windDirection, packet.minSpeed, packet.maxSpeed, rtc.getTime());

                xQueueOverwrite(xQueueSendData, &packet);

                // Reset for next window
                minWindSpeed = FLT_MAX;
                maxWindSpeed = FLT_MIN;
                avgSpeed = avgDirection = speedSum = sinSum = cosSum = 0;
                bufferIndex = 0;
            }
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

// --- Reset button handler task ---
constexpr int RESET_BTN_PIN   = 33;     // ← change if needed
constexpr uint32_t LONG_PRESS_MS = 5000; // 5 seconds
constexpr uint32_t BOOT_IGNORE_MS = 3000; // ignore presses first 3s after boot (prevents boot loops)


// For now reset button is not used and tested!!!!
void resetButtonTask(void*) {  
  pinMode(RESET_BTN_PIN, INPUT_PULLUP);

  const uint32_t debounceMs = 30;
  bool prevStable = true;              // idle (not pressed)
  bool armed = true;
  uint32_t stableSince = millis();
  uint32_t pressStart = 0;

  // Give the system a moment at boot to avoid loops
  vTaskDelay(pdMS_TO_TICKS(BOOT_IGNORE_MS));

  for (;;) {
    bool rawPressed = (digitalRead(RESET_BTN_PIN) == LOW);
    static bool lastSample = true;

    // simple debounce: change must persist for debounceMs
    if (rawPressed != lastSample) {
      lastSample = rawPressed;
      stableSince = millis();
    }
    bool stable = (millis() - stableSince) >= debounceMs ? rawPressed : prevStable;

    if (stable != prevStable) {
      prevStable = stable;
      if (stable) {                    // became pressed
        pressStart = millis();
      } else {                         // released
        armed = true;                  // re-arm after release
      }
    }

    if (stable && armed && (millis() - pressStart) >= LONG_PRESS_MS) {
      logMessage("Reset button long-press detected. Rebooting...");
      vTaskDelay(pdMS_TO_TICKS(50));
      esp_restart();
    }

    vTaskDelay(pdMS_TO_TICKS(20));     // 50 Hz sampling
  }
}
