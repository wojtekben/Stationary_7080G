#include "ble_client.h"
#include <NimBLEDevice.h>
#include "rtc_shared.h"
#include "shared_data_Wi-Fi.h"
#include "esp_task_wdt.h"                 // ← add this
#include "logging.h"

extern QueueHandle_t windDataQueue;

namespace CalypsoBLE {

static const char* TARGET_MAC = "db:91:8a:05:a3:97"; // cebuilt sensor
//static const char* TARGET_MAC = "cd:cb:05:d7:7f:c1"; // wired sensor
static const uint32_t scanTimeMs = 10000;
static const NimBLEAdvertisedDevice* advDevice = nullptr;
static bool doConnect = false;

// Track forward progress so we know the task is healthy.
static volatile uint32_t lastBleProgressMs = 0;   // updated on scans/connects/notifies

// --- Notification handler ---
void notifyCB(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) {
    if (len < 10) return;

    uint16_t windSpeedRaw = data[0] | (data[1] << 8);
    float windSpeed = windSpeedRaw / 100.0f;
    uint16_t directionRaw = data[2] | (data[3] << 8);
    float direction = static_cast<float>(directionRaw);
    uint8_t batteryPercent = data[4] * 10;

    WindMeasurement m;
    m.direction = direction;
    m.speed = windSpeed;
    m.last_update = millis();
    m.validData = true;
    xQueueOverwrite(windDataQueue, &m);

    lastBleProgressMs = millis();         // ← mark progress (don’t WDT-reset here)
    Serial.printf("%s: Wind: %.2f m/s, Dir: %.1fdeg, Battery: %u%%\n",
                  rtc.getTime(), m.speed, m.direction, static_cast<unsigned>(batteryPercent));
}

// --- Client callbacks ---
class ClientCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient* client) override {
        lastBleProgressMs = millis();
        Serial.println(" Connected to sensor.");
    }
    void onDisconnect(NimBLEClient* client, int reason) override {
        lastBleProgressMs = millis();
        Serial.printf("Disconnected (reason %d). Restarting scan.\n", reason);
        if (NimBLEDevice::getScan()->isScanning()) return;
        NimBLEDevice::getScan()->start(scanTimeMs, false, true);
    }
};
ClientCallbacks clientCallbacks;

// --- Scan callbacks ---
class ScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* dev) override {
        lastBleProgressMs = millis();
        std::string addr = dev->getAddress().toString();
        std::transform(addr.begin(), addr.end(), addr.begin(), ::tolower);
        Serial.printf("Found: %s\n", addr.c_str());
        if (addr == TARGET_MAC) {
            Serial.println(" Target sensor found. Stopping scan...");
            if (NimBLEDevice::getScan()->isScanning()) NimBLEDevice::getScan()->stop();
            advDevice = dev;
            doConnect = true;
        }
    }
    void onScanEnd(int reason) {
        lastBleProgressMs = millis();
        Serial.printf("Scan ended (reason %d), restarting...\n", reason);
        if (!NimBLEDevice::getScan()->isScanning())
            NimBLEDevice::getScan()->start(scanTimeMs, false, true);
    }
};
ScanCallbacks scanCallbacks;

// --- Connect and configure sensor ---
bool connectToSensor() {
    NimBLEClient* client = nullptr;

    if (NimBLEDevice::getCreatedClientCount()) {
        client = NimBLEDevice::getClientByPeerAddress(advDevice->getAddress());
        if (client) {
            if (!client->connect(advDevice, false)) {
                Serial.println("Reconnect failed");
                return false;
            }
            Serial.println("Reconnected to known client");
        } else {
            client = NimBLEDevice::getDisconnectedClient();
        }
    }

    if (!client) {
        client = NimBLEDevice::createClient();
        client->setClientCallbacks(&clientCallbacks);
        client->setConnectionParams(12, 12, 0, 150);
        client->setConnectTimeout(5000);                  // 5s → safe vs WDT 15–20s
        if (!client->connect(advDevice)) {
            Serial.println("Initial connect failed.");
            return false;
        }
    }

    if (!client->isConnected()) {
        bool result = client->connect(advDevice, false);
        Serial.printf("Second connect() attempt returned: %s\n", result ? "true" : "false");
        if (!result) return false;
    }

    lastBleProgressMs = millis();

    NimBLERemoteService* svc = client->getService("180D");
    if (!svc) { Serial.println("Service 180D not found."); return false; }

    auto writeByte = [&](const char* uuid, uint8_t value) {
        NimBLERemoteCharacteristic* ch = svc->getCharacteristic(uuid);
        if (ch && ch->canWrite()) {
            ch->writeValue(&value, 1, true);             // response; bounded
            lastBleProgressMs = millis();
            Serial.printf("Wrote 0x%02X to %s\n", value, uuid);
        }
    };

    writeByte("a002", 0x01); // 1Hz rate
    //writeByte("a003", 0x00); // disable other sensors

    NimBLERemoteCharacteristic* ch = svc->getCharacteristic("2A39");
    if (ch && ch->canNotify()) {
        if (!ch->subscribe(true, notifyCB)) {
            Serial.println("Failed to subscribe to notifications");
            return false;
        }
        lastBleProgressMs = millis();
        Serial.println("Subscribed to wind data notifications");
    }

    return true;
}

// --- BLE task ---
void bleTask(void*) {
  // Register this task with the Task WDT.
  // Make sure you called esp_task_wdt_init(WDT_TIMEOUT_S, true) in setup().
  esp_task_wdt_add(NULL);

  NimBLEDevice::init("Calypso-Client");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCallbacks);
  scan->setDuplicateFilter(true);   // drop duplicate adverts within a scan window
  scan->setInterval(160); // in units of 0.625 ms
  scan->setWindow(80);
  scan->setActiveScan(false);   // passive scan keeps CPU lighter
  scan->setMaxResults(0);
  scan->start(scanTimeMs, false, true); // async scan
  lastBleProgressMs = millis();
  Serial.println("Scanning for sensor...");
  logMessage("Scanning for sensor...");

  // If no scan/connect/notify progress for this long, nudge scanning.
  const uint32_t BLE_STALL_MS   = 60000;  // 60 s
  const uint32_t LOOP_SLICE_MS  = 500;    // loop cadence (feeds WDT, checks flags)
  static uint32_t bleFailStreak = 0;

  for (;;) {
    // Connection arm from scan callback
    if (doConnect) {
      doConnect = false;

      // connectToSensor() must have bounded waits (you set 5s connect timeout).
      // Do not feed the WDT inside connectToSensor() – if it wedges, we *want* a reset.
      if (connectToSensor()) {
        Serial.println(" Successfully connected and configured sensor!");
        logMessage("Successfully connected and configured sensor!");
        bleFailStreak = 0;
      } else {
        if (++bleFailStreak % 5 == 0) {               // every 5 failed attempts
                vTaskDelay(pdMS_TO_TICKS(5000));            // pause 5s
                logMessage("BLE repeated failures, restarting NimBLE...");
                Serial.println("BLE repeated failures, restarting NimBLE...");
        }
        Serial.println(" Connection/config failed. Resuming scan.");
        logMessage("BLE repeated failures, restarting NimBLE...");
        if (!NimBLEDevice::getScan()->isScanning()) {
          NimBLEDevice::getScan()->start(scanTimeMs, false, true);
        }
      }
      lastBleProgressMs = millis();
    }

    // Soft self-recovery if BLE is “idle” too long (does not reboot the MCU)
    if ((millis() - lastBleProgressMs) > BLE_STALL_MS) {
      Serial.println("BLE stall detected → restarting scan.");
      logMessage("BLE stall detected → restarting scan.");
      NimBLEDevice::getScan()->stop();
      NimBLEDevice::getScan()->start(scanTimeMs, false, true);
      lastBleProgressMs = millis();
    }

    // Feed the WDT once per healthy iteration (after doing work).
    esp_task_wdt_reset();

    vTaskDelay(pdMS_TO_TICKS(LOOP_SLICE_MS));
  }

}


// --- Start BLE task ---
void start() {
    xTaskCreatePinnedToCore(bleTask, "BLETask", 8192, nullptr, 1, nullptr, 1);
}

} // namespace CalypsoBLE
