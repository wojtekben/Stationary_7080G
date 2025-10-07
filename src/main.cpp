/**
    *  NewCat-M with solar power
 *
 */
#include <Arduino.h>
#include <FS.h>
#include <SD_MMC.h>
#define XPOWERS_CHIP_AXP2101
#include "XPowersLib.h"
#include "rtc_shared.h"
#include "utilities.h"
#include "logging.h"
#include "ble_client.h"
#include "wind_data_collection.h"
#include "helpers.h"
#include "shared_data_Wi-Fi.h"
#include "modem.h"
#include "esp_task_wdt.h"
#include "esp_system.h"

constexpr int WDT_TIMEOUT_S = 30;   // choose 10–30s depending on worst-case work
RTC_DATA_ATTR uint32_t bootCount = 0;
/* NOT NEEDED WHEN WIRELESS SENSOR IS USED */
//#include "TinyGPS++.h"
#include "shared_data_Wi-Fi.h"

// Configurable parameters
constexpr int WIND_AVERAGING_WINDOW = 100;
constexpr int WIND_BAUD_RATE = 4800;
constexpr int MODEM_BAUD_RATE = 115200;
constexpr int RESET_DELAY_MS = 2000;
constexpr float KNOTS_TO_MPS = 0.514444;


#define FLT_MAX 1000
#define FLT_MIN 0


// LTE-M configuration
constexpr int MAX_RETRIES = 5;
constexpr int MAX_GLOBAL_RETRIES = 20;
constexpr int PACKET_SIZE = 41;
char responseBuffer[256];

// Wind data metrics
float minWindSpeed = FLT_MAX;
float maxWindSpeed = FLT_MIN;
float avgSpeed, avgDirection;

const float localLatitude = 54.47479153368516;
const float localLongitude = 18.55820701540589;
const bool isMovable = false; // Set to false if the device is stationary

// ===== Tuning knobs =====
constexpr uint32_t QUEUE_WAIT_MS       = 500;      // wait for a new wind packet
constexpr uint32_t LOOP_IDLE_MS        = 50;       // idle slice when no packet
constexpr uint32_t LINK_WATCHDOG_MS    = 180000;   // 3 min without success → recover modem
constexpr uint32_t MAX_BACKOFF_MS      = 60000;    // link recovery backoff cap (60s)
constexpr uint32_t TIME_SYNC_PERIOD_S  = 24UL * 3600UL; // once per 24h
constexpr uint8_t  RETRY_TRIP          = 10;       // before modem recovery

#pragma pack(push,1)
struct WirePacket {
  char     magic[16];         // "hwGHPP19023duP4"
  int32_t  sensorID;          // 4
  uint32_t timestamp;         // 4
  float    windDirection;     // 4
  float    windSpeed;         // 4
  float    minSpeed;          // 4
  float    maxSpeed;          // 4
  uint8_t  timeUpdated;       // 1
  uint8_t  isMovable;         // 1
  float    latitude;          // 4
  float    longitude;         // 4
};
#pragma pack(pop)
static_assert(sizeof(WirePacket) == 50, "WirePacket must be 50 bytes");

// ===== Link supervision state =====
static uint32_t lastGoodSendMs   = 0;
static uint32_t backoffMs        = 1000;           // 1s, doubles up to MAX_BACKOFF_MS
static unsigned long lastTimeSyncEpoch = 0;        // RTC epoch of last good sync

// Optional: tiny log throttle
static uint32_t lastInfoLogMs = 0;
inline bool logEvery(uint32_t ms) {
  uint32_t now = millis();
  if (now - lastInfoLogMs >= ms) { lastInfoLogMs = now; return true; }
  return false;
}


// Data packet
char magicString[16] = "hwGHPP19023duP4";
int sensorID = 3;
unsigned long timestamp;

// Flags and counters
bool dataToSend = false;
int globalRetry =0;
bool timeUpdatedFromNetwork = false;
unsigned long lastWindDataMillis = 0;
unsigned long timeSetUpCounter; 
int i=0;    


XPowersPMU  PMU;
ESP32Time rtc(0);
/* NOT NEEDED WHEN WIRELESS SENSOR IS USED */
//TinyGPSPlus windSensor;
//TinyGPSCustom windDirection(windSensor, "IIMWV", 1);
//TinyGPSCustom windSpeed(windSensor, "IIMWV", 3);
//TinyGPSCustom windSpeedUnit(windSensor, "IIMWV", 4);

QueueHandle_t windDataQueue; 
QueueHandle_t xQueueSendData;



void setup(){

    Serial.begin(115200);

    //Start while waiting for Serial monitoring
    ///while (!Serial);

    delay(8000);

    //Serial.println();

    /*********************************
     *  step 1 : Initialize power chip,
     *  turn on modem and gps antenna power channel
    ***********************************/
    if (!PMU.begin(Wire, AXP2101_SLAVE_ADDRESS, I2C_SDA, I2C_SCL)) {
        //Serial.println("Failed to initialize power.....");
        while (1) {
            delay(5000);
        }
    }
    // If it is a power cycle, turn off the modem power. Then restart it
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED ) {
        PMU.disableDC3();
        // Wait a minute
        delay(200);
    }

    // Set the working voltage of the modem, please do not modify the parameters
    PMU.setDC3Voltage(3000); // SIM7080 Modem main power channel 2700~ 3400V
    PMU.enableDC3();

    // Modem GPS Power channel GPS not used for now!!!!!!!!!!!!!!!
    //PMU.setBLDO2Voltage(3300);
    //PMU.enableBLDO2(); // The antenna power must be turned on to use the GPS function

    // Set the working voltage of the sdcard, please do not modify the parameters
    PMU.setALDO3Voltage(3300);   // SD Card VDD 3300
    PMU.enableALDO3();

    // TS Pin detection must be disable, otherwise it cannot be charged
    PMU.disableTSPinMeasure();

    //Enable internal ADC detection
    PMU.enableBattDetection();
    PMU.enableVbusVoltageMeasure();
    PMU.enableBattVoltageMeasure();
    PMU.enableSystemVoltageMeasure();

    /*********************************
     * step 4 : Set PMU Charger params
    ***********************************/
    // Set the precharge charging current
    PMU.setPrechargeCurr(XPOWERS_AXP2101_PRECHARGE_100MA);
    // Set constant current charge current limit
    PMU.setChargerConstantCurr(XPOWERS_AXP2101_CHG_CUR_700MA);
    // Set stop charging termination current
    PMU.setChargerTerminationCurr(XPOWERS_AXP2101_CHG_ITERM_50MA);

    // Set charge cut-off voltage
    PMU.setChargeTargetVoltage(XPOWERS_AXP2101_CHG_VOL_4V2);

    PMU.setChargingLedMode(XPOWERS_CHG_LED_BLINK_1HZ);

    /*********************************
     *start sd card
    ***********************************/
   ///!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    initLogging();

    bootCount++;
    esp_reset_reason_t rr = esp_reset_reason();
    char msg[96];
    snprintf(msg, sizeof(msg),
            "Boot #%u, reset reason=%d (1=POWERON,3=SW,4=OWDT,5=DEEPSLEEP,12=TGWDT,13=RTCWDT)",
            bootCount, (int)rr);
    logMessage(msg);
    delay(1000);

    /***********************************
 * step 2 : start modem
 ***********************************/

    Serial.println("............................................................................Step 2");
    Serial.println("start to initialize T-SIM7080G modem now ");
//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    Serial1.setRxBufferSize(2048);   // avoids dropping URCs/responses
    Serial1.begin(115200, SERIAL_8N1, BOARD_MODEM_RXD_PIN, BOARD_MODEM_TXD_PIN);
    pinMode(BOARD_MODEM_PWR_PIN, OUTPUT);
    pinMode(BOARD_MODEM_DTR_PIN, OUTPUT);
    pinMode(BOARD_MODEM_RI_PIN, INPUT);
    delay(100);
    modemReset();
    modemStartupProcedure();
    globalRetry = 0;
    logMessage("Modem successfully restarted");
    //Serial.println("Enter a");
    //waitFor('a');
    modemInitProcedure();
    globalRetry = 0;
    Serial.println("Modem successfully initialized!");
    logMessage("Modem successfully initialized!"); 
    windDataQueue = xQueueCreate(1, sizeof(WindMeasurement));
    xQueueSendData = xQueueCreate(1, sizeof(WindDataPacket));
    esp_task_wdt_init(WDT_TIMEOUT_S, true); // true = panic+reboot on timeout
    esp_task_wdt_add(NULL);    
    CalypsoBLE::start(); // Start BLE as its own task
    xTaskCreatePinnedToCore(windDataCollection, "WindDataCollection", 8192, nullptr, 1, nullptr, 1);

}

void loop() {
  // 1) Try to get a packet (bounded wait so we still run housekeeping)
  WindDataPacket in{};
  if (xQueueReceive(xQueueSendData, &in, pdMS_TO_TICKS(QUEUE_WAIT_MS)) == pdTRUE) {

    // 2) Sanity the incoming floats (avoid NaNs propagating)
    if (!isfinite(in.windDirection)) in.windDirection = 0.f;
    if (!isfinite(in.windSpeed))     in.windSpeed     = 0.f;
    if (!isfinite(in.minSpeed))      in.minSpeed      = 0.f;
    if (!isfinite(in.maxSpeed))      in.maxSpeed      = in.windSpeed;

    // 3) Build the on-wire packet (same layout/endianness as before)
    WirePacket pkt{};
    memcpy(pkt.magic, magicString, sizeof(pkt.magic));
    pkt.sensorID      = sensorID;
    pkt.timestamp     = in.timestamp;
    pkt.windDirection = in.windDirection;
    pkt.windSpeed     = in.windSpeed;
    pkt.minSpeed      = in.minSpeed;
    pkt.maxSpeed      = in.maxSpeed;
    pkt.timeUpdated   = timeUpdatedFromNetwork ? 1 : 0;
    pkt.isMovable     = isMovable ? 1 : 0;
    pkt.latitude      = localLatitude;
    pkt.longitude     = localLongitude;

    // 4) Send
    if (sendUDP(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt))) {
      // Success
      lastGoodSendMs = millis();
      globalRetry = 0;
      backoffMs = 1000; // reset backoff

      //if (logEvery(3000)) { // log at most every 3s to keep SD happy
      //  char bufferLog[96];
      //  snprintf(bufferLog, sizeof(bufferLog),
      //           "Wind: %.1f m/s dir: %.1fdeg (min/max: %.1f/%.1f)",
      //           in.windSpeed, in.windDirection, in.minSpeed, in.maxSpeed);
        //logMessage(bufferLog);
      //}

      // Count towards daily time sync only on success
      // (using RTC epoch is more deterministic than a counter)
      if (lastTimeSyncEpoch == 0) lastTimeSyncEpoch = getEpoch();

    } else {
      // Failure
      globalRetry++;
      if (logEvery(2000)) logMessage("Failed to send packet.");
      // Small adaptive pause to avoid hammering the modem/network on repeated failures
      vTaskDelay(pdMS_TO_TICKS(backoffMs));
      if (backoffMs < MAX_BACKOFF_MS) backoffMs <<= 1; // exponential up to cap
    }
  } else {
    // No new data—short idle so other tasks run nicely
    vTaskDelay(pdMS_TO_TICKS(LOOP_IDLE_MS));
  }

  // 5) Daily time sync after 03:00, no more than once per 24h
  {
    unsigned long nowEpoch = getEpoch();
    if (nowEpoch > 0 && lastTimeSyncEpoch > 0 &&
        (nowEpoch - lastTimeSyncEpoch) >= TIME_SYNC_PERIOD_S &&
        getRTCHour() >= 3) {
      bool ok = setTime();
      timeUpdatedFromNetwork = ok;
      lastTimeSyncEpoch = nowEpoch; // try again next day even if it failed
      logMessage(ok ? "Time sync OK" : "Time sync failed");
    }
  }

  // 6) Link watchdog: if we haven't had a successful send for too long, recover modem
  if (lastGoodSendMs != 0 && (millis() - lastGoodSendMs) > LINK_WATCHDOG_MS) {
    logMessage("Link watchdog: no successful sends → recovering modem");
    // escalate using your existing ladder
    modemReset();
    modemStartupProcedure();
    modemInitProcedure();
    lastGoodSendMs = millis();    // give window again; if still failing, it will trigger again
    globalRetry = 0;
    backoffMs = 1000;
  }

  // 7) Escalate on too many immediate send failures (keeps your previous behavior)
  if (globalRetry > RETRY_TRIP) {
    logMessage("Too many send failures → full modem reinit");
    modemReset();
    modemStartupProcedure();
    modemInitProcedure();
    globalRetry = 0;
    backoffMs = 1000;
  }

  // 8) Feed the loop task WDT only after doing useful work
  esp_task_wdt_reset();
}