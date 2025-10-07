#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include "freertos/queue.h"
#include <freertos/semphr.h>


#define PIN_POWER_ON                 15
#define PIN_BAT_VOLT                 4
#define PIN_LCD_BL                   38
#define TIMEZONE 2   // Should be smarter, but for now it's hardcoded
#define MS_TO_KNOT 1.943844492
#define FLT_MAX 1000
#define FLT_MIN 0
// conter for "no new data" in wind data collection task


struct LonLat {
    float lon, lat;
    bool fixed;
};



extern QueueHandle_t windDataQueue;          // created in main.cpp
extern QueueHandle_t xQueueSendData;         // created in main.cpp


struct WindMeasurement {
    float speed = 0;
    float direction=0;
    uint32_t last_update = 0;
    bool validData = false;
};

typedef struct {
    uint32_t timestamp;
    float windSpeed;
    float windDirection;
    float minSpeed;
    float maxSpeed;
} WindDataPacket;



//extern WindData wind_data;







