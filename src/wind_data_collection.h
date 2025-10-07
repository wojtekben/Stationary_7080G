#pragma once

void calculateAverages(float speed, float angle, float& avgSpeed, float& avgDirection,
                       float& minWindSpeed, float& maxWindSpeed,
                       float& sinSum, float& cosSum, float& speedSum, int& avgIndex); 
void windDataCollection(void* pvParameters); 

void resetButtonTask(void* pvParameters);