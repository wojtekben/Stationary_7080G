#include <Arduino.h>
//constexpr int RESET_PIN = D3;
// Function prototypes
//MODEM RELATED:`
void modemReset(); //ok
bool modemInit(); //ok
void modemStartupProcedure(); //ok
void modemInitProcedure();
bool isConnectionOpen(); 
bool sendUDP(const uint8_t* data, size_t len); //
//void sendATCommandNoCheck(const char* command);
bool sendATCommand(const char* command, const char*expectedResponse, unsigned long timeout, int retries, bool test); //ok
bool getATResponse(const char* expectedResponse);  //ok
bool extractTimestamp(char inputBuffer[256], char outputBuffer[100], size_t outputBufferSize);  //ok
bool setTime(); //ok
bool testAT(); //ok
String getRTCTime();//ok
int getRTCHour(); //
void setRTCTimeStruct(struct tm timeinfo); //ok
unsigned long getEpoch();  //ok
bool extractTimestamp(char inputBuffer[256], char outputBuffer[100], size_t outputBufferSize);
bool setTime();