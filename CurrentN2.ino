//========================== ARDUINO LIBRARIES (ESP32 Compatible Libraries) ============================//
// Below are the dependencies necessary to run the program. Some of the libraries may not be            //
// pre-downloaded or available in the IDE. Can be downloaded and installed in the library manager.      //
//======================================================================================================//
// #include <AHTxx.h>                                                             // RH sensor library (By: enjoyneering) - For reading Aosong ASAIR AHT1X/AHT2X RH and temperature sensor
#include <Preferences.h>        // NVS library          (By: Volodymyr) - For storing N2 Box settings in non-volatile storage (NVS)
#include <HTTPClient.h>         // Http client library   (By:espressif) - For data transmission from ESP32 to webserver
#include <LiquidCrystal_I2C.h>  // LCD library           (By: Adafruit) -
#include <RTClib.h>             // RTC module library    (By: Adafruit) - For configuring & collecting RTC module date & time
#include <WiFi.h>               // Pre-installed library  (By: Arduino) - For establishing connection with access point and static IP address configuration
#include <SD.h>                 // Pre-installed library  (By: Arduino) - SD card module library for local data logging
#include <Wire.h>               // Pre-installed library  (By: Arduino) - For I2C pins configuration of ESP32
#include <SPI.h>                // Pre-installed library  (By: Arduino) - For SPI pins initialization and configuration of ESP32
#include "time.h"               // Pre-installed library  (By: Arduino) - RTC date & time syncing dependencies
#include "Calibration.h"        // Location of pre-collected RH data
#include "Credentials.h"        // Location of N2 ID, WiFi SSID and Password.
#include "ClosedCube_HDC1080.h"

//========================== GLOBAL OBJECTS ===============================//
Preferences preferences;
RTC_DS1307 rtc;
ClosedCube_HDC1080 hdc1080;

TaskHandle_t backgroundHandle, readHandle, telemetriesHandle, WiFiHandle;
QueueHandle_t dataQueue;

//========================== LCD CONFIG ===================================//
#define I2C_ADDR 0x27
#define LCD_COLUMNS 20
#define LCD_LINES 4
LiquidCrystal_I2C lcd(I2C_ADDR, LCD_COLUMNS, LCD_LINES);

//========================== WIFI CONFIG ==================================//
const char* ssid = "AN5506-04-FA_01ca8";
const char* password = "Lu!se*03";

IPAddress local_IP(192, 168, 228, 168);
IPAddress gateway(192, 168, 228, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(192, 168, 7, 41);
IPAddress secondaryDNS(192, 168, 7, 66);

const char* webserver = "http://192.168.7.125:5050/log";

//========================== NTP CONFIG ===================================//
const char* ntpServer = "192.168.7.66";
const long gmtOffset_sec = 28800;
const int daylightOffset_sec = 0;

//========================== PINS =========================================//
const short int
  sda = 4,
  scl = 22,
  button1 = 12,
  button2 = 13,
  button3 = 14,
  button4 = 27,
  buzz_pin = 25,
  solenoid_pin = 26;

const short int reedSwitchPins[] = { 35, 34, 32 };
const short int numReedSwitches = sizeof(reedSwitchPins) / sizeof(reedSwitchPins[0]);

const int wdt_en = 33;
const int wdt_in = 21;

//========================== SENSOR VARIABLES =============================//
float
  RH_data = 0.0,
  RH_avgdata = 0.0,
  temp_data = 0.0,
  temp_avgdata = 0.0;

const float
  RH_offset = 0,
  temp_offset = 4;

const short int
  avg_count = 3,
  sampling_rate = 5000;

//========================== SYSTEM VARIABLES =============================//
unsigned long
  lastPulseMillis = 0,
  pulse_interval = 800;

bool pulseState = LOW;
bool wifi_connected = false;
bool sd_available = true;

unsigned int
  min_spec = 30,
  max_spec = 50;

bool
  specs_state = 0,
  specs_status = 0,
  door_status = 0,
  lastDoorStatus = 0;

//========================== QUEUE ========================================//
#define QUEUE_LENGTH 20
#define PAYLOAD_SIZE 64

//========================== WIFI TASK ====================================//
void WiFiTask(void* pvParameters) {
  while (1) {
    connectToWiFi();
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

//========================== BACKGROUND TASK ==============================//
void backgroundTask(void* pvParameters) {
  while (1) {
    pulseExternalWDT();
    System_process();
    LCD_displayInterface();
    tryRemountSD();
    reboot();
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

//========================== READ TASK ====================================//
void readTask(void* pvParameters) {
  while (1) {
    Read_sensor();

    bool stateChanged = false;

    if ((RH_data > max_spec) != specs_state) {
      specs_state = !specs_state;
      stateChanged = true;
    }

    if (door_status != lastDoorStatus) {
      stateChanged = true;
    }

    if (stateChanged) {
      char payload[PAYLOAD_SIZE];
      snprintf(payload, PAYLOAD_SIZE, "%s,%s,%.2f,%.2f,%d,%d",
               Get_timestamp().c_str(),
               N2_Box_ID,
               RH_data,
               temp_data,
               specs_status,
               door_status);

      xQueueSend(dataQueue, payload, pdMS_TO_TICKS(500));
    }

    lastDoorStatus = door_status;
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

//========================== TELEMETRIES TASK ==============================//
void telemetriesTask(void* pvParameters) {
  while (1) {
    resendFailedData();

    char queuedData[PAYLOAD_SIZE];
    if (xQueueReceive(dataQueue, queuedData, pdMS_TO_TICKS(500)) == pdPASS) {
      if (!Post_data(String(queuedData))) {
        saveFailedData(String(queuedData));
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

//========================== WATCHDOG =====================================//
void pulseExternalWDT() {
  unsigned long now = millis();
  if (now - lastPulseMillis >= pulse_interval) {
    lastPulseMillis = now;
    pulseState = !pulseState;
    digitalWrite(wdt_in, pulseState);
  }
}

//========================== SENSOR READ ==================================//
void Read_sensor() {
  float rh_sum = 0;
  float temp_sum = 0;

  for (int i = 0; i < avg_count; i++) {
    rh_sum += hdc1080.readHumidity();
    temp_sum += hdc1080.readTemperature();
    delay(50);
  }

  RH_avgdata = rh_sum / avg_count;
  temp_avgdata = temp_sum / avg_count;

  RH_data = RH_avgdata + RH_offset;
  temp_data = temp_avgdata + temp_offset;
}

//========================== SETUP ========================================//
void setup() {

  pinMode(wdt_en, OUTPUT);
  pinMode(wdt_in, OUTPUT);
  digitalWrite(wdt_en, HIGH);
  digitalWrite(wdt_in, LOW);

  pinMode(buzz_pin, OUTPUT);
  pinMode(solenoid_pin, OUTPUT);

  for (int i = 0; i < numReedSwitches; i++) {
    pinMode(reedSwitchPins[i], INPUT_PULLDOWN);
  }

  Serial.begin(115200);

  preferences.begin("settings", false);
  loadSettings();

  Wire.begin(sda, scl);
  lcd.init();
  lcd.backlight();

  //=========== HDC1080 INIT ===========//
  hdc1080.begin(0x40);

  if (hdc1080.readManufacturerId() != 0x5449) {
    lcd.clear();
    lcd.print("HDC1080 ERROR");
    while (1);
  }

  Serial.println("HDC1080 OK");

  //=========== RTC ====================//
  if (!rtc.begin()) {
    while (1);
  }

  if (!rtc.isrunning()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  //=========== SD =====================//
  if (!SD.begin()) {
    sd_available = false;
  }

  dataQueue = xQueueCreate(QUEUE_LENGTH, PAYLOAD_SIZE);

  connectToWiFi();
  Sync_dateTime();
  Read_sensor();
  System_process();

  digitalWrite(wdt_en, LOW);

  xTaskCreatePinnedToCore(WiFiTask, "WiFiTask", 2048, NULL, 1, &WiFiHandle, 0);
  xTaskCreatePinnedToCore(backgroundTask, "backgroundTask", 4096, NULL, 2, &backgroundHandle, 1);
  xTaskCreatePinnedToCore(readTask, "readTask", 8192, NULL, 2, &readHandle, 1);
  xTaskCreatePinnedToCore(telemetriesTask, "telemetriesTask", 8192, NULL, 2, &telemetriesHandle, 1);
}

//========================== LOOP =========================================//
void loop() {
}
