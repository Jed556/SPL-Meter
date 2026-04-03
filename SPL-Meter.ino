/*
    SPL-Meter - A Sound Pressure Level Meter using the MS5611 Pressure Sensor and ESP Microcontroller

    Jerrald J. Guiriba
    https://github.com/Jed556/SPL-Meter
*/

#define ESP_DRD_USE_SPIFFS true

#include <Arduino.h>     // Arduino Core Library
#include <FS.h>          // File System Library
#include <SPIFFS.h>      // SPI Flash Syetem Library
#include <WiFiManager.h> // WiFiManager Library
#include <SD.h>          // Secure Digital Card Library
#include <ArduinoJson.h> // Arduino JSON library
#include <U8g2lib.h>     // Graphics Library
#include <math.h>        // Math Library

// Wifi Library
#if defined(ESP32) || defined(ARDUINO_RASPBERRY_PI_PICO_W) || defined(ARDUINO_GIGA) || defined(ARDUINO_OPTA)
#include <WiFi.h>
#elif defined(ESP8266)
#include <ESP8266WiFi.h>
#elif __has_include(<WiFiNINA.h>) || defined(ARDUINO_NANO_RP2040_CONNECT)
#include <WiFiNINA.h>
#elif __has_include(<WiFi101.h>)
#include <WiFi101.h>
#elif __has_include(<WiFiS3.h>) || defined(ARDUINO_UNOWIFIR4)
#include <WiFiS3.h>
#elif __has_include(<WiFiC3.h>) || defined(ARDUINO_PORTENTA_C33)
#include <WiFiC3.h>
#elif __has_include(<WiFi.h>)
#include <WiFi.h>
#endif

#if defined(ESP32)
#include <WebServer.h>
#include <esp_wifi.h>
#define DASHBOARD_SERVER_AVAILABLE 1
WebServer dashboardServer(80);
#elif defined(ESP8266)
#include <ESP8266WebServer.h>
#define DASHBOARD_SERVER_AVAILABLE 1
ESP8266WebServer dashboardServer(80);
#else
#define DASHBOARD_SERVER_AVAILABLE 0
#endif

#ifdef U8X8_HAVE_HW_SPI
#include <SPI.h>
#endif
#ifdef U8X8_HAVE_HW_I2C
#include <Wire.h>
#endif

// U8g2 Contructor List (Frame Buffer) | Use U8X8_PIN_NONE if the reset pin is not connected
// Complete list: https://github.com/olikraus/u8g2/wiki/u8g2setupcpp

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/U8X8_PIN_NONE);
// U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R2);  //This inverts Bitmap and text

// Define Variables for Noise Reading
float noiseLevel = 0;

// ***** Configuration ***** //

// Development mode
#define DEVELOPMENT_MODE false

// Button configuration
#define BUTTON_PIN 19
#define BUTTON_DEBOUNCE 10
#define BUTTON_TIMEOUT 300
#define POWER_ON_HOLD_MS 3000

// Status LED and persisted state configuration
#if defined(LED_BUILTIN)
#define STATUS_LED_PIN LED_BUILTIN
#define STATUS_LED_PRESENT 1
#else
// ESP32-WROOM-DA variant does not define LED_BUILTIN. Do not assume GPIO2,
// because this variant exposes antenna control pins (ANT1/ANT2) instead.
#define STATUS_LED_PIN -1
#define STATUS_LED_PRESENT 0
#endif
#define STATUS_LED_ACTIVE_LOW true
#define STATUS_LED_BOOT_ON_MS 3000
#define STATUS_LED_BLINK_MS 120
#define STATUS_LED_BLINK_COUNT 3
#define POWER_STATE_FILE "/power_state.json"
#define WIFI_STATUS_MESSAGE_MS 3000
#define WIFI_SETUP_TIMEOUT_MS 180000
#define WIFI_SETUP_PREP_DELAY_MS 250
#define WIFI_SETUP_FINALIZE_DELAY_MS 250
#define WIFI_AUTOCONNECT_CONNECT_TIMEOUT_MS 15000
#define WIFI_AUTOCONNECT_RETRY_MS 30000
#define DEFAULT_AP_SSID "SPL-Meter"
#define DEFAULT_AP_PASS "password"

// MS5611 pressure sensor configuration
#define MS5611_ADDR 0x77
#define CMD_RESET 0x1E
#define CMD_PROM_READ 0xA2
#define CMD_CONVERT_D1 0x44
#define CMD_ADC_READ 0x00

// SPL measurement constants
#define MIN_VALID_FREQUENCY 5
#define MAX_VALID_FREQUENCY 240
#define MEASUREMENT_WINDOW 250
#define HYSTERESIS_THRESHOLD 0.01
#define SAMPLE_INTERVAL 2000 // microseconds
#define P0 20e-6             // Reference pressure for SPL
#define FILTER_SIZE 7

// JSON configuration file
#define JSON_CONFIG_FILE "/config.json"

// OLED Configuration
#define OLED_RESET -1       // Reset pin
#define SCREEN_ADDRESS 0x3C // 0x3C or 0x3D
#define SCREEN_WIDTH 128    // OLED display width, in pixels
#define SCREEN_HEIGHT 64    // OLED display height, in pixels

// Menu items configuration
#define NUM_MENU_ITEMS 4          // number of items in the list
#define MAX_MENU_ITEM_NAME_LEN 20 // maximum characters for the item name

// Flag for saving data to json
bool shouldSaveConfig = true;

enum InputType
// Custom input types
{
  INT,
  FLOAT,
  DOUBLE,
  BOOL,
  STRING,
  ARRAY,
  JSON
};

struct wmInput
// Struct to hold custom WiFiManager inputs
{
  char *key;
  char *textValue;
  int intValue;
  char *text;
  InputType type;
  int max;
  WiFiManagerParameter *param;
};

wmInput wmInputs[] = {
    {"apSsid", DEFAULT_AP_SSID, 0, "Access Point SSID", STRING, 50, nullptr},
    {"apPass", DEFAULT_AP_PASS, 0, "Access Point Password", STRING, 50, nullptr},
};

// ***** Internal Variables ***** //

// Get wmInputs size
int wmInputsSize = sizeof(wmInputs) / sizeof(wmInput);

// Define Wifi Objects
WiFiManager wm;

// Noise Variabls
float noise;

// SPL sensor state
uint16_t calibrationCoefficients[8] = {0};
uint32_t rawPressure = 0;
double currentSPL = 0;
double peakSPL = 0;
double meanPressure = 0;
int currentFrequency = 0;
int peakFrequency = 0;
uint32_t peakResetCounter = 0;
double splReadings[FILTER_SIZE] = {0};
int splIndex = 0;
bool devicePoweredOn = true;
unsigned long powerButtonHoldStart = 0;
bool wifiInitialized = false;
bool wifiSetupActive = false;
bool wifiSetupFinalizePending = false;
bool wifiAutoConnectInProgress = false;
const char *wifiSetupMessage = nullptr;
unsigned long wifiSetupMessageUntil = 0;
unsigned long wifiSetupStartedAt = 0;
unsigned long wifiSetupFinalizeAt = 0;
unsigned long wifiAutoConnectStartedAt = 0;
unsigned long wifiAutoConnectRetryAfter = 0;
bool dashboardServerRunning = false;

enum ConfigPageState
{
  ConfigSetupIdle,
  ConfigConnecting,
  ConfigConnected,
  ConfigSetupRunning
};

ConfigPageState configPageState = ConfigSetupIdle;

// Define variables for click detection
byte buttonLast;
enum
{
  None,
  SingleClick,
  DoubleClick,
  TripleClick
};
unsigned long buttonClickLastMs = 0;
byte buttonClickCount = 0;

// Define Menu Options and Variables
int itemSelected = 0; // which item in the menu is selected

int itemSelPrevious; // previous item - used in the menu screen to draw the item before the selected one
int itemSelNext;     // next item - used in the menu screen to draw next item after the selected one

int currentPage = 0; // 0 = menu, 1 = sub-page
// Bitmaps
const unsigned char bitmap_logo[] PROGMEM = {0x04, 0x74, 0x67, 0x24, 0x16, 0x11, 0x54, 0x35, 0x33, 0x35, 0x45, 0x54, 0x62, 0x36, 0x23};

// 'item_sel_outline', 128x21px
const unsigned char bitmap_item_sel_outline[] PROGMEM = {0xF8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0xFC, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0xF8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x03};

void resetSensor();
void readCalibrationData();
void startConversion(uint8_t cmd);
uint32_t readRawData();
void calculateSPL();
void detectFrequency(double pressure);
double applyMedianFilter(double rawSPL);
void initializeWiFi();
void updateWmInputs(wmInput *wmInputs, int size);
void *getWmInputValue(wmInput *wmInputs, int size, const char *key, InputType type);
void connectCallback(int failed);
void resetButtonClickState(void);
void setStatusLed(bool on);
void blinkStatusLed(byte count);
void setWiFiSetupMessage(const char *message);
void cancelWiFiSetup(bool showMessage);
void finalizeWiFiSetup();
bool hasSavedWiFiCredentials();
void startBackgroundAutoConnect();
void stopWiFiForPowerSave();
void applyWiFiStartupMitigations();
void updateConfigPageState();
void enterConfigPage();
const char *getConfigApSsid();
const char *getConfigApPass();
void startDashboardServer();
void stopDashboardServer();
void updateDashboardServerState();
void recordPeakResetEvent();
void handleDashboardRoot();
void handleDashboardMetrics();
void handleDashboardResetPeaks();
void savePowerState();
bool loadPowerState();

// ***** Function Prototypes ***** //

void resetButtonClickState(void)
{
  buttonClickLastMs = 0;
  buttonClickCount = 0;
}

void recordPeakResetEvent()
{
  ++peakResetCounter;
}

int checkButton(void)
// Dedicated click event handler: returns single/double/triple click events.
{
  unsigned long now = millis();

  // Finalize pending clicks when no new click happens within timeout.
  if (buttonClickCount > 0 && (now - buttonClickLastMs) > BUTTON_TIMEOUT)
  {
    byte completedClicks = buttonClickCount;
    buttonClickCount = 0;

    if (completedClicks >= 3)
    {
      return TripleClick;
    }
    else if (completedClicks == 2)
    {
      return DoubleClick;
    }
    return SingleClick;
  }

  byte button = digitalRead(BUTTON_PIN);
  if (buttonLast != button)
  {
    delay(BUTTON_DEBOUNCE); // **** debounce
    byte debouncedButton = digitalRead(BUTTON_PIN);
    if (debouncedButton != button)
    {
      return None;
    }

    buttonLast = debouncedButton;

    if (debouncedButton == LOW)
    {
      if (buttonClickCount == 0 || (now - buttonClickLastMs) <= BUTTON_TIMEOUT)
      {
        buttonClickCount++;
      }
      else
      {
        buttonClickCount = 1;
      }

      buttonClickLastMs = now;

      // Triple click can be fired immediately on the third press.
      if (buttonClickCount >= 3)
      {
        buttonClickCount = 0;
        return TripleClick;
      }
    }
  }

  return None;
}

// 'icon_config', 16x16px
const unsigned char bitmap_icon_config[] PROGMEM = {0xc0, 0x03, 0x48, 0x12, 0x34, 0x2c, 0x02, 0x40, 0xc4, 0x23, 0x24, 0x24, 0x13, 0xc8, 0x11, 0x88, 0x11, 0x88, 0x13, 0xc8, 0x24, 0x24, 0xc4, 0x23, 0x02, 0x40, 0x34, 0x2c, 0x48, 0x12, 0xc0, 0x03};

// 'icon_measure', 16x16px
const unsigned char bitmap_icon_measure[] PROGMEM = {0xE0, 0x07, 0x18, 0x18, 0x84, 0x24, 0x0A, 0x40, 0x12, 0x50, 0x21, 0x80, 0xC1, 0x81, 0x45, 0xA2, 0x41, 0x82, 0x81, 0x81, 0x05, 0xA0, 0x02, 0x40, 0xD2, 0x4B, 0xC4, 0x23, 0x18, 0x18, 0xE0, 0x07};

// 'icon_reboot', 16x16px
const unsigned char bitmap_icon_reboot[] PROGMEM = {0x80, 0x00, 0x80, 0x00, 0x98, 0x0c, 0xa4, 0x12, 0x92, 0x24, 0x8a, 0x28, 0x85, 0x50, 0x05, 0x50, 0x05, 0x50, 0x05, 0x50, 0x05, 0x50, 0x05, 0x50, 0x05, 0x50, 0x0a, 0x28, 0x12, 0x24, 0xe4, 0x13, 0x18, 0x0c, 0xe0, 0x03};

// 'icon_fireworks', 16x16px
const unsigned char bitmap_icon_fireworks[] PROGMEM = {0x00, 0x00, 0x00, 0x10, 0x00, 0x29, 0x08, 0x10, 0x08, 0x00, 0x36, 0x00, 0x08, 0x08, 0x08, 0x08, 0x00, 0x00, 0x00, 0x63, 0x00, 0x00, 0x00, 0x08, 0x20, 0x08, 0x50, 0x00, 0x20, 0x00, 0x00, 0x00};

// Menu Item Icons
const unsigned char *bitmap_icons[NUM_MENU_ITEMS] = {
    bitmap_icon_config,
    bitmap_icon_measure,
    bitmap_icon_reboot,
    bitmap_icon_fireworks,
};

// Menu Item Names
char menu_items[NUM_MENU_ITEMS][MAX_MENU_ITEM_NAME_LEN] = {
    {"Config"},
    {"Measure"},
    {"Power"},
    {"Format"},
};

void page_intro()
{
  u8g2.setFontMode(1);
  u8g2.setBitmapMode(1);
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(38, 30, "SPL Meter");
  u8g2.drawFrame(34, 17, 61, 20);
  u8g2.setFont(u8g2_font_4x6_tr);
  u8g2.drawStr(45, 47, "by Jed556");
}

void setStatusLed(bool on)
{
#if STATUS_LED_PRESENT
  if (STATUS_LED_ACTIVE_LOW)
  {
    digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);
  }
  else
  {
    digitalWrite(STATUS_LED_PIN, on ? HIGH : LOW);
  }
#else
  (void)on;
#endif
}

void blinkStatusLed(byte count)
{
#if !STATUS_LED_PRESENT
  (void)count;
  return;
#endif

  for (byte i = 0; i < count; i++)
  {
    setStatusLed(true);
    delay(STATUS_LED_BLINK_MS);
    setStatusLed(false);
    if (i + 1 < count)
    {
      delay(STATUS_LED_BLINK_MS);
    }
  }
}

void setWiFiSetupMessage(const char *message)
{
  wifiSetupMessage = message;
  wifiSetupMessageUntil = millis() + WIFI_STATUS_MESSAGE_MS;
}

void cancelWiFiSetup(bool showMessage)
{
  wifiSetupFinalizePending = false;
  wifiSetupFinalizeAt = 0;
  wifiAutoConnectInProgress = false;
  wifiAutoConnectStartedAt = 0;
  wifiAutoConnectRetryAfter = 0;

  if (wifiSetupActive)
  {
    wm.stopConfigPortal();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    wifiSetupActive = false;
    wifiSetupStartedAt = 0;
    updateConfigPageState();
  }

  if (showMessage)
  {
    setWiFiSetupMessage("Setup canceled");
  }

  if (devicePoweredOn)
  {
    startBackgroundAutoConnect();
  }
}

void finalizeWiFiSetup()
{
  wm.stopConfigPortal();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  wifiAutoConnectInProgress = false;
  wifiAutoConnectStartedAt = 0;
  wifiAutoConnectRetryAfter = 0;
  wifiSetupFinalizePending = false;
  wifiSetupFinalizeAt = 0;
}

bool hasSavedWiFiCredentials()
{
#if defined(ESP32)
  wifi_config_t staConfig = {};
  if (esp_wifi_get_config(WIFI_IF_STA, &staConfig) == ESP_OK)
  {
    return staConfig.sta.ssid[0] != '\0';
  }
  return false;
#else
  return WiFi.SSID().length() > 0;
#endif
}

void startBackgroundAutoConnect()
{
  if (!devicePoweredOn || wifiSetupActive || wifiSetupFinalizePending || wifiAutoConnectInProgress)
  {
    return;
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    wifiAutoConnectInProgress = false;
    wifiAutoConnectStartedAt = 0;
    wifiAutoConnectRetryAfter = 0;
    return;
  }

  WiFi.mode(WIFI_STA);
  if (!hasSavedWiFiCredentials())
  {
    wifiAutoConnectInProgress = false;
    wifiAutoConnectStartedAt = 0;
    wifiAutoConnectRetryAfter = 0;
    return;
  }

  wifiInitialized = true;
#if defined(ESP32) || defined(ESP8266)
  WiFi.setAutoReconnect(true);
#endif
  WiFi.begin();

  wifiAutoConnectInProgress = true;
  wifiAutoConnectStartedAt = millis();
  wifiAutoConnectRetryAfter = 0;
}

void updateBackgroundAutoConnect()
{
  if (!devicePoweredOn || wifiSetupActive || wifiSetupFinalizePending)
  {
    wifiAutoConnectInProgress = false;
    wifiAutoConnectStartedAt = 0;
    return;
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    wifiAutoConnectInProgress = false;
    wifiAutoConnectStartedAt = 0;
    wifiAutoConnectRetryAfter = 0;
    return;
  }

  if (!hasSavedWiFiCredentials())
  {
    wifiAutoConnectInProgress = false;
    wifiAutoConnectStartedAt = 0;
    wifiAutoConnectRetryAfter = 0;
    return;
  }

  unsigned long now = millis();
  if (!wifiAutoConnectInProgress)
  {
    if (wifiAutoConnectRetryAfter == 0 || now >= wifiAutoConnectRetryAfter)
    {
      startBackgroundAutoConnect();
    }
    return;
  }

  if (wifiAutoConnectStartedAt != 0 && (now - wifiAutoConnectStartedAt) >= WIFI_AUTOCONNECT_CONNECT_TIMEOUT_MS)
  {
    WiFi.disconnect();
    wifiAutoConnectInProgress = false;
    wifiAutoConnectStartedAt = 0;
    wifiAutoConnectRetryAfter = now + WIFI_AUTOCONNECT_RETRY_MS;
  }
}

void stopWiFiForPowerSave()
{
  stopDashboardServer();
  wifiSetupFinalizePending = false;
  wifiSetupFinalizeAt = 0;
  wifiAutoConnectInProgress = false;
  wifiAutoConnectStartedAt = 0;
  wifiAutoConnectRetryAfter = 0;
  cancelWiFiSetup(false);

  WiFi.disconnect();
#if defined(ESP32) || defined(ESP8266)
  WiFi.mode(WIFI_OFF);
#endif

  wifiInitialized = false;
}

void applyWiFiStartupMitigations()
{
#if defined(ESP32)
  // Lowering TX power helps reduce brownout spikes on battery-powered setups.
#if defined(WIFI_POWER_8_5dBm)
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#elif defined(WIFI_POWER_11dBm)
  WiFi.setTxPower(WIFI_POWER_11dBm);
#endif
#elif defined(ESP8266)
  WiFi.setOutputPower(10.0f);
#endif

  delay(WIFI_SETUP_PREP_DELAY_MS);
}

const char *getConfigApSsid()
{
  const char *apSsid = (const char *)getWmInputValue(wmInputs, wmInputsSize, "apSsid", STRING);
  if (apSsid && strlen(apSsid) > 0)
  {
    return apSsid;
  }
  return DEFAULT_AP_SSID;
}

const char *getConfigApPass()
{
  const char *apPass = (const char *)getWmInputValue(wmInputs, wmInputsSize, "apPass", STRING);
  if (apPass && strlen(apPass) >= 8)
  {
    return apPass;
  }
  return DEFAULT_AP_PASS;
}

void handleDashboardRoot()
{
#if DASHBOARD_SERVER_AVAILABLE
  static const char page[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>SPL Meter Dashboard</title>
  <link href="https://fonts.googleapis.com/icon?family=Material+Icons" rel="stylesheet">
  <style>
    body { font-family: Arial, sans-serif; margin: 0; padding: 16px; background: #0f1115; color: #e9eef5; min-height: 100vh; display: flex; flex-direction: column; box-sizing: border-box; }
    .header { display: flex; align-items: center; justify-content: space-between; gap: 12px; margin-bottom: 12px; }
    h2 { margin: 0; }
    .toolbar { display: flex; gap: 8px; }
    .btn { background: #1e293b; color: #e9eef5; border: 1px solid #334155; border-radius: 8px; padding: 8px 12px; font-size: 13px; font-weight: 600; cursor: pointer; text-decoration: none; display: inline-flex; align-items: center; }
    .btn-with-icon { gap: 6px; }
    .btn:hover { background: #273549; }
    .btn:disabled { opacity: 0.6; cursor: wait; }
    .github-btn { background: #111827; border-color: #334155; gap: 8px; }
    .github-btn:hover { background: #1f2937; }
    .github-icon { width: 16px; height: 16px; display: block; filter: brightness(0) invert(1); }
    .kpi-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 12px; margin-bottom: 12px; }
    .card { background: #171b22; border: 1px solid #263140; border-radius: 10px; padding: 12px; min-width: 0; }
    .label { font-size: 12px; color: #8ea1b6; margin-bottom: 4px; }
    .section-title { font-size: 17px; font-weight: 800; color: #dbeafe; margin: 18px 0 10px; letter-spacing: 0.2px; }
    .chart-header { display: flex; align-items: center; justify-content: space-between; gap: 8px; margin-top: 20px; margin-bottom: 8px; }
    .chart-controls { display: flex; gap: 6px; flex-wrap: wrap; }
    .icon-btn { width: 36px; height: 36px; justify-content: center; padding: 0; }
    .material-icons { font-family: 'Material Icons'; font-size: 20px; line-height: 1; user-select: none; }
    .icon-btn .material-icons { display: block; line-height: 1.1; }
    .chart-panel { margin-bottom: 16px; }
    .value { font-size: 22px; font-weight: 700; }
    .bar-wrap { background: #202735; border-radius: 999px; overflow: hidden; height: 14px; border: 1px solid #2f3a4c; }
    .bar { height: 100%; width: 0%; background: linear-gradient(90deg, #0ea5e9, #22c55e, #eab308, #ef4444); transition: width 0.2s linear; }
    canvas { width: 100%; background: #131922; border: 1px solid #2f3a4c; border-radius: 10px; display: block; }
    #splChart { height: 220px; }
    #freqChart { height: 180px; }
    #splRange, #freqRange { margin-top: 8px; font-size: 12px; color: #8ea1b6; }
    .bottom-actions { margin-top: 12px; display: flex; justify-content: flex-end; gap: 8px; flex-wrap: wrap; }
    #status { margin-top: auto; padding-top: 10px; font-size: 12px; color: #8ea1b6; }
    .tooltip {
      position: fixed;
      pointer-events: none;
      display: none;
      z-index: 1300;
      background: #0b1220;
      border: 1px solid #334155;
      border-radius: 8px;
      padding: 8px 10px;
      font-size: 12px;
      color: #e9eef5;
      box-shadow: 0 8px 16px rgba(0, 0, 0, 0.35);
      min-width: 138px;
    }
    .tooltip-time { color: #93c5fd; margin-bottom: 4px; font-weight: 700; }
    .tooltip-reset { color: #ef4444; margin-bottom: 4px; font-weight: 700; }
    .fullscreen-controls {
      position: fixed;
      top: 12px;
      right: 12px;
      display: none;
      gap: 6px;
      z-index: 1200;
      opacity: 0.45;
      transition: opacity 0.18s ease;
    }
    .fullscreen-controls.active { display: flex; }
    .fullscreen-controls:hover {
      opacity: 0.95;
    }
    .fullscreen-controls .btn {
      background: rgba(30, 41, 59, 0.72);
      border-color: rgba(148, 163, 184, 0.55);
      opacity: 1;
    }
    .fullscreen-controls .btn:hover {
      background: #273549;
    }
    .fullscreen-stats {
      position: fixed;
      top: 12px;
      left: 12px;
      display: none;
      z-index: 1200;
      opacity: 0.45;
      pointer-events: auto;
      padding: 8px 10px;
      max-width: calc(100vw - 184px);
      border-radius: 10px;
      border: 1px solid rgba(148, 163, 184, 0.40);
      background: rgba(2, 6, 23, 0.50);
      transition: opacity 0.18s ease;
      color: #e2e8f0;
      font-size: 12px;
      font-weight: 600;
      letter-spacing: 0.1px;
      line-height: 1.35;
    }
    .fullscreen-stats .fs-stats-title { font-weight: 800; color: #bfdbfe; margin-bottom: 2px; }
    .fullscreen-stats .fs-stats-row { display: block; }
    .fullscreen-stats.active { display: block; }
    canvas:fullscreen { width: 100vw; height: 100vh; border-radius: 0; border: none; background: #0a0f17; }
    canvas:-webkit-full-screen { width: 100vw; height: 100vh; border-radius: 0; border: none; background: #0a0f17; }
    body.fs-mode { padding: 0; overflow: hidden; }
    body.fs-mode .header,
    body.fs-mode .kpi-grid,
    body.fs-mode .section-title,
    body.fs-mode .chart-header,
    body.fs-mode .bar-wrap,
    body.fs-mode .bottom-actions,
    body.fs-mode #status {
      display: none !important;
    }
    body.fs-mode #splPanel,
    body.fs-mode #freqPanel {
      position: fixed;
      inset: 0;
      margin: 0;
      z-index: 1100;
      background: #0a0f17;
      display: none;
    }
    body.fs-mode.fs-spl #splPanel { display: block; }
    body.fs-mode.fs-freq #freqPanel { display: block; }
    body.fs-mode #splPanel canvas,
    body.fs-mode #freqPanel canvas {
      width: 100%;
      height: 100%;
      border: none;
      border-radius: 0;
      background: #0a0f17;
    }
    body.fs-mode #splRange,
    body.fs-mode #freqRange {
      position: fixed;
      left: 12px;
      bottom: 12px;
      margin: 0;
      z-index: 1190;
      pointer-events: auto;
      opacity: 0.45;
      padding: 6px 8px;
      border-radius: 8px;
      background: rgba(2, 6, 23, 0.50);
      border: 1px solid rgba(148, 163, 184, 0.40);
      transition: opacity 0.18s ease;
    }
    .fullscreen-stats.active:hover,
    body.fs-mode #splRange:hover,
    body.fs-mode #freqRange:hover {
      opacity: 0.95;
    }
    @media (max-width: 640px) {
      .kpi-grid { grid-template-columns: repeat(2, minmax(0, 1fr)); }
      .chart-header { align-items: center; flex-direction: row; }
      .chart-controls { margin-left: auto; justify-content: flex-end; }
      .fullscreen-stats { font-size: 11px; }
    }
  </style>
</head>
<body>
  <div class="header">
    <h2>SPL Meter</h2>
    <div class="toolbar">
      <a class="btn github-btn" href="https://github.com/Jed556/SPL-Meter" target="_blank" rel="noopener noreferrer" aria-label="Open GitHub repository">
        <img class="github-icon" src="https://github.githubassets.com/favicons/favicon-dark.svg" alt="" aria-hidden="true" />
        <span>Jed556/SPL-Meter</span>
      </a>
    </div>
  </div>

  <div class="kpi-grid">
    <div class="card"><div class="label">Current SPL</div><div class="value" id="spl">0.0 dB</div></div>
    <div class="card"><div class="label">Peak SPL</div><div class="value" id="peak">0.0 dB</div></div>
    <div class="card"><div class="label">Current Frequency</div><div class="value" id="freq">0 Hz</div></div>
    <div class="card"><div class="label">Peak Frequency</div><div class="value" id="pfreq">0 Hz</div></div>
  </div>

  <div class="section-title">SPL Bar (0-180 dB)</div>
  <div class="bar-wrap"><div id="bar" class="bar"></div></div>

  <div class="chart-header">
    <div class="section-title" style="margin:0;">Historical SPL</div>
    <div class="chart-controls">
      <button id="splZoomOutBtn" class="btn icon-btn" type="button" aria-label="Zoom out SPL graph" title="Zoom out SPL graph"><span class="material-icons" aria-hidden="true">remove</span></button>
      <button id="splZoomInBtn" class="btn icon-btn" type="button" aria-label="Zoom in SPL graph" title="Zoom in SPL graph"><span class="material-icons" aria-hidden="true">add</span></button>
      <button id="splFullBtn" class="btn icon-btn" type="button" aria-label="Fullscreen SPL graph" title="Fullscreen SPL graph"><span id="splFullIcon" class="material-icons" aria-hidden="true">fullscreen</span></button>
    </div>
  </div>
  <div id="splPanel" class="chart-panel">
    <canvas id="splChart"></canvas>
    <div id="splRange">SPL Range: -- dB</div>
  </div>

  <div class="chart-header">
    <div class="section-title" style="margin:0;">Historical Frequency</div>
    <div class="chart-controls">
      <button id="freqZoomOutBtn" class="btn icon-btn" type="button" aria-label="Zoom out frequency graph" title="Zoom out frequency graph"><span class="material-icons" aria-hidden="true">remove</span></button>
      <button id="freqZoomInBtn" class="btn icon-btn" type="button" aria-label="Zoom in frequency graph" title="Zoom in frequency graph"><span class="material-icons" aria-hidden="true">add</span></button>
      <button id="freqFullBtn" class="btn icon-btn" type="button" aria-label="Fullscreen frequency graph" title="Fullscreen frequency graph"><span id="freqFullIcon" class="material-icons" aria-hidden="true">fullscreen</span></button>
    </div>
  </div>
  <div id="freqPanel" class="chart-panel">
    <canvas id="freqChart"></canvas>
    <div id="freqRange">Freq Range: -- Hz</div>
  </div>

  <div class="bottom-actions">
    <button id="liveToggleBtn" class="btn icon-btn" type="button" aria-label="Pause live updates" title="Pause live updates"><span id="liveToggleIcon" class="material-icons" aria-hidden="true">pause</span></button>
    <button id="clearGraphsBtn" class="btn btn-with-icon" type="button"><span class="material-icons" aria-hidden="true">delete_sweep</span><span>Clear Graphs</span></button>
    <button id="resetPeaksBtn" class="btn btn-with-icon" type="button"><span class="material-icons" aria-hidden="true">restart_alt</span><span>Reset Peaks</span></button>
  </div>

  <div id="status">Connecting...</div>
  <div id="chartTooltip" class="tooltip" role="tooltip" aria-hidden="true"></div>
  <div id="fullscreenChartStats" class="fullscreen-stats" aria-hidden="true"></div>
  <div id="fullscreenChartControls" class="fullscreen-controls" aria-hidden="true">
    <button id="fsLiveToggleBtn" class="btn icon-btn" type="button" aria-label="Pause live updates" title="Pause live updates"><span id="fsLiveToggleIcon" class="material-icons" aria-hidden="true">pause</span></button>
    <button id="fsClearGraphsBtn" class="btn icon-btn" type="button" aria-label="Clear graph history" title="Clear graph history"><span class="material-icons" aria-hidden="true">delete_sweep</span></button>
    <button id="fsResetPeaksBtn" class="btn icon-btn" type="button" aria-label="Reset peaks" title="Reset peaks"><span class="material-icons" aria-hidden="true">restart_alt</span></button>
    <button id="fsZoomOutBtn" class="btn icon-btn" type="button" aria-label="Zoom out graph" title="Zoom out graph"><span class="material-icons" aria-hidden="true">remove</span></button>
    <button id="fsZoomInBtn" class="btn icon-btn" type="button" aria-label="Zoom in graph" title="Zoom in graph"><span class="material-icons" aria-hidden="true">add</span></button>
    <button id="fsExitBtn" class="btn icon-btn" type="button" aria-label="Exit fullscreen" title="Exit fullscreen"><span class="material-icons" aria-hidden="true">fullscreen_exit</span></button>
  </div>

  <script>
    const splPoints = [];
    const freqPoints = [];
    const timePoints = [];
    const resetEventPoints = [];
    const maxPoints = 180;
    const splEl = document.getElementById('spl');
    const peakEl = document.getElementById('peak');
    const freqEl = document.getElementById('freq');
    const pfreqEl = document.getElementById('pfreq');
    const barEl = document.getElementById('bar');
    const liveToggleBtn = document.getElementById('liveToggleBtn');
    const liveToggleIconEl = document.getElementById('liveToggleIcon');
    const clearGraphsBtn = document.getElementById('clearGraphsBtn');
    const resetPeaksBtn = document.getElementById('resetPeaksBtn');
    const splRangeEl = document.getElementById('splRange');
    const freqRangeEl = document.getElementById('freqRange');
    const statusEl = document.getElementById('status');
    const tooltipEl = document.getElementById('chartTooltip');
    const splPanel = document.getElementById('splPanel');
    const freqPanel = document.getElementById('freqPanel');
    const splChart = document.getElementById('splChart');
    const splCtx = splChart.getContext('2d');
    const freqChart = document.getElementById('freqChart');
    const freqCtx = freqChart.getContext('2d');
    const splZoomInBtn = document.getElementById('splZoomInBtn');
    const splZoomOutBtn = document.getElementById('splZoomOutBtn');
    const splFullBtn = document.getElementById('splFullBtn');
    const splFullIconEl = document.getElementById('splFullIcon');
    const freqZoomInBtn = document.getElementById('freqZoomInBtn');
    const freqZoomOutBtn = document.getElementById('freqZoomOutBtn');
    const freqFullBtn = document.getElementById('freqFullBtn');
    const freqFullIconEl = document.getElementById('freqFullIcon');
    const fullscreenChartStatsEl = document.getElementById('fullscreenChartStats');
    const fullscreenChartControlsEl = document.getElementById('fullscreenChartControls');
    const fsLiveToggleBtn = document.getElementById('fsLiveToggleBtn');
    const fsLiveToggleIconEl = document.getElementById('fsLiveToggleIcon');
    const fsClearGraphsBtn = document.getElementById('fsClearGraphsBtn');
    const fsResetPeaksBtn = document.getElementById('fsResetPeaksBtn');
    const fsZoomInBtn = document.getElementById('fsZoomInBtn');
    const fsZoomOutBtn = document.getElementById('fsZoomOutBtn');
    const fsExitBtn = document.getElementById('fsExitBtn');

    let livePaused = false;
    let splZoomFactor = 1;
    let freqZoomFactor = 1;
    const zoomInStep = 0.8;
    const zoomOutStep = 1.25;
    const minZoomFactor = 0.25;
    const maxZoomFactor = 4;
    const lastMetrics = { spl: 0, peakSpl: 0, freq: 0, peakFreq: 0 };
    let fullscreenChartKey = null;
    let splHoverIndex = -1;
    let freqHoverIndex = -1;
    let hoverClientX = null;
    let hoverClientY = null;
    let lastResetCounter = null;
    let deviceEpochOffsetMs = null;
    let lastDeviceUptimeMs = null;

    function getAnyFullscreenElement() {
      return document.fullscreenElement || document.webkitFullscreenElement || document.msFullscreenElement || null;
    }

    async function requestAppFullscreen() {
      const root = document.documentElement;
      if (root.requestFullscreen) {
        await root.requestFullscreen();
        return;
      }
      if (root.webkitRequestFullscreen) {
        root.webkitRequestFullscreen();
        return;
      }
      if (root.msRequestFullscreen) {
        root.msRequestFullscreen();
        return;
      }
      throw new Error('Fullscreen API unavailable');
    }

    async function exitAppFullscreen() {
      if (document.exitFullscreen) {
        await document.exitFullscreen();
        return;
      }
      if (document.webkitExitFullscreen) {
        document.webkitExitFullscreen();
        return;
      }
      if (document.msExitFullscreen) {
        document.msExitFullscreen();
      }
    }

    function clamp(value, min, max) {
      return Math.max(min, Math.min(max, Number(value) || 0));
    }

    function getAutoRange(values, absoluteMin, absoluteMax, minSpan, padding, emptyMin, emptyMax, zoomFactor) {
      const clampedZoom = Math.max(minZoomFactor, Math.min(maxZoomFactor, zoomFactor || 1));

      if (values.length === 0) {
        let min = emptyMin;
        let max = emptyMax;
        const mid = (min + max) / 2;
        let span = Math.max(1, (max - min) * clampedZoom);
        span = Math.min(span, absoluteMax - absoluteMin);
        min = mid - (span / 2);
        max = mid + (span / 2);
        if (min < absoluteMin) {
          max += absoluteMin - min;
          min = absoluteMin;
        }
        if (max > absoluteMax) {
          min -= max - absoluteMax;
          max = absoluteMax;
        }
        min = Math.max(absoluteMin, min);
        max = Math.min(absoluteMax, max);
        if (max <= min) {
          max = Math.min(absoluteMax, min + 1);
        }
        return { min, max };
      }

      let min = absoluteMax;
      let max = absoluteMin;
      values.forEach((v) => {
        const clamped = clamp(v, absoluteMin, absoluteMax);
        min = Math.min(min, clamped);
        max = Math.max(max, clamped);
      });

      min = Math.max(absoluteMin, Math.floor(min - padding));
      max = Math.min(absoluteMax, Math.ceil(max + padding));

      if ((max - min) < minSpan) {
        const mid = (max + min) / 2;
        min = Math.max(absoluteMin, mid - (minSpan / 2));
        max = Math.min(absoluteMax, mid + (minSpan / 2));
      }

      if (max <= min) {
        max = Math.min(absoluteMax, min + 1);
      }

      const mid = (max + min) / 2;
      let zoomedSpan = Math.max(1, (max - min) * clampedZoom);
      zoomedSpan = Math.min(zoomedSpan, absoluteMax - absoluteMin);

      // Near the floor, zoom-in should anchor to 0 instead of drifting around center.
      const nearBottomThreshold = absoluteMin + Math.max(1, minSpan);
      const anchorBottom = clampedZoom < 1 && mid <= nearBottomThreshold;
      if (anchorBottom) {
        min = absoluteMin;
        max = min + zoomedSpan;
      }
      else {
        min = mid - (zoomedSpan / 2);
        max = mid + (zoomedSpan / 2);
      }

      if (min < absoluteMin) {
        max += absoluteMin - min;
        min = absoluteMin;
      }
      if (max > absoluteMax) {
        min -= max - absoluteMax;
        max = absoluteMax;
      }

      min = Math.max(absoluteMin, min);
      max = Math.min(absoluteMax, max);
      if (max <= min) {
        max = Math.min(absoluteMax, min + 1);
      }

      return { min, max };
    }

    function syncCanvasResolution(canvas, ctx) {
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      const displayWidth = Math.max(1, Math.floor(rect.width));
      const displayHeight = Math.max(1, Math.floor(rect.height));
      const targetWidth = Math.max(1, Math.floor(displayWidth * dpr));
      const targetHeight = Math.max(1, Math.floor(displayHeight * dpr));

      if (canvas.width !== targetWidth || canvas.height !== targetHeight) {
        canvas.width = targetWidth;
        canvas.height = targetHeight;
      }

      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      return { width: displayWidth, height: displayHeight };
    }

    function drawTrend(ctx, canvas, values, color, unit, rangeEl, rangeName, rangeOptions) {
      const size = syncCanvasResolution(canvas, ctx);
      const w = size.width;
      const h = size.height;
      ctx.clearRect(0, 0, w, h);

      const resetFlags = Array.isArray(rangeOptions.resetFlags) ? rangeOptions.resetFlags : [];
      if (values.length > 0 && resetFlags.length > 0) {
        const xDiv = Math.max(1, values.length - 1);
        const step = values.length >= 2 ? (w / xDiv) : w;
        const bandWidth = Math.max(5, step * 0.85);
        const maxIndex = Math.min(values.length, resetFlags.length);

        ctx.fillStyle = 'rgba(239, 68, 68, 0.14)';
        ctx.strokeStyle = 'rgba(239, 68, 68, 0.48)';
        ctx.lineWidth = 1;

        for (let i = 0; i < maxIndex; i++) {
          if (!resetFlags[i]) {
            continue;
          }

          const x = values.length >= 2 ? (i / xDiv) * w : (w / 2);
          const left = Math.max(0, x - (bandWidth / 2));
          const width = Math.min(w - left, bandWidth);
          if (width <= 0) {
            continue;
          }

          ctx.fillRect(left, 0, width, h);
          ctx.beginPath();
          ctx.moveTo(x, 0);
          ctx.lineTo(x, h);
          ctx.stroke();
        }
      }

      const range = getAutoRange(
        values,
        rangeOptions.absoluteMin,
        rangeOptions.absoluteMax,
        rangeOptions.minSpan,
        rangeOptions.padding,
        rangeOptions.emptyMin,
        rangeOptions.emptyMax,
        rangeOptions.zoomFactor
      );
      const span = Math.max(1, range.max - range.min);

      ctx.strokeStyle = '#263140';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#8ea1b6';
      ctx.font = '11px Arial';
      for (let i = 0; i <= 4; i++) {
        const y = (h / 4) * i;
        const label = (range.max - ((span * i) / 4)).toFixed(0) + ' ' + unit;
        ctx.beginPath();
        ctx.moveTo(0, y);
        ctx.lineTo(w, y);
        ctx.stroke();
        ctx.fillText(label, 4, Math.max(12, y - 2));
      }

      if (values.length >= 2) {
        const xDiv = Math.max(1, values.length - 1);
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.beginPath();
        values.forEach((v, i) => {
          const x = (i / xDiv) * w;
          const clamped = clamp(v, rangeOptions.absoluteMin, rangeOptions.absoluteMax);
          const y = h - ((clamped - range.min) / span) * h;
          if (i === 0) {
            ctx.moveTo(x, y);
          }
          else
          {
            ctx.lineTo(x, y);
          }
        });
        ctx.stroke();
      }

      // Draw a marker on the hovered sample so tooltip data maps to a visible point.
      const hoverIndex = Number(rangeOptions.hoverIndex);
      if (!Number.isNaN(hoverIndex) && hoverIndex >= 0 && hoverIndex < values.length) {
        const xDiv = Math.max(1, values.length - 1);
        const clamped = clamp(values[hoverIndex], rangeOptions.absoluteMin, rangeOptions.absoluteMax);
        const markerX = (hoverIndex / xDiv) * w;
        const markerY = h - ((clamped - range.min) / span) * h;

        ctx.beginPath();
        ctx.arc(markerX, markerY, 4.2, 0, Math.PI * 2);
        ctx.fillStyle = rangeOptions.markerFillColor || '#2f3a4c';
        ctx.fill();
        ctx.lineWidth = 2;
        ctx.strokeStyle = rangeOptions.markerStrokeColor || color;
        ctx.stroke();
      }

      rangeEl.textContent = rangeName + ': ' + range.min.toFixed(0) + ' - ' + range.max.toFixed(0) + ' ' + unit;
    }

    function drawCharts() {
      drawTrend(splCtx, splChart, splPoints, '#22c55e', 'dB', splRangeEl, 'SPL Range', {
        absoluteMin: 0,
        absoluteMax: 180,
        minSpan: 20,
        padding: 3,
        emptyMin: 40,
        emptyMax: 100,
        zoomFactor: splZoomFactor,
        resetFlags: resetEventPoints,
        hoverIndex: splHoverIndex,
        markerFillColor: '#2f3a4c',
        markerStrokeColor: '#22c55e'
      });

      drawTrend(freqCtx, freqChart, freqPoints, '#60a5fa', 'Hz', freqRangeEl, 'Freq Range', {
        absoluteMin: 0,
        absoluteMax: 240,
        minSpan: 20,
        padding: 2,
        emptyMin: 0,
        emptyMax: 40,
        zoomFactor: freqZoomFactor,
        resetFlags: resetEventPoints,
        hoverIndex: freqHoverIndex,
        markerFillColor: '#2f3a4c',
        markerStrokeColor: '#60a5fa'
      });
    }

    function setLivePaused(paused) {
      livePaused = paused;
      const liveLabel = livePaused ? 'Continue live updates' : 'Pause live updates';
      const liveIcon = livePaused ? 'play_arrow' : 'pause';
      liveToggleIconEl.textContent = liveIcon;
      fsLiveToggleIconEl.textContent = liveIcon;
      liveToggleBtn.setAttribute('aria-label', liveLabel);
      liveToggleBtn.title = liveLabel;
      fsLiveToggleBtn.setAttribute('aria-label', liveLabel);
      fsLiveToggleBtn.title = liveLabel;
      if (livePaused) {
        statusEl.textContent = 'Paused @ ' + new Date().toLocaleTimeString();
      }
      else {
        tick();
      }

      updateFullscreenStats();
    }

    function updateFullscreenStats() {
      const fullscreenTarget = getFullscreenChartTarget();
      if (!fullscreenTarget) {
        fullscreenChartStatsEl.classList.remove('active');
        fullscreenChartStatsEl.setAttribute('aria-hidden', 'true');
        return;
      }

      const showingSpl = fullscreenTarget === 'spl';
      const currentValue = showingSpl
        ? Number(lastMetrics.spl || 0).toFixed(1) + ' dB'
        : Math.round(Number(lastMetrics.freq || 0)) + ' Hz';
      const peakValue = showingSpl
        ? Number(lastMetrics.peakSpl || 0).toFixed(1) + ' dB'
        : Math.round(Number(lastMetrics.peakFreq || 0)) + ' Hz';
      const metricName = showingSpl ? 'SPL' : 'Frequency';

      fullscreenChartStatsEl.innerHTML =
        '<div class="fs-stats-title">' + metricName + '</div>' +
        '<div class="fs-stats-row">Current: ' + currentValue + '</div>' +
        '<div class="fs-stats-row">Peak: ' + peakValue + '</div>';
      fullscreenChartStatsEl.classList.add('active');
      fullscreenChartStatsEl.setAttribute('aria-hidden', 'false');
    }

    function getFullscreenChartTarget() {
      if (!getAnyFullscreenElement()) {
        return null;
      }
      return fullscreenChartKey;
    }

    function updateFullscreenIcons() {
      const fullscreenTarget = getFullscreenChartTarget();
      splFullIconEl.textContent = fullscreenTarget === 'spl' ? 'fullscreen_exit' : 'fullscreen';
      freqFullIconEl.textContent = fullscreenTarget === 'freq' ? 'fullscreen_exit' : 'fullscreen';

      const controlsActive = fullscreenTarget !== null;
      fullscreenChartControlsEl.classList.toggle('active', controlsActive);
      fullscreenChartControlsEl.setAttribute('aria-hidden', controlsActive ? 'false' : 'true');

      if (controlsActive) {
        const graphLabel = fullscreenTarget === 'spl' ? 'SPL' : 'frequency';
        fsLiveToggleBtn.setAttribute('aria-label', livePaused ? 'Continue live updates' : 'Pause live updates');
        fsLiveToggleBtn.title = livePaused ? 'Continue live updates' : 'Pause live updates';
        fsClearGraphsBtn.setAttribute('aria-label', 'Clear graph history');
        fsClearGraphsBtn.title = 'Clear graph history';
        fsResetPeaksBtn.setAttribute('aria-label', 'Reset peaks');
        fsResetPeaksBtn.title = 'Reset peaks';
        fsZoomInBtn.setAttribute('aria-label', 'Zoom in ' + graphLabel + ' graph');
        fsZoomInBtn.title = 'Zoom in ' + graphLabel + ' graph';
        fsZoomOutBtn.setAttribute('aria-label', 'Zoom out ' + graphLabel + ' graph');
        fsZoomOutBtn.title = 'Zoom out ' + graphLabel + ' graph';
      }

      updateFullscreenStats();
    }

    function adjustZoom(currentZoom, factor) {
      return Math.max(minZoomFactor, Math.min(maxZoomFactor, currentZoom * factor));
    }

    function applyFullscreenGraphClass(graphKey) {
      document.body.classList.toggle('fs-mode', graphKey !== null);
      document.body.classList.toggle('fs-spl', graphKey === 'spl');
      document.body.classList.toggle('fs-freq', graphKey === 'freq');
    }

    async function toggleFullscreen(graphKey, label) {
      try {
        if (getAnyFullscreenElement() && fullscreenChartKey === graphKey) {
          fullscreenChartKey = null;
          applyFullscreenGraphClass(null);
          await exitAppFullscreen();
          return;
        }

        fullscreenChartKey = graphKey;
        applyFullscreenGraphClass(fullscreenChartKey);

        if (!getAnyFullscreenElement()) {
          await requestAppFullscreen();
        }

        updateFullscreenIcons();
        drawCharts();
      } catch (err) {
        fullscreenChartKey = null;
        applyFullscreenGraphClass(null);
        statusEl.textContent = label + ' fullscreen unavailable';
      }
    }

    function formatTime(ms) {
      const d = new Date(ms);
      return d.toLocaleTimeString();
    }

    function hideTooltip() {
      tooltipEl.style.display = 'none';
      tooltipEl.setAttribute('aria-hidden', 'true');
    }

    function showTooltip(clientX, clientY, index) {
      if (index < 0 || index >= splPoints.length || index >= freqPoints.length || index >= timePoints.length) {
        hideTooltip();
        return;
      }

      const timeLabel = formatTime(timePoints[index]);
      const splValue = clamp(splPoints[index], 0, 180).toFixed(1);
      const freqValue = Math.round(clamp(freqPoints[index], 0, 240));
      const resetLabel = resetEventPoints[index]
        ? '<div class="tooltip-reset">Peak Reset</div>'
        : '';

      tooltipEl.innerHTML =
        '<div class="tooltip-time">' + timeLabel + '</div>' +
        resetLabel +
        '<div>SPL: ' + splValue + ' dB</div>' +
        '<div>Freq: ' + freqValue + ' Hz</div>';
      tooltipEl.style.display = 'block';
      tooltipEl.setAttribute('aria-hidden', 'false');

      let left = clientX + 12;
      let top = clientY + 12;
      const maxLeft = window.innerWidth - tooltipEl.offsetWidth - 8;
      const maxTop = window.innerHeight - tooltipEl.offsetHeight - 8;
      left = Math.max(8, Math.min(left, maxLeft));
      top = Math.max(8, Math.min(top, maxTop));

      hoverClientX = clientX;
      hoverClientY = clientY;
      tooltipEl.style.left = left + 'px';
      tooltipEl.style.top = top + 'px';
    }

    function setLinkedHoverIndices(index) {
      if (!Number.isFinite(index)) {
        splHoverIndex = -1;
        freqHoverIndex = -1;
        return;
      }

      splHoverIndex = splPoints.length > 0 ? Math.max(0, Math.min(splPoints.length - 1, index)) : -1;
      freqHoverIndex = freqPoints.length > 0 ? Math.max(0, Math.min(freqPoints.length - 1, index)) : -1;
    }

    function clearHoverIndices() {
      splHoverIndex = -1;
      freqHoverIndex = -1;
      hoverClientX = null;
      hoverClientY = null;
    }

    function shiftHoverIndicesAfterTrim() {
      if (splHoverIndex < 0 && freqHoverIndex < 0) {
        return;
      }

      if (splHoverIndex >= 0) {
        splHoverIndex -= 1;
      }
      if (freqHoverIndex >= 0) {
        freqHoverIndex -= 1;
      }

      const sampleCount = Math.min(splPoints.length, freqPoints.length, timePoints.length);
      const linkedIndex = splHoverIndex >= 0 ? splHoverIndex : freqHoverIndex;
      if (sampleCount === 0 || linkedIndex < 0 || linkedIndex >= sampleCount) {
        clearHoverIndices();
        hideTooltip();
        return;
      }

      if (hoverClientX !== null && hoverClientY !== null) {
        showTooltip(hoverClientX, hoverClientY, linkedIndex);
      }
    }

    function bindHover(canvas) {
      canvas.addEventListener('mousemove', function (evt) {
        const sampleCount = Math.min(splPoints.length, freqPoints.length, timePoints.length);
        if (sampleCount === 0) {
          return;
        }
        const rect = canvas.getBoundingClientRect();
        if (rect.width <= 0) {
          return;
        }
        const x = evt.clientX - rect.left;
        const ratio = Math.max(0, Math.min(1, x / rect.width));
        const index = Math.round(ratio * (sampleCount - 1));
        setLinkedHoverIndices(index);
        showTooltip(evt.clientX, evt.clientY, index);
        drawCharts();
      });

      canvas.addEventListener('mouseleave', function () {
        clearHoverIndices();
        hideTooltip();
        drawCharts();
      });

      canvas.addEventListener('touchmove', function (evt) {
        const sampleCount = Math.min(splPoints.length, freqPoints.length, timePoints.length);
        if (!evt.touches || evt.touches.length === 0 || sampleCount === 0) {
          return;
        }
        const touch = evt.touches[0];
        const rect = canvas.getBoundingClientRect();
        if (rect.width <= 0) {
          return;
        }
        const x = touch.clientX - rect.left;
        const ratio = Math.max(0, Math.min(1, x / rect.width));
        const index = Math.round(ratio * (sampleCount - 1));
        setLinkedHoverIndices(index);
        showTooltip(touch.clientX, touch.clientY, index);
        drawCharts();
      }, { passive: true });

      canvas.addEventListener('touchend', function () {
        clearHoverIndices();
        hideTooltip();
        drawCharts();
      }, { passive: true });
      canvas.addEventListener('touchcancel', function () {
        clearHoverIndices();
        hideTooltip();
        drawCharts();
      }, { passive: true });
    }

    bindHover(splChart);
    bindHover(freqChart);

    function clearHistory() {
      splPoints.length = 0;
      freqPoints.length = 0;
      timePoints.length = 0;
      resetEventPoints.length = 0;
      clearHoverIndices();
      drawCharts();
      hideTooltip();
    }

    function clearGraphs() {
      clearHistory();
      statusEl.textContent = 'Graphs cleared @ ' + new Date().toLocaleTimeString();
    }

    async function resetPeaks() {
      resetPeaksBtn.disabled = true;
      fsResetPeaksBtn.disabled = true;
      try {
        const res = await fetch('/api/reset-peaks', {
          method: 'POST',
          cache: 'no-store'
        });
        if (!res.ok) throw new Error('HTTP ' + res.status);

        const m = await res.json();
        peakEl.textContent = Number(m.peakSpl || 0).toFixed(1) + ' dB';
        pfreqEl.textContent = Math.round(Number(m.peakFreq || 0)) + ' Hz';
        lastMetrics.peakSpl = Number(m.peakSpl || 0);
        lastMetrics.peakFreq = Number(m.peakFreq || 0);

        updateFullscreenStats();
        statusEl.textContent = 'Peaks reset @ ' + new Date().toLocaleTimeString();
      } catch (err) {
        statusEl.textContent = 'Reset failed: ' + err.message;
      }

      setTimeout(() => {
        resetPeaksBtn.disabled = false;
        fsResetPeaksBtn.disabled = false;
      }, 250);
    }

    resetPeaksBtn.addEventListener('click', resetPeaks);
    clearGraphsBtn.addEventListener('click', clearGraphs);
    fsClearGraphsBtn.addEventListener('click', clearGraphs);
    fsResetPeaksBtn.addEventListener('click', resetPeaks);

    liveToggleBtn.addEventListener('click', function () {
      setLivePaused(!livePaused);
    });

    splZoomInBtn.addEventListener('click', function () {
      splZoomFactor = adjustZoom(splZoomFactor, zoomInStep);
      drawCharts();
    });
    splZoomOutBtn.addEventListener('click', function () {
      splZoomFactor = adjustZoom(splZoomFactor, zoomOutStep);
      drawCharts();
    });
    freqZoomInBtn.addEventListener('click', function () {
      freqZoomFactor = adjustZoom(freqZoomFactor, zoomInStep);
      drawCharts();
    });
    freqZoomOutBtn.addEventListener('click', function () {
      freqZoomFactor = adjustZoom(freqZoomFactor, zoomOutStep);
      drawCharts();
    });
    splFullBtn.addEventListener('click', function () {
      toggleFullscreen('spl', 'SPL');
    });
    freqFullBtn.addEventListener('click', function () {
      toggleFullscreen('freq', 'Frequency');
    });

    fsZoomInBtn.addEventListener('click', function () {
      const fullscreenTarget = getFullscreenChartTarget();
      if (fullscreenTarget === 'spl') {
        splZoomFactor = adjustZoom(splZoomFactor, zoomInStep);
      }
      else if (fullscreenTarget === 'freq') {
        freqZoomFactor = adjustZoom(freqZoomFactor, zoomInStep);
      }
      drawCharts();
    });

    fsZoomOutBtn.addEventListener('click', function () {
      const fullscreenTarget = getFullscreenChartTarget();
      if (fullscreenTarget === 'spl') {
        splZoomFactor = adjustZoom(splZoomFactor, zoomOutStep);
      }
      else if (fullscreenTarget === 'freq') {
        freqZoomFactor = adjustZoom(freqZoomFactor, zoomOutStep);
      }
      drawCharts();
    });

    fsExitBtn.addEventListener('click', async function () {
      if (getAnyFullscreenElement()) {
        await exitAppFullscreen();
      }
    });

    async function tick() {
      if (livePaused) {
        return;
      }

      try {
        const res = await fetch('/api/metrics', { cache: 'no-store' });
        if (!res.ok) throw new Error('HTTP ' + res.status);
        const m = await res.json();

        const spl = Number(m.spl || 0);
        const peakSpl = Number(m.peakSpl || 0);
        const freq = Number(m.freq || 0);
        const peakFreq = Number(m.peakFreq || 0);
        const resetCounter = Number(m.resetCounter);
        const uptimeMs = Number(m.uptimeMs);

        let resetDetected = false;
        if (Number.isFinite(resetCounter)) {
          if (lastResetCounter === null) {
            lastResetCounter = resetCounter;
          }
          else if (resetCounter !== lastResetCounter) {
            resetDetected = true;
            lastResetCounter = resetCounter;
          }
        }

        let sampleTime = Date.now();
        if (Number.isFinite(uptimeMs)) {
          if (deviceEpochOffsetMs === null || (lastDeviceUptimeMs !== null && uptimeMs < lastDeviceUptimeMs)) {
            deviceEpochOffsetMs = Date.now() - uptimeMs;
          }
          lastDeviceUptimeMs = uptimeMs;
          sampleTime = deviceEpochOffsetMs + uptimeMs;
        }

        lastMetrics.spl = spl;
        lastMetrics.peakSpl = peakSpl;
        lastMetrics.freq = freq;
        lastMetrics.peakFreq = peakFreq;

        splEl.textContent = spl.toFixed(1) + ' dB';
        peakEl.textContent = peakSpl.toFixed(1) + ' dB';
        freqEl.textContent = Math.round(freq) + ' Hz';
        pfreqEl.textContent = Math.round(peakFreq) + ' Hz';

        const pct = Math.max(0, Math.min(100, (spl / 180) * 100));
        barEl.style.width = pct + '%';

        splPoints.push(spl);
        freqPoints.push(Number(m.freq || 0));
        timePoints.push(sampleTime);
        resetEventPoints.push(resetDetected ? 1 : 0);
        if (splPoints.length > maxPoints)
        {
          splPoints.shift();
          freqPoints.shift();
          timePoints.shift();
          resetEventPoints.shift();
          shiftHoverIndicesAfterTrim();
        }
        drawCharts();
        updateFullscreenStats();

        statusEl.textContent = 'Live @ ' + new Date().toLocaleTimeString();
      } catch (err) {
        statusEl.textContent = 'Disconnected: ' + err.message;
      }
    }

    fsLiveToggleBtn.addEventListener('click', function () {
      setLivePaused(!livePaused);
    });

    drawCharts();
    tick();
    setInterval(tick, 500);
    window.addEventListener('resize', drawCharts);
    function handleFullscreenStateChange() {
      if (!getAnyFullscreenElement()) {
        fullscreenChartKey = null;
        applyFullscreenGraphClass(null);
        hideTooltip();
      }
      updateFullscreenIcons();
      drawCharts();
    }

    document.addEventListener('fullscreenchange', handleFullscreenStateChange);
    document.addEventListener('webkitfullscreenchange', handleFullscreenStateChange);
    document.addEventListener('MSFullscreenChange', handleFullscreenStateChange);
    updateFullscreenIcons();
  </script>
</body>
</html>
  )rawliteral";

  dashboardServer.send_P(200, "text/html", page);
#endif
}

void handleDashboardMetrics()
{
#if DASHBOARD_SERVER_AVAILABLE
  StaticJsonDocument<224> json;
  json["spl"] = currentSPL;
  json["peakSpl"] = peakSPL;
  json["freq"] = currentFrequency;
  json["peakFreq"] = peakFrequency;
  json["resetCounter"] = peakResetCounter;
  json["poweredOn"] = devicePoweredOn;
  json["uptimeMs"] = millis();

  String payload;
  serializeJson(json, payload);
  dashboardServer.send(200, "application/json", payload);
#endif
}

void handleDashboardResetPeaks()
{
#if DASHBOARD_SERVER_AVAILABLE
  peakSPL = currentSPL;
  peakFrequency = currentFrequency;
  recordPeakResetEvent();

  StaticJsonDocument<128> json;
  json["ok"] = true;
  json["peakSpl"] = peakSPL;
  json["peakFreq"] = peakFrequency;
  json["resetCounter"] = peakResetCounter;

  String payload;
  serializeJson(json, payload);
  dashboardServer.send(200, "application/json", payload);
#endif
}

void startDashboardServer()
{
#if DASHBOARD_SERVER_AVAILABLE
  if (dashboardServerRunning)
  {
    return;
  }

  static bool routesConfigured = false;
  if (!routesConfigured)
  {
    dashboardServer.on("/", handleDashboardRoot);
    dashboardServer.on("/api/metrics", HTTP_GET, handleDashboardMetrics);
    dashboardServer.on("/api/reset-peaks", HTTP_GET, handleDashboardResetPeaks);
    dashboardServer.on("/api/reset-peaks", HTTP_POST, handleDashboardResetPeaks);
    routesConfigured = true;
  }

  dashboardServer.begin();
  dashboardServerRunning = true;
  Serial.print("Dashboard: http://");
  Serial.println(WiFi.localIP());
#endif
}

void stopDashboardServer()
{
#if DASHBOARD_SERVER_AVAILABLE
  if (!dashboardServerRunning)
  {
    return;
  }

  dashboardServer.stop();
  dashboardServerRunning = false;
#endif
}

void updateDashboardServerState()
{
  bool shouldRun = devicePoweredOn && !wifiSetupActive && !wifiSetupFinalizePending && WiFi.status() == WL_CONNECTED;
  if (shouldRun)
  {
    startDashboardServer();
  }
  else
  {
    stopDashboardServer();
  }
}

void updateConfigPageState()
{
  if (wifiSetupActive)
  {
    configPageState = ConfigSetupRunning;
  }
  else if (WiFi.status() == WL_CONNECTED)
  {
    configPageState = ConfigConnected;
  }
  else if (hasSavedWiFiCredentials())
  {
    configPageState = ConfigConnecting;
  }
  else
  {
    configPageState = ConfigSetupIdle;
  }
}

void enterConfigPage()
{
  updateConfigPageState();
  currentPage = 1;
  resetButtonClickState();
}

void initializeWiFi()
{
  if (wifiSetupActive)
  {
    return;
  }

  stopDashboardServer();
  wifiAutoConnectInProgress = false;
  wifiAutoConnectStartedAt = 0;
  wifiAutoConnectRetryAfter = 0;

  WiFi.mode(WIFI_STA);
  wifiInitialized = true;
  applyWiFiStartupMitigations();

  wm.setConfigPortalBlocking(false);
  wm.startConfigPortal(getConfigApSsid(), getConfigApPass());

  wifiSetupActive = true;
  wifiSetupFinalizePending = false;
  wifiSetupFinalizeAt = 0;
  wifiSetupStartedAt = millis();
  setWiFiSetupMessage("Setup started");
  updateConfigPageState();
}

void page_config()
{
  int checkButton();
  int buttonState = checkButton();

  updateConfigPageState();

  if (buttonState == SingleClick)
  {
    if (wifiSetupActive)
    {
      cancelWiFiSetup(true);
    }

    currentPage = 0;
    return;
  }

  if (buttonState == DoubleClick && (configPageState == ConfigSetupIdle || configPageState == ConfigConnecting))
  {
    initializeWiFi();
    return;
  }

  u8g2.setFont(u8g2_font_ncenB08_tr);

  if (configPageState == ConfigSetupRunning)
  {
    String apIp = WiFi.softAPIP().toString();
    String apSsid = wm.getConfigPortalSSID();
    if (apSsid.length() == 0)
    {
      apSsid = getConfigApSsid();
    }

    u8g2.drawStr(0, 10, "Setup Running");
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(0, 25, apSsid.c_str());
    u8g2.drawStr(0, 38, apIp.c_str());
    u8g2.drawStr(0, 52, "Single click: cancel");
    return;
  }

  if (wifiSetupMessage && millis() < wifiSetupMessageUntil)
  {
    u8g2.drawStr(0, 10, wifiSetupMessage);
  }

  if (configPageState == ConfigConnected)
  {
    String localIp = WiFi.localIP().toString();
    u8g2.drawStr(0, 25, "Connected");
    u8g2.drawStr(0, 40, WiFi.SSID().c_str());
    u8g2.drawStr(0, 52, localIp.c_str());
  }
  else if (configPageState == ConfigConnecting)
  {
    String targetSsid = WiFi.SSID();
    u8g2.drawStr(0, 25, "Auto Connecting");
    u8g2.setFont(u8g2_font_6x10_tr);
    if (targetSsid.length() > 0)
    {
      u8g2.drawStr(0, 40, targetSsid.c_str());
    }
    else
    {
      u8g2.drawStr(0, 40, "Saved network");
    }
    u8g2.drawStr(0, 52, "Double click: setup");
  }
  else
  {
    u8g2.drawStr(0, 25, "WiFi Setup Idle");
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(0, 40, "Double click to");
    u8g2.drawStr(0, 52, "start WiFi setup");
  }
}

void drawLoudnessBar(float spl)
// Draw the loudness bar
{
  int clampedSPL = constrain((int)round(spl), 30, 180);
  int barWidth = map(clampedSPL, 30, 180, 0, SCREEN_WIDTH - 2);
  u8g2.drawFrame(0, 43, SCREEN_WIDTH, 10);
  u8g2.drawBox(1, 44, barWidth, 8);
}

void page_measure()
{
  int checkButton();
  int buttonState = checkButton();
  if (buttonState == SingleClick)
  {
    currentPage = 0;
    return;
  }
  else if (buttonState == DoubleClick || buttonState == TripleClick)
  {
    currentSPL = 0;
    currentFrequency = 0;
    peakSPL = 0;
    peakFrequency = 0;
    noiseLevel = 0;
    noise = 0;
    memset(splReadings, 0, sizeof(splReadings));
    splIndex = 0;
    recordPeakResetEvent();
    Serial.println("Meter reset");
  }

  char currentDbStr[20];
  char peakDbStr[20];
  char currentHzStr[20];
  char peakHzStr[20];

  snprintf(currentDbStr, sizeof(currentDbStr), "%.1f dB", (float)currentSPL);
  snprintf(peakDbStr, sizeof(peakDbStr), "%.1f dB", (float)peakSPL);
  snprintf(currentHzStr, sizeof(currentHzStr), "%d Hz", currentFrequency);
  snprintf(peakHzStr, sizeof(peakHzStr), "%d Hz", peakFrequency);

  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(0, 10, "Now");
  u8g2.drawStr(64, 10, "Peak");

  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(0, 26, currentDbStr);
  u8g2.drawStr(64, 26, peakDbStr);

  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(0, 38, currentHzStr);
  u8g2.drawStr(64, 38, peakHzStr);
  drawLoudnessBar((float)currentSPL);

  Serial.print("SPL: ");
  Serial.print(currentSPL);
  Serial.print(" dB, Peak: ");
  Serial.print(peakSPL);
  Serial.print(" dB, Freq: ");
  Serial.println(currentFrequency);
}

void setDevicePowerState(bool powerOn)
{
  if (devicePoweredOn == powerOn)
  {
    return;
  }

  blinkStatusLed(STATUS_LED_BLINK_COUNT);
  devicePoweredOn = powerOn;
  currentPage = 0;
  powerButtonHoldStart = 0;

  if (!powerOn)
  {
    stopWiFiForPowerSave();
    currentSPL = 0;
    currentFrequency = 0;
    u8g2.clearBuffer();
    u8g2.sendBuffer();
    u8g2.setPowerSave(1);
  }
  else
  {
    u8g2.setPowerSave(0);
    peakSPL = 0;
    peakFrequency = 0;
    recordPeakResetEvent();
    memset(splReadings, 0, sizeof(splReadings));
    splIndex = 0;
    startBackgroundAutoConnect();
  }

  // Reset button edge tracking to avoid stale click/hold states after a toggle.
  buttonLast = digitalRead(BUTTON_PIN);
  resetButtonClickState();
  savePowerState();
}

void page_power()
{
  int checkButton();
  int buttonState = checkButton();
  if (buttonState == SingleClick)
  {
    currentPage = 0;
    return;
  }

  if (buttonState == TripleClick)
  {
    ESP.restart();
    return;
  }

  if (buttonState == DoubleClick)
  {
    setDevicePowerState(false);
    return;
  }

  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(0, 12, "Power: ON");
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(0, 34, "Double click: OFF");
  u8g2.drawStr(0, 48, "Triple click: Reboot");
}

void page_power_off()
{
  bool pressed = digitalRead(BUTTON_PIN) == LOW;

  if (pressed)
  {
    if (powerButtonHoldStart == 0)
    {
      powerButtonHoldStart = millis();
    }
  }
  else
  {
    powerButtonHoldStart = 0;
  }

  unsigned long heldMs = powerButtonHoldStart == 0 ? 0 : millis() - powerButtonHoldStart;

  if (heldMs >= POWER_ON_HOLD_MS)
  {
    setDevicePowerState(true);
  }
}

void page_format()
{
  char str[] = "Formatting";
  for (int i = 0; i < 8; i++)
  {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr((SCREEN_WIDTH - u8g2.getStrWidth(str)) / 2, 55, str);
    u8g2.drawCircle(64, 32, 10, U8G2_DRAW_ALL);
    u8g2.drawLine(64, 32, 64 + 10 * cos(i * 3.14 / 4), 32 + 10 * sin(i * 3.14 / 4));
    u8g2.sendBuffer();
    delay(250); // Adjust delay for desired spinning speed
  }
  wm.resetSettings(); // Reset WiFiManager settings
  SPIFFS.format();    // Format the SPIFFS filesystem

  ESP.restart(); // Restart the ESP microcontroller
  yield();
}

// Pages
void (*displayPages[8])() = {
    page_config,
    page_measure,
    page_power,
    page_format,
};

void pageMenu()
{
  if (currentPage == 0) // MENU SCREEN
  {
    // Handle button clicks
    int buttonState = checkButton();

    if (buttonState == SingleClick)
    {
      if (currentPage == 0)
      {
        itemSelected = itemSelected + 1; // select next item
        if (itemSelected >= NUM_MENU_ITEMS)
        { // last item was selected, jump to first menu item
          itemSelected = 0;
        }
      }
    }
    else if (buttonState == DoubleClick && currentPage == 0)
    {
      if (itemSelected == 0)
      {
        enterConfigPage();
      }
      else
      {
        currentPage = 1;
      }
      // menu items screen --> sub-page screen
    }

    // Set correct values for the previous and next items
    itemSelPrevious = itemSelected - 1;
    if (itemSelPrevious < 0)
    {
      itemSelPrevious = NUM_MENU_ITEMS - 1;
    } // previous item would be below first = make it the last
    itemSelNext = itemSelected + 1;
    if (itemSelNext >= NUM_MENU_ITEMS)
    {
      itemSelNext = 0;
    } // next item would be after last = make it the first

    // selected item background
    u8g2.drawXBMP(0, 22, 128, 21, bitmap_item_sel_outline);

    // draw previous item as icon + label
    u8g2.setFont(u8g_font_7x14);
    u8g2.drawStr(25, 15, menu_items[itemSelPrevious]);
    u8g2.drawXBMP(4, 2, 16, 16, bitmap_icons[itemSelPrevious]);

    // draw selected item as icon + label in bold font
    u8g2.setFont(u8g_font_7x14B);
    u8g2.drawStr(25, 15 + 20 + 2, menu_items[itemSelected]);
    u8g2.drawXBMP(4, 24, 16, 16, bitmap_icons[itemSelected]);

    // draw next item as icon + label
    u8g2.setFont(u8g_font_7x14);
    u8g2.drawStr(25, 15 + 20 + 20 + 2 + 2, menu_items[itemSelNext]);
    u8g2.drawXBMP(4, 46, 16, 16, bitmap_icons[itemSelNext]);

    // draw scrollbar background
    for (int i = 0; i < SCREEN_HEIGHT; i += 2)
    {
      u8g2.drawPixel(126, i);
    }

    // draw scrollbar handle
    int scrollbarHeight = SCREEN_HEIGHT / NUM_MENU_ITEMS;
    u8g2.drawBox(125, scrollbarHeight * itemSelected, 3, scrollbarHeight);

    // draw logo
    u8g2.drawXBMP(128 - 16 - 4, 64 - 4, 16, 4, bitmap_logo);
  }
  else if (currentPage == 1) // DISPLAY SUB-PAGE
  {
    displayPages[itemSelected](); // run the function corresponding to the selected item
  }
}

void resetSensor()
{
  Wire.beginTransmission(MS5611_ADDR);
  Wire.write(CMD_RESET);
  Wire.endTransmission();
  delay(3);
}

void readCalibrationData()
{
  for (uint8_t i = 0; i < 6; i++)
  {
    Wire.beginTransmission(MS5611_ADDR);
    Wire.write(CMD_PROM_READ + (i * 2));
    Wire.endTransmission();

    Wire.requestFrom(MS5611_ADDR, 2);
    if (Wire.available() == 2)
    {
      calibrationCoefficients[i] = (Wire.read() << 8) | Wire.read();
    }
  }
}

void startConversion(uint8_t cmd)
{
  Wire.beginTransmission(MS5611_ADDR);
  Wire.write(cmd);
  Wire.endTransmission();
}

uint32_t readRawData()
{
  Wire.beginTransmission(MS5611_ADDR);
  Wire.write(CMD_ADC_READ);
  Wire.endTransmission();

  Wire.requestFrom(MS5611_ADDR, 3);

  uint32_t value = 0;
  if (Wire.available() >= 3)
  {
    value = Wire.read() << 16;
    value |= Wire.read() << 8;
    value |= Wire.read();
  }
  return value;
}

double applyMedianFilter(double rawSPL)
{
  splReadings[splIndex] = rawSPL;
  splIndex = (splIndex + 1) % FILTER_SIZE;

  double sortedSPLs[FILTER_SIZE];
  memcpy(sortedSPLs, splReadings, sizeof(splReadings));

  for (int i = 0; i < FILTER_SIZE - 1; i++)
  {
    for (int j = i + 1; j < FILTER_SIZE; j++)
    {
      if (sortedSPLs[i] > sortedSPLs[j])
      {
        double temp = sortedSPLs[i];
        sortedSPLs[i] = sortedSPLs[j];
        sortedSPLs[j] = temp;
      }
    }
  }

  return sortedSPLs[FILTER_SIZE / 2];
}

void detectFrequency(double pressure)
{
  static unsigned long lastSampleTime = 0;
  static unsigned long lastFreqUpdate = 0;
  static unsigned long lastCrossTime = 0;
  static int frequencySamples = 0;
  static double accumulatedFrequency = 0;
  static bool isAboveZero = false;
  static double previousSamples[3] = {0};
  static double displayedFreq = 0;
  static double acEnvelope = 0;

  unsigned long currentMicros = micros();

  if (currentMicros - lastSampleTime < SAMPLE_INTERVAL)
  {
    return;
  }
  lastSampleTime = currentMicros;

  previousSamples[2] = previousSamples[1];
  previousSamples[1] = previousSamples[0];
  previousSamples[0] = pressure - meanPressure;

  double pressureAC = (previousSamples[0] + previousSamples[1] + previousSamples[2]) / 3.0;
  acEnvelope = (acEnvelope * 0.95) + (fabs(pressureAC) * 0.05);
  double dynamicThreshold = max((double)HYSTERESIS_THRESHOLD, acEnvelope * 0.35);

  if (!isAboveZero && pressureAC > dynamicThreshold)
  {
    isAboveZero = true;
    unsigned long now = currentMicros;

    if (lastCrossTime != 0)
    {
      double period = (now - lastCrossTime) / 1000000.0;
      if (period > 0)
      {
        double instantFreq = 1.0 / period;
        if (instantFreq >= MIN_VALID_FREQUENCY && instantFreq <= MAX_VALID_FREQUENCY)
        {
          accumulatedFrequency += instantFreq;
          frequencySamples++;
        }
      }
    }
    lastCrossTime = now;
  }
  else if (isAboveZero && pressureAC < -dynamicThreshold)
  {
    isAboveZero = false;
  }

  if (millis() - lastFreqUpdate >= MEASUREMENT_WINDOW)
  {
    if (frequencySamples > 0)
    {
      double avgFreq = accumulatedFrequency / frequencySamples;
      displayedFreq = (displayedFreq * 0.7) + (round(avgFreq) * 0.3);
      currentFrequency = round(displayedFreq);

      if (currentFrequency >= MIN_VALID_FREQUENCY && currentFrequency <= MAX_VALID_FREQUENCY && currentFrequency > peakFrequency)
      {
        peakFrequency = currentFrequency;
      }
    }
    else
    {
      currentFrequency = 0;
    }

    accumulatedFrequency = 0;
    frequencySamples = 0;
    lastFreqUpdate = millis();
  }
}

void calculateSPL()
{
  static double minPressure = 1e9;
  static double maxPressure = -1e9;
  static unsigned long lastResetTime = 0;
  static double filteredSPL = 0;

  startConversion(CMD_CONVERT_D1);
  delayMicroseconds(4540);
  rawPressure = readRawData();

  int64_t OFF = ((int64_t)calibrationCoefficients[1] << 16);
  int64_t SENS = ((int64_t)calibrationCoefficients[0] << 15);
  double pressure = (((rawPressure * SENS) >> 21) - OFF) / 32768.0;

  meanPressure = (meanPressure * 0.98) + (pressure * 0.02);

  minPressure = min(minPressure, pressure);
  maxPressure = max(maxPressure, pressure);

  if (millis() - lastResetTime > 100)
  {
    double pressureAmplitude = (maxPressure - minPressure) / 2.0;
    if (pressureAmplitude > 0)
    {
      double rawSPL = 20 * log10(pressureAmplitude / P0);
      double medianSPL = applyMedianFilter(rawSPL);
      filteredSPL = (0.8 * filteredSPL) + (0.2 * medianSPL);
      currentSPL = max(0.0, filteredSPL);
      noiseLevel = (float)currentSPL;

      if (currentSPL > peakSPL)
      {
        peakSPL = currentSPL;
      }
    }

    minPressure = 1e9;
    maxPressure = -1e9;
    lastResetTime = millis();
  }

  detectFrequency(pressure);
}

void buildWmInputs(wmInput *wmInputs, int size)
// Build WiFiManager custom inputs
{
  // Loop through wmInputs and create parameters
  for (int i = 0; i < size; i++)
  {
    if (wmInputs[i].type == STRING)
    {
      wmInputs[i].param = new WiFiManagerParameter(wmInputs[i].key, wmInputs[i].text, wmInputs[i].textValue, wmInputs[i].max);
    }
    else if (wmInputs[i].type == INT || wmInputs[i].type == FLOAT)
    {
      char convertedValue[10];
      sprintf(convertedValue, "%d", wmInputs[i].intValue);

      wmInputs[i].param = new WiFiManagerParameter(wmInputs[i].key, wmInputs[i].text, convertedValue, wmInputs[i].max);
    }
    wm.addParameter(wmInputs[i].param);
  }
}

void updateWmInputs(wmInput *wmInputs, int size)
// Update WiFiManager custom inputs
{
  for (int i = 0; i < size; i++)
  {
    WiFiManagerParameter *param = wmInputs[i].param;
    if (wmInputs[i].type == STRING)
    {
      wmInputs[i].textValue = strdup(param->getValue());
    }
    else if (wmInputs[i].type == INT || wmInputs[i].type == FLOAT)
    {
      wmInputs[i].intValue = atof(param->getValue());
    }
  }
}

void *getWmInputValue(wmInput *wmInputs, int size, const char *key, InputType type)
// Gets a value from wmInputs based on the specified type
{
  for (int i = 0; i < size; i++)
  {
    if (strcmp(wmInputs[i].key, key) == 0)
    {
      switch (type)
      {
      case STRING:
        return wmInputs[i].textValue;
      case INT:
      case FLOAT:
        return &wmInputs[i].intValue;
      default:
        return nullptr;
      }
    }
  }
  return nullptr;
}

void saveConfigFile(wmInput *wmInputs, int size)
// Save Config in JSON format
{
  Serial.println(F("Saving configuration..."));

  // Create a JSON document
  StaticJsonDocument<512> json;

  // Add values to JSON document
  for (int i = 0; i < size; i++)
  {
    if (wmInputs[i].type == STRING)
    {
      json[wmInputs[i].key] = wmInputs[i].textValue;
    }
    else if (wmInputs[i].type == INT || wmInputs[i].type == FLOAT)
    {
      json[wmInputs[i].key] = wmInputs[i].intValue;
    }
  }

  // Open config file
  File configFile = SPIFFS.open(JSON_CONFIG_FILE, "w");
  if (!configFile)
  {
    // Error, file did not open
    Serial.println("failed to open config file for writing");
  }

  // Serialize JSON data to write to file
  serializeJsonPretty(json, Serial);
  if (serializeJson(json, configFile) == 0)
  {
    // Error writing file
    Serial.println(F("Failed to write to file"));
  }
  // Close file
  configFile.close();
}

bool loadConfigFile(wmInput *wmInputs, int size)
// Load existing configuration file
{
  // Uncomment if we need to format filesystem
  // SPIFFS.format();

  // Read configuration from FS json
  Serial.println("Mounting File System...");

  // May need to make it begin(true) first time you are using SPIFFS
  if (SPIFFS.begin(false) || SPIFFS.begin(true))
  {
    Serial.println("mounted file system");
    if (SPIFFS.exists(JSON_CONFIG_FILE))
    {
      // The file exists, reading and loading
      Serial.println("reading config file");
      File configFile = SPIFFS.open(JSON_CONFIG_FILE, "r");
      if (configFile)
      {
        Serial.println("Opened configuration file");
        StaticJsonDocument<512> json;
        DeserializationError error = deserializeJson(json, configFile);
        serializeJsonPretty(json, Serial);
        if (!error)
        {
          Serial.println("Parsing JSON");

          // Copy values from JSON to variables
          for (int i = 0; i < size; i++)
          {
            if (wmInputs[i].type == STRING)
            {
              wmInputs[i].textValue = strdup(json[wmInputs[i].key]);
            }
            else if (wmInputs[i].type == INT || wmInputs[i].type == FLOAT)
            {
              wmInputs[i].intValue = json[wmInputs[i].key].as<int>();
            }
          }

          return true;
        }
        else
        {
          // Error loading JSON data
          Serial.println("Failed to load json config");
        }
      }
    }
  }
  else
  {
    // Error mounting file system
    Serial.println("Failed to mount FS");
  }

  return false;
}

void savePowerState()
{
  StaticJsonDocument<64> json;
  json["powerOn"] = devicePoweredOn;

  File stateFile = SPIFFS.open(POWER_STATE_FILE, "w");
  if (!stateFile)
  {
    Serial.println("Failed to open power state file for writing");
    return;
  }

  if (serializeJson(json, stateFile) == 0)
  {
    Serial.println("Failed to write power state file");
  }
  stateFile.close();
}

bool loadPowerState()
{
  if (!SPIFFS.exists(POWER_STATE_FILE))
  {
    return false;
  }

  File stateFile = SPIFFS.open(POWER_STATE_FILE, "r");
  if (!stateFile)
  {
    return false;
  }

  StaticJsonDocument<64> json;
  DeserializationError error = deserializeJson(json, stateFile);
  stateFile.close();

  if (error || !json.containsKey("powerOn"))
  {
    return false;
  }

  devicePoweredOn = json["powerOn"].as<bool>();
  return true;
}

void saveConfigCallback()
// Callback notifying us of the need to save configuration
{
  Serial.println("[CALLBACK] saveConfigCallback fired");
  shouldSaveConfig = true;
}

void saveParamsCallback()
{
  if (shouldSaveConfig)
  {
    updateWmInputs(wmInputs, wmInputsSize);
    saveConfigFile(wmInputs, wmInputsSize);
  }
}

void connectCallback(int failed)
// Called when trying to connect to WiFi
{
  if (failed == 1)
  {
    Serial.println("Failed to connect to WiFi and hit timeout");
    Serial.println("Double click Config to retry setup");
    return;
  }
  Serial.println("");

  if (WiFi.status() == WL_CONNECTED)
  {
    Serial.println("WiFi connected");
    Serial.print("SSID: ");
    Serial.println(WiFi.SSID());
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
  }
  else
  {
    Serial.println("WiFi not connected");
    Serial.println("Entered Configuration Mode");
    Serial.println("SSID: ");
    Serial.println(wm.getConfigPortalSSID());
    Serial.println("Config IP Address: ");
    Serial.println(WiFi.softAPIP());
  }
  Serial.println("");
}

void configModeCallback(WiFiManager *myWiFiManager)
// Called when config mode launched
{
  Serial.println("");
  Serial.println("WiFi not connected");
  Serial.println("Entered Configuration Mode");
  Serial.println("SSID: ");
  Serial.println(myWiFiManager->getConfigPortalSSID());
  Serial.println("Config IP Address: ");
  Serial.println(WiFi.softAPIP());
  Serial.println("");
}

// ***** Setup and Loop ***** //

void setup()
{
#if STATUS_LED_PRESENT
  // Setup status LED and keep it on for a short boot indication.
  pinMode(STATUS_LED_PIN, OUTPUT);
  unsigned long bootLedStartMs = millis();
  setStatusLed(true);
#endif

  // Setup button
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  buttonLast = digitalRead(BUTTON_PIN);
  resetButtonClickState();

  Wire.begin();

  // Check for saved configuration
  bool spiffsSetup = loadConfigFile(wmInputs, wmInputsSize);
  if (!spiffsSetup)
  {
    Serial.println(F("No saved config file found, using defaults"));
  }

  if (!loadPowerState())
  {
    savePowerState();
  }

  // Setup OLED
  u8g2.setColorIndex(1); // set the color to white
  u8g2.begin();
  u8g2.setBitmapMode(1);
  u8g2.clearBuffer();
  page_intro();
  u8g2.sendBuffer();
  delay(2000);

#if STATUS_LED_PRESENT
  unsigned long bootLedElapsedMs = millis() - bootLedStartMs;
  if (bootLedElapsedMs < STATUS_LED_BOOT_ON_MS)
  {
    delay(STATUS_LED_BOOT_ON_MS - bootLedElapsedMs);
  }
  setStatusLed(false);
#endif

  // Setup Serial monitor
  Serial.begin(115200);
  delay(10);

  // Reset settings (only for development)
  if (DEVELOPMENT_MODE)
  {
    wm.resetSettings();
  }

  // Dark mode
  wm.setDarkMode(true);

  // Set config save notify callback
  wm.setSaveConfigCallback(saveConfigCallback);

  // Set custom parameters save callback
  wm.setSaveParamsCallback(saveParamsCallback);

  // Set callback that gets called when connecting to previous WiFi fails, and enters Access Point mode
  wm.setAPCallback(configModeCallback);

  // Custom elements
  buildWmInputs(wmInputs, wmInputsSize);

  if (!devicePoweredOn)
  {
    stopWiFiForPowerSave();
  }

  if (devicePoweredOn)
  {
    u8g2.setPowerSave(0);
    startBackgroundAutoConnect();
  }
  else
  {
    u8g2.clearBuffer();
    u8g2.sendBuffer();
    u8g2.setPowerSave(1);
  }

  Serial.println("WiFi setup is manual. Open Config tab and double click to start setup.");

  // Update and display user config values
  updateWmInputs(wmInputs, wmInputsSize);
  for (int i = 0; i < wmInputsSize; i++)
  {
    if (wmInputs[i].type == STRING)
    {
      Serial.print(wmInputs[i].key);
      Serial.print(": ");
      Serial.println(wmInputs[i].textValue);
    }
    else if (wmInputs[i].type == INT || wmInputs[i].type == FLOAT)
    {
      Serial.print(wmInputs[i].key);
      Serial.print(": ");
      Serial.println(wmInputs[i].intValue);
    }
  }

  resetSensor();
  readCalibrationData();
  Serial.println("MS5611 sensor initialized.");
}

void loop()
{
  updateBackgroundAutoConnect();
  updateDashboardServerState();

  if (dashboardServerRunning)
  {
#if DASHBOARD_SERVER_AVAILABLE
    dashboardServer.handleClient();
#endif
  }

  if (devicePoweredOn && wifiSetupActive)
  {
    wm.process();

    if (WiFi.status() == WL_CONNECTED)
    {
      wifiSetupActive = false;
      wifiSetupStartedAt = 0;
      wifiSetupFinalizePending = true;
      wifiSetupFinalizeAt = millis();
      updateWmInputs(wmInputs, wmInputsSize);
      setWiFiSetupMessage("Setup complete");
      connectCallback(0);
      updateConfigPageState();
    }
    else if ((millis() - wifiSetupStartedAt) > WIFI_SETUP_TIMEOUT_MS)
    {
      cancelWiFiSetup(false);
      setWiFiSetupMessage("Setup timeout");
      connectCallback(1);
    }
  }

  if (wifiSetupFinalizePending && (millis() - wifiSetupFinalizeAt) >= WIFI_SETUP_FINALIZE_DELAY_MS)
  {
    finalizeWiFiSetup();
  }

  if (devicePoweredOn)
  {
    if (!wifiSetupActive)
    {
      calculateSPL();
      noise = noiseLevel;
    }
    else
    {
      noise = 0;
    }

    u8g2.clearBuffer(); // clear buffer for storing display content in RAM
    pageMenu();         // draw the menu screen
    u8g2.sendBuffer();  // send buffer from RAM to display controller
  }
  else
  {
    noise = 0;
    page_power_off();
    delay(20);
  }
}
