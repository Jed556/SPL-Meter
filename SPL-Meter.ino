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

// MS5611 pressure sensor configuration
#define MS5611_ADDR 0x77
#define CMD_RESET 0x1E
#define CMD_PROM_READ 0xA2
#define CMD_CONVERT_D1 0x44
#define CMD_ADC_READ 0x00

// SPL measurement constants
#define MIN_VALID_FREQUENCY 10
#define MAX_VALID_FREQUENCY 100
#define MEASUREMENT_WINDOW 200
#define HYSTERESIS_THRESHOLD 0.15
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

// Variables to hold data from custom textboxes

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
    {"apSsid", "SPL-Meter", 0, "Access Point SSID", STRING, 50, nullptr},
    {"apPass", "password", 0, "Access Point Password", STRING, 50, nullptr},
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
double splReadings[FILTER_SIZE] = {0};
int splIndex = 0;

// Define Variables for Double Click Detection
byte buttonLast;
enum
{
  None,
  SingleClick,
  DoubleClick
};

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

// ***** Function Prototypes ***** //

int checkButton(void)
// Check button presses
{
  static unsigned long msecLast;
  unsigned long msec = millis();

  if (msecLast && (msec - msecLast) > BUTTON_TIMEOUT)
  {
    msecLast = 0;
    return SingleClick;
  }

  byte button = digitalRead(BUTTON_PIN);
  if (buttonLast != button)
  {
    buttonLast = button;
    delay(BUTTON_DEBOUNCE); // **** debounce

    if (LOW == button)
    { // press
      if (msecLast)
      { // 2nd press
        msecLast = 0;
        return DoubleClick;
      }
      else
        msecLast = 0 == msec ? 1 : msec;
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
    {"Reboot"},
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

void page_config()
{
  int checkButton();
  if (checkButton() == DoubleClick)
  {
    currentPage = 0;
  }

  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.setFont(u8g2_font_ncenB08_tr);
  if (WiFi.status() == WL_CONNECTED)
  {
    u8g2.drawStr(0, 10, "Connected");
    u8g2.drawStr(0, 30, WiFi.SSID().c_str());
    u8g2.drawStr(0, 50, WiFi.localIP().toString().c_str());
  }
  else
  {
    u8g2.drawStr(0, 10, "Not Connected");
    u8g2.drawStr(0, 30, (const char *)getWmInputValue(wmInputs, wmInputsSize, "apSsid", STRING));
    u8g2.drawStr(0, 50, WiFi.softAPIP().toString().c_str());
  }
}

void drawLoudnessBar(float spl)
// Draw the loudness bar
{
  int clampedSPL = constrain((int)round(spl), 30, 120);
  int barWidth = map(clampedSPL, 30, 120, 0, SCREEN_WIDTH - 2);
  u8g2.drawFrame(0, 40, SCREEN_WIDTH, 10);
  u8g2.drawBox(1, 41, barWidth, 8);
}

void page_measure()
{
  int checkButton();
  if (checkButton() == DoubleClick)
  {
    currentPage = 0;
  }

  char currentStr[20];
  char peakStr[20];
  char freqStr[20];

  snprintf(currentStr, sizeof(currentStr), "%.1f dB", (float)currentSPL);
  snprintf(peakStr, sizeof(peakStr), "%.1f dB", (float)peakSPL);
  snprintf(freqStr, sizeof(freqStr), "%d Hz", currentFrequency);

  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(0, 10, "SPL Meter");
  u8g2.drawStr(0, 25, "Now:");
  u8g2.drawStr(40, 25, currentStr);
  u8g2.drawStr(0, 35, "Peak:");
  u8g2.drawStr(40, 35, peakStr);
  u8g2.drawStr(0, 61, freqStr);
  drawLoudnessBar((float)currentSPL);

  Serial.print("SPL: ");
  Serial.print(currentSPL);
  Serial.print(" dB, Peak: ");
  Serial.print(peakSPL);
  Serial.print(" dB, Freq: ");
  Serial.println(currentFrequency);
}

void page_reboot()
{
  char str[] = "Rebooting";
  for (int i = 0; i < 8; i++)
  {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr((SCREEN_WIDTH - u8g2.getStrWidth(str)) / 2, 55, str);
    u8g2.drawCircle(64, 32, 10, U8G2_DRAW_ALL);
    u8g2.drawLine(64, 32, 64 + 10 * cos(i * 3.14 / 4), 32 + 10 * sin(i * 3.14 / 4));
    u8g2.sendBuffer();
    delay(250); // Adjust delay for desired spinning speed
    yield();
  }
  ESP.restart(); // Restart the ESP microcontroller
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
    page_reboot,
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
      currentPage = 1;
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

  if (!isAboveZero && pressureAC > HYSTERESIS_THRESHOLD)
  {
    isAboveZero = true;
    unsigned long now = currentMicros;

    if (lastCrossTime != 0)
    {
      double period = (now - lastCrossTime) / 1000000.0;
      if (period > 0)
      {
        double instantFreq = 1.0 / (2 * period);
        if (instantFreq >= MIN_VALID_FREQUENCY && instantFreq <= MAX_VALID_FREQUENCY)
        {
          accumulatedFrequency += instantFreq;
          frequencySamples++;
        }
      }
    }
    lastCrossTime = now;
  }
  else if (isAboveZero && pressureAC < -HYSTERESIS_THRESHOLD)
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

      if (currentSPL > peakSPL && currentFrequency >= MIN_VALID_FREQUENCY && currentFrequency <= MAX_VALID_FREQUENCY)
      {
        peakSPL = currentSPL;
        peakFrequency = currentFrequency;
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

void connectCallback(int failed = 0)
// Called when trying to connect to WiFi
{
  u8g2.clearBuffer();
  page_config();
  u8g2.sendBuffer();

  if (failed == 1)
  {
    Serial.println("Failed to connect to WiFi and hit timeout");
    delay(3000);
    ESP.restart(); // Reset on failure
    delay(5000);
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
  // Change to true when testing to force run configuration
  bool forceConfig = DEVELOPMENT_MODE;

  // Setup button
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin();

  // Check for saved configuration
  bool spiffsSetup = loadConfigFile(wmInputs, wmInputsSize);
  if (!spiffsSetup)
  {
    Serial.println(F("Forcing config mode as there is no saved config"));
    forceConfig = true;
  }

  WiFi.mode(WIFI_STA); // Explicitly set WiFi mode

  // Setup OLED
  u8g2.setColorIndex(1); // set the color to white
  u8g2.begin();
  u8g2.setBitmapMode(1);
  u8g2.clearBuffer();
  page_intro();
  u8g2.sendBuffer();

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

  if (forceConfig) // Run configuration is needed
  {
    if (!wm.startConfigPortal((const char *)getWmInputValue(wmInputs, wmInputsSize, "apSsid", STRING), (const char *)getWmInputValue(wmInputs, wmInputsSize, "apPass", STRING)))
    {
      connectCallback(1);
    }
  }
  else
  {
    if (!wm.autoConnect((const char *)getWmInputValue(wmInputs, wmInputsSize, "apSsid", STRING), (const char *)getWmInputValue(wmInputs, wmInputsSize, "apPass", STRING)))
    {
      connectCallback(1);
    }
  }

  connectCallback();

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
  calculateSPL();
  noise = noiseLevel;

  u8g2.clearBuffer(); // clear buffer for storing display content in RAM

  pageMenu(); // draw the menu screen

  u8g2.sendBuffer(); // send buffer from RAM to display controller
}
