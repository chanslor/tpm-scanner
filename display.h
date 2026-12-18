/*
 * Display Rendering
 *
 * Handles all display output for TFT (ILI9488 480x320) and OLED (SSD1306 128x64).
 * Provides three display modes: Scatter Plot, Sensor List, and Statistics.
 */

#ifndef DISPLAY_H
#define DISPLAY_H

#include <Arduino.h>
#include "tpms_decoders.h"

// Display options - uncomment ONE in main .ino file:
// #define USE_OLED_DISPLAY   // 0.96" I2C OLED (SSD1306 128x64)
// #define USE_TFT_DISPLAY    // 3.5" SPI TFT (ILI9488 480x320)

#ifdef USE_TFT_DISPLAY
#include <TFT_eSPI.h>
#endif

#ifdef USE_OLED_DISPLAY
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#endif

// ============================================================================
// Display Configuration
// ============================================================================

// OLED Display pins (I2C)
#define OLED_SDA     4
#define OLED_SCL     22
#define OLED_RESET   -1
#define OLED_ADDRESS 0x3C

// TFT Display pins (HSPI)
#define TFT_BL_PIN   22    // Backlight (GPIO 22)

// Screen dimensions
#define SCREEN_WIDTH  480
#define SCREEN_HEIGHT 320
#define HEADER_HEIGHT 40
#define SENSOR_ROW_HEIGHT 55
#define MAX_VISIBLE_SENSORS 5

// Colors (RGB565)
#define COLOR_BG            0x0000    // Black
#define COLOR_HEADER_BG     0x000F    // Dark blue
#define COLOR_TEXT          0xFFFF    // White
#define COLOR_PRESSURE_OK   0x07E0    // Green - normal pressure
#define COLOR_PRESSURE_LOW  0xF800    // Red - low pressure
#define COLOR_PRESSURE_HIGH 0xFFE0    // Yellow - high pressure
#define COLOR_TEMP_NORMAL   0x07E0    // Green
#define COLOR_TEMP_HOT      0xF800    // Red
#define COLOR_RSSI_HIGH     0x07E0    // Green - strong signal
#define COLOR_RSSI_MED      0xFFE0    // Yellow - medium signal
#define COLOR_RSSI_LOW      0xF800    // Red - weak signal
#define COLOR_DIVIDER       0x3186    // Dark gray
#define COLOR_FREQ_315      0x07FF    // Cyan - 315 MHz
#define COLOR_NEW_SENSOR    0xFFE0    // Yellow - newly detected

// ----------------------------------------------------------------------------
// UI style (TFT only)
//   Default: modern look (FreeSans fonts, dark header, stats row, scaled plot).
//   Uncomment UI_STYLE_CLASSIC to restore the original look.
// ----------------------------------------------------------------------------
// #define UI_STYLE_CLASSIC

// Modern palette (RGB565)
#define M_BG          0x0000    // Black
#define M_HEADER_BG   0x1905    // Charcoal
#define M_GRID        0x2125    // Faint gridlines
#define M_DIVIDER     0x2966    // Section dividers
#define M_AXIS        0x6BB0    // Axis + ticks
#define M_LABEL       0x8CB4    // Grey labels
#define M_DIM         0x4A69    // Inactive tab text
#define M_TEXT        0xE75D    // Off-white text
#define M_ACCENT      0x5DFC    // Sky blue (frequency)
#define M_BAND        0x0943    // Normal-pressure band fill
#define M_GREEN       0x4E4F    // Normal pressure
#define M_AMBER       0xF5A7    // Slightly off
#define M_RED         0xEACA    // Far off

// Normal tire pressure band (shaded on the plot, green dots)
#define BAND_PSI_LO   30
#define BAND_PSI_HI   36

// Modern layout
#define M_HEADER_H    28
#define M_STATS_DIV_Y 82        // Divider under the stats row
#define MP_TOP        84        // Top of plot region
#define MP_X0         44        // X centre of first PSI bin
#define MP_X_SPAN     420       // X distance first..last bin centre
#define MP_YAXIS_X    34        // Y axis line
#define MP_RIGHT      472       // Right end of X axis
#define MP_AXIS_Y     272       // X axis line
#define MP_DOT_H      5         // Dot height
#define MP_PITCH_Y    7         // Vertical dot pitch (5px dot + 2px gap)
#define MP_ROWS       26        // Dot rows available
#define MP_HIGHLIGHT_MS 30000   // Highlight newest reading for 30s
#define M_LIST_ROWS   5
#define M_LIST_Y0     58
#define M_LIST_ROW_H  46

// Display modes
#define DISPLAY_MODE_SCATTER  0   // PSI scatter plot (default)
#define DISPLAY_MODE_SENSORS  1   // Sensor list with details
#define DISPLAY_MODE_STATS    2   // Statistics screen
#define DISPLAY_MODE_COUNT    3   // Total number of modes

// ============================================================================
// Display Manager Class
// ============================================================================

class DisplayManager {
public:
#ifdef USE_TFT_DISPLAY
  DisplayManager() : displayMode(DISPLAY_MODE_SCATTER), scrollOffset(0),
                     lastSensorCount(-1), needsFullRedraw(true) {}
#elif defined(USE_OLED_DISPLAY)
  DisplayManager() : oled(128, 64, &Wire, OLED_RESET),
                     displayMode(DISPLAY_MODE_SCATTER), scrollOffset(0),
                     lastSensorCount(-1), needsFullRedraw(true) {}
#else
  DisplayManager() : displayMode(DISPLAY_MODE_SCATTER), scrollOffset(0),
                     lastSensorCount(-1), needsFullRedraw(true) {}
#endif

  // Initialize display hardware
  void init() {
#ifdef USE_TFT_DISPLAY
    // Initialize backlight pin
    pinMode(TFT_BL_PIN, OUTPUT);
    digitalWrite(TFT_BL_PIN, HIGH);  // Turn on backlight

    tft.init();
    tft.setRotation(1);  // Landscape (480x320)
    tft.fillScreen(COLOR_BG);
    Serial.println("TFT Display initialized (480x320) on HSPI");
    Serial.println("TFT pins: MISO=12, MOSI=13, SCLK=14, CS=15, DC=2, RST=4, BL=22");
    Serial.println("Press BOOT button (GPIO 0) to cycle display modes");

#elif defined(USE_OLED_DISPLAY)
    // Initialize I2C with custom pins
    Serial.printf("OLED pins: SDA=GPIO%d, SCL=GPIO%d\n", OLED_SDA, OLED_SCL);
    Wire.begin(OLED_SDA, OLED_SCL);

    // Scan for I2C devices
    Serial.println("Scanning I2C bus...");
    for (uint8_t addr = 0x01; addr < 0x7F; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        Serial.printf("  I2C device found at 0x%02X\n", addr);
      }
    }

    // Initialize OLED with Adafruit library
    if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
      Serial.println("ERROR: SSD1306 allocation failed!");
    } else {
      oled.clearDisplay();
      oled.setTextSize(1);
      oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(0, 0);
      oled.println("TPMS Scanner");
      oled.println("Initializing...");
      oled.display();
      Serial.println("OLED Display initialized (128x64)");
    }

#else
    Serial.println("Running in Serial-only mode (no display)");
#endif
  }

  // Show splash screen
  void showSplash() {
#ifdef USE_TFT_DISPLAY
    tft.fillScreen(COLOR_BG);
    tft.setTextColor(COLOR_TEXT);
    tft.setTextSize(3);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("TPMS Scanner", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 - 40);
    tft.setTextSize(2);
    tft.drawString("CC1101 + ESP32", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2);
    tft.setTextSize(1);
    tft.drawString("Initializing radio module...", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 + 40);

#elif defined(USE_OLED_DISPLAY)
    oled.clearDisplay();
    oled.setTextSize(2);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(10, 0);
    oled.println("TPMS");
    oled.setCursor(10, 18);
    oled.println("Scanner");
    oled.setTextSize(1);
    oled.setCursor(15, 40);
    oled.println("CC1101 + ESP32");
    oled.setCursor(15, 52);
    oled.println("Initializing...");
    oled.display();
#endif
  }

  // Show init success message
  void showInitSuccess() {
#ifdef USE_TFT_DISPLAY
    tft.setTextColor(COLOR_PRESSURE_OK);
    tft.drawString("CC1101 OK!", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 + 60);

#elif defined(USE_OLED_DISPLAY)
    oled.clearDisplay();
    oled.setTextSize(2);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(15, 10);
    oled.println("CC1101 OK!");
    oled.setTextSize(1);
    oled.setCursor(15, 40);
    oled.println("Starting scan...");
    oled.display();
#endif
  }

  // Show init failure message
  void showInitFailed() {
#ifdef USE_TFT_DISPLAY
    tft.setTextColor(COLOR_PRESSURE_LOW);
    tft.drawString("CC1101 INIT FAILED!", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 + 60);
    tft.drawString("Check wiring connections", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 + 80);

#elif defined(USE_OLED_DISPLAY)
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0);
    oled.println("CC1101 FAILED!");
    oled.println();
    oled.println("Check wiring:");
    oled.println("VCC=3.3V GND=GND");
    oled.println("CS=D5 SCK=D18");
    oled.println("MOSI=D23 MISO=D19");
    oled.display();
#endif
  }

  // Clear screen for main display
  void clearForMain() {
#ifdef USE_TFT_DISPLAY
    tft.fillScreen(COLOR_BG);
#endif
  }

  // Main draw function
  void draw(TPMSDecoder& decoder, unsigned long totalPackets, unsigned long startTime,
            uint16_t frequency, bool scanning, int8_t currentRSSI) {
#if defined(USE_TFT_DISPLAY) && !defined(UI_STYLE_CLASSIC)
    drawModern(decoder, totalPackets, startTime, frequency, scanning, currentRSSI);

#elif defined(USE_TFT_DISPLAY)
    // Only do full clear when sensor count changes or on first draw
    bool sensorCountChanged = (decoder.getSensorCount() != lastSensorCount);

    drawHeader(decoder.getSensorCount(), totalPackets, startTime, frequency, scanning);

    // Only clear sensor area when needed (reduces flicker)
    if (needsFullRedraw || sensorCountChanged) {
      tft.fillRect(0, HEADER_HEIGHT, SCREEN_WIDTH, SCREEN_HEIGHT - HEADER_HEIGHT, COLOR_BG);
      lastSensorCount = decoder.getSensorCount();
      needsFullRedraw = false;
    }

    // Draw the appropriate screen based on display mode
    switch (displayMode) {
      case DISPLAY_MODE_SCATTER:
        drawScatterPlotTFT(decoder);
        break;
      case DISPLAY_MODE_SENSORS:
        drawSensorListTFT(decoder);
        break;
      case DISPLAY_MODE_STATS:
        drawStatsScreenTFT(decoder, totalPackets, startTime, currentRSSI);
        break;
    }

#elif defined(USE_OLED_DISPLAY)
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);

    switch (displayMode) {
      case DISPLAY_MODE_SCATTER:
        drawScatterPlotOLED(decoder);
        break;
      case DISPLAY_MODE_SENSORS:
        drawSensorListOLED(decoder);
        break;
      case DISPLAY_MODE_STATS:
        drawStatsScreenOLED(decoder, totalPackets, startTime, currentRSSI);
        break;
    }

    oled.display();

#else
    // Serial-only mode: print status periodically
    static unsigned long lastSerialPrint = 0;
    if (millis() - lastSerialPrint > 2000) {
      lastSerialPrint = millis();
      Serial.printf("\n=== TPMS Scanner Status [%d MHz] ===\n", frequency);
      Serial.printf("Packets: %lu | Sensors: %d | Uptime: %s\n",
                    totalPackets, decoder.getSensorCount(),
                    formatTime(millis() - startTime).c_str());

      if (decoder.getSensorCount() > 0) {
        Serial.println("─────────────────────────────────────────────────────");
        TPMSSensor* sensors = decoder.getSensors();
        for (int i = 0; i < decoder.getSensorCount(); i++) {
          Serial.printf("ID: %08X | %.1f PSI (%.0f kPa) | %.0fC | %ddBm | %s\n",
                        sensors[i].id, sensors[i].pressure_psi, sensors[i].pressure_kpa,
                        sensors[i].temperature_c, sensors[i].rssi, sensors[i].protocol.c_str());
        }
      }
    }
#endif
  }

  // Cycle to next display mode
  void nextMode() {
    displayMode = (displayMode + 1) % DISPLAY_MODE_COUNT;
    needsFullRedraw = true;

    const char* modeNames[] = {"Scatter Plot", "Sensor List", "Statistics"};
    Serial.printf("[MODE] Display mode: %s\n", modeNames[displayMode]);
  }

  uint8_t getMode() const { return displayMode; }
  void forceRedraw() { needsFullRedraw = true; }

private:
#ifdef USE_TFT_DISPLAY
  TFT_eSPI tft;

  // Modern UI caches (only repaint what changed -> no flicker)
  uint8_t m_dots[PSI_BINS];
  int m_hlBin;
  int m_scale;
  bool m_waiting;
  String m_tile[6];
  String m_row[M_LIST_ROWS];
  String m_uptime;
  String m_footer;
  int m_listCount;
#endif

#ifdef USE_OLED_DISPLAY
  Adafruit_SSD1306 oled;
#endif

  uint8_t displayMode;
  int scrollOffset;
  int lastSensorCount;
  bool needsFullRedraw;

  // ============================================================================
  // Helper Functions
  // ============================================================================

  String formatTime(unsigned long ms) {
    unsigned long seconds = ms / 1000;
    unsigned long minutes = seconds / 60;
    unsigned long hours = minutes / 60;

    char buf[16];
    if (hours > 0) {
      sprintf(buf, "%luh%lum", hours, minutes % 60);
    } else if (minutes > 0) {
      sprintf(buf, "%lum%lus", minutes, seconds % 60);
    } else {
      sprintf(buf, "%lus", seconds);
    }
    return String(buf);
  }

  uint16_t getPressureColor(float psi) {
    if (psi < 25) return COLOR_PRESSURE_LOW;    // Too low
    if (psi > 38) return COLOR_PRESSURE_HIGH;   // Too high
    return COLOR_PRESSURE_OK;                    // Normal
  }

  uint16_t getTempColor(float temp) {
    if (temp > 60) return COLOR_TEMP_HOT;       // Hot tire
    return COLOR_TEMP_NORMAL;
  }

#ifdef USE_TFT_DISPLAY
  // ============================================================================
  // TFT Display Functions (480x320)
  // ============================================================================

  void drawHeader(int sensorCount, unsigned long totalPackets, unsigned long startTime,
                  uint16_t frequency, bool scanning) {
    // Header background
    tft.fillRect(0, 0, SCREEN_WIDTH, HEADER_HEIGHT, COLOR_HEADER_BG);

    // Title
    tft.setTextColor(COLOR_TEXT);
    tft.setTextSize(2);
    tft.setTextDatum(ML_DATUM);
    tft.drawString("TPMS Scanner", 10, HEADER_HEIGHT / 2 - 5);

    // Current frequency indicator
    uint16_t freqColor = COLOR_FREQ_315;  // 315 MHz only
    tft.setTextColor(freqColor);
    tft.setTextSize(1);
    char freqStr[20];
    sprintf(freqStr, "%d MHz", frequency);
    tft.drawString(freqStr, 170, HEADER_HEIGHT / 2 - 8);

    // Scanning indicator
    if (scanning) {
      static unsigned long lastBlink = 0;
      static bool blinkState = false;
      if (millis() - lastBlink > 500) {
        blinkState = !blinkState;
        lastBlink = millis();
      }
      if (blinkState) {
        tft.fillCircle(160, HEADER_HEIGHT / 2 + 5, 4, COLOR_PRESSURE_OK);
      }
    }

    // Sensor count
    tft.setTextColor(COLOR_TEXT);
    char countStr[20];
    sprintf(countStr, "Sensors: %d", sensorCount);
    tft.drawString(countStr, 170, HEADER_HEIGHT / 2 + 8);

    // Statistics
    tft.setTextDatum(MR_DATUM);
    char statsStr[30];
    sprintf(statsStr, "Pkts: %lu", totalPackets);
    tft.drawString(statsStr, SCREEN_WIDTH - 10, HEADER_HEIGHT / 2 - 8);

    // Uptime
    String uptime = formatTime(millis() - startTime);
    tft.drawString(uptime.c_str(), SCREEN_WIDTH - 10, HEADER_HEIGHT / 2 + 8);
  }

  void drawScatterPlotTFT(TPMSDecoder& decoder) {
    #define TFT_GRAPH_LEFT 40
    #define TFT_GRAPH_RIGHT 460
    #define TFT_GRAPH_TOP (HEADER_HEIGHT + 20)
    #define TFT_GRAPH_BOTTOM 280
    #define TFT_GRAPH_WIDTH (TFT_GRAPH_RIGHT - TFT_GRAPH_LEFT)
    #define TFT_GRAPH_HEIGHT (TFT_GRAPH_BOTTOM - TFT_GRAPH_TOP)

    // Stats at top
    tft.setTextColor(TFT_YELLOW, COLOR_BG);
    tft.setTextSize(3);
    tft.setTextDatum(TL_DATUM);
    tft.drawString(String(decoder.getUniqueSensors()) + " sensors", 20, HEADER_HEIGHT + 5);

    tft.setTextDatum(TR_DATUM);
    tft.drawString(String(decoder.getValidPackets()) + " readings", SCREEN_WIDTH - 20, HEADER_HEIGHT + 5);

    // Draw axes
    tft.drawFastVLine(TFT_GRAPH_LEFT - 2, TFT_GRAPH_TOP, TFT_GRAPH_HEIGHT + 5, TFT_WHITE);
    tft.drawFastHLine(TFT_GRAPH_LEFT - 2, TFT_GRAPH_BOTTOM + 2, TFT_GRAPH_WIDTH + 5, TFT_WHITE);

    // X-axis tick marks: every 1 PSI (short), every 5 PSI (medium), every 10 PSI (long)
    for (int psi = PSI_MIN; psi <= PSI_MAX; psi++) {
      int x = TFT_GRAPH_LEFT + ((psi - PSI_MIN) * TFT_GRAPH_WIDTH) / (PSI_BINS - 1);
      int len = (psi % 10 == 0) ? 8 : (psi % 5 == 0) ? 6 : 3;
      tft.drawFastVLine(x, TFT_GRAPH_BOTTOM + 3, len, TFT_WHITE);
    }

    // X-axis labels every 10 PSI (20, 30, 40, 50)
    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.setTextDatum(TC_DATUM);
    for (int psi = PSI_MIN; psi <= PSI_MAX; psi += 10) {
      int x = TFT_GRAPH_LEFT + ((psi - PSI_MIN) * TFT_GRAPH_WIDTH) / (PSI_BINS - 1);
      tft.drawString(String(psi), x, TFT_GRAPH_BOTTOM + 13);
    }
    tft.setTextSize(1);
    tft.drawString("PSI", TFT_GRAPH_LEFT + TFT_GRAPH_WIDTH / 2, TFT_GRAPH_BOTTOM + 31);

    // Draw scatter dots from histogram
    uint8_t* histogram = decoder.getHistogram();
    for (int bin = 0; bin < PSI_BINS; bin++) {
      if (histogram[bin] > 0) {
        int x = TFT_GRAPH_LEFT + (bin * TFT_GRAPH_WIDTH) / (PSI_BINS - 1);
        int maxDots = TFT_GRAPH_HEIGHT / 8;
        int count = min((int)histogram[bin], maxDots);

        int psi = PSI_MIN + bin;
        uint16_t color = TFT_GREEN;
        if (psi < 28 || psi > 38) color = TFT_YELLOW;
        if (psi < 25 || psi > 42) color = TFT_RED;

        for (int d = 0; d < count; d++) {
          int y = TFT_GRAPH_BOTTOM - 4 - (d * 8);
          if (y >= TFT_GRAPH_TOP) {
            tft.fillRect(x - 2, y, 5, 5, color);
          }
        }
      }
    }

    // If no data, show waiting message
    if (decoder.getValidPackets() == 0) {
      tft.setTextSize(2);
      tft.setTextColor(TFT_DARKGREY, COLOR_BG);
      tft.setTextDatum(MC_DATUM);
      tft.drawString("Waiting for TPMS data...", SCREEN_WIDTH / 2, TFT_GRAPH_TOP + TFT_GRAPH_HEIGHT / 2);
    }
  }

  void drawSensorListTFT(TPMSDecoder& decoder) {
    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, COLOR_BG);

    if (decoder.getSensorCount() == 0) {
      tft.setTextDatum(MC_DATUM);
      tft.drawString("Scanning for TPMS sensors...", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2);
      tft.setTextSize(1);
      tft.drawString("315 MHz (North America)", SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 + 30);

      static int scanAnim = 0;
      scanAnim = (scanAnim + 1) % 4;
      String dots = "";
      for (int i = 0; i <= scanAnim; i++) dots += ".";
      tft.setTextSize(2);
      tft.fillRect(SCREEN_WIDTH / 2 - 30, SCREEN_HEIGHT / 2 + 50, 60, 20, COLOR_BG);
      tft.drawString(dots, SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2 + 55);
      return;
    }

    // Draw column headers
    int yPos = HEADER_HEIGHT + 5;
    tft.setTextSize(1);
    tft.setTextColor(TFT_CYAN, COLOR_BG);
    tft.setTextDatum(TL_DATUM);
    tft.drawString("SENSOR ID", 10, yPos);
    tft.drawString("PRESSURE", 150, yPos);
    tft.drawString("TEMP", 280, yPos);
    tft.drawString("SIGNAL", 360, yPos);
    tft.drawString("AGE", 430, yPos);
    yPos += 15;
    tft.drawFastHLine(10, yPos, SCREEN_WIDTH - 20, COLOR_DIVIDER);
    yPos += 5;

    // Draw sensor rows
    TPMSSensor* sensors = decoder.getSensors();
    int visibleCount = min(decoder.getSensorCount() - scrollOffset, MAX_VISIBLE_SENSORS);
    for (int i = 0; i < visibleCount; i++) {
      int sensorIdx = i + scrollOffset;
      drawSensorRow(sensors[sensorIdx], yPos);
      yPos += SENSOR_ROW_HEIGHT;

      if (i < visibleCount - 1) {
        tft.drawFastHLine(10, yPos - 2, SCREEN_WIDTH - 20, COLOR_DIVIDER);
      }
    }

    // Scroll indicators
    if (scrollOffset > 0) {
      tft.fillTriangle(SCREEN_WIDTH - 20, HEADER_HEIGHT + 25,
                       SCREEN_WIDTH - 10, HEADER_HEIGHT + 25,
                       SCREEN_WIDTH - 15, HEADER_HEIGHT + 15, TFT_WHITE);
    }
    if (scrollOffset + MAX_VISIBLE_SENSORS < decoder.getSensorCount()) {
      tft.fillTriangle(SCREEN_WIDTH - 20, SCREEN_HEIGHT - 15,
                       SCREEN_WIDTH - 10, SCREEN_HEIGHT - 15,
                       SCREEN_WIDTH - 15, SCREEN_HEIGHT - 5, TFT_WHITE);
    }
  }

  void drawSensorRow(TPMSSensor& sensor, int yPos) {
    char buf[32];

    // New sensor indicator
    if (sensor.isNew) {
      tft.fillCircle(12, yPos + SENSOR_ROW_HEIGHT / 2, 6, COLOR_NEW_SENSOR);
    }

    // Frequency indicator
    uint16_t freqColor = COLOR_FREQ_315;
    tft.fillRect(22, yPos + 5, 4, SENSOR_ROW_HEIGHT - 10, freqColor);

    // Sensor ID (large)
    tft.setTextColor(COLOR_TEXT);
    tft.setTextSize(2);
    tft.setTextDatum(TL_DATUM);
    sprintf(buf, "ID: %08X", sensor.id);
    tft.drawString(buf, 35, yPos + 5);

    // Protocol
    tft.setTextSize(1);
    tft.setTextColor(COLOR_DIVIDER);
    tft.drawString(sensor.protocol.c_str(), 35, yPos + 25);

    // Pressure display (prominent)
    uint16_t pressColor = getPressureColor(sensor.pressure_psi);
    tft.setTextColor(pressColor);
    tft.setTextSize(2);
    tft.setTextDatum(TL_DATUM);
    sprintf(buf, "%.1f PSI", sensor.pressure_psi);
    tft.drawString(buf, 200, yPos + 5);

    // Pressure bar
    drawPressureBar(200, yPos + 30, sensor.pressure_psi);

    // kPa (smaller)
    tft.setTextSize(1);
    tft.setTextColor(COLOR_TEXT);
    sprintf(buf, "(%.0f kPa)", sensor.pressure_kpa);
    tft.drawString(buf, 200, yPos + 42);

    // Temperature
    uint16_t tempColor = getTempColor(sensor.temperature_c);
    tft.setTextColor(tempColor);
    tft.setTextSize(2);
    sprintf(buf, "%.0fC", sensor.temperature_c);
    tft.drawString(buf, 320, yPos + 5);

    // Convert to Fahrenheit
    tft.setTextSize(1);
    float tempF = sensor.temperature_c * 9.0 / 5.0 + 32.0;
    sprintf(buf, "(%.0fF)", tempF);
    tft.drawString(buf, 320, yPos + 25);

    // RSSI bars
    drawRSSIBars(380, yPos + 8, sensor.rssi);

    // RSSI value
    tft.setTextColor(COLOR_TEXT);
    tft.setTextSize(1);
    sprintf(buf, "%ddBm", sensor.rssi);
    tft.drawString(buf, 380, yPos + 35);

    // Last seen time
    unsigned long age = millis() - sensor.lastSeen;
    String ageStr = formatTime(age) + " ago";
    tft.setTextColor(COLOR_DIVIDER);
    tft.drawString(ageStr.c_str(), 430, yPos + 45);

    // Detection count
    sprintf(buf, "x%lu", sensor.detectionCount);
    tft.drawString(buf, 430, yPos + 8);

    // Battery indicator (if available)
    if (sensor.battery_low) {
      tft.setTextColor(COLOR_PRESSURE_LOW);
      tft.drawString("BAT LOW", 430, yPos + 20);
    }
  }

  void drawRSSIBars(int x, int y, int8_t rssi) {
    int bars = 0;
    if (rssi >= -50) bars = 5;
    else if (rssi >= -60) bars = 4;
    else if (rssi >= -70) bars = 3;
    else if (rssi >= -80) bars = 2;
    else if (rssi >= -90) bars = 1;

    int barWidth = 6;
    int barGap = 2;
    int maxHeight = 20;

    for (int i = 0; i < 5; i++) {
      int barHeight = (i + 1) * 4;
      int barX = x + i * (barWidth + barGap);
      int barY = y + (maxHeight - barHeight);

      uint16_t color;
      if (i < bars) {
        if (bars >= 4) color = COLOR_RSSI_HIGH;
        else if (bars >= 2) color = COLOR_RSSI_MED;
        else color = COLOR_RSSI_LOW;
      } else {
        color = COLOR_DIVIDER;
      }

      tft.fillRect(barX, barY, barWidth, barHeight, color);
    }
  }

  void drawPressureBar(int x, int y, float pressure) {
    int barWidth = 80;
    int barHeight = 8;

    tft.drawRect(x, y, barWidth, barHeight, COLOR_TEXT);

    float normalized = constrain((pressure - 20) / 20.0, 0, 1);
    int fillWidth = normalized * (barWidth - 2);

    uint16_t fillColor = getPressureColor(pressure);

    if (fillWidth > 0) {
      tft.fillRect(x + 1, y + 1, fillWidth, barHeight - 2, fillColor);
    }

    int targetX = x + (int)((32 - 20) / 20.0 * barWidth);
    tft.drawLine(targetX, y - 2, targetX, y + barHeight + 2, COLOR_TEXT);
  }

  void drawStatsScreenTFT(TPMSDecoder& decoder, unsigned long totalPackets,
                          unsigned long startTime, int8_t currentRSSI) {
    int yPos = HEADER_HEIGHT + 20;
    int lineHeight = 35;

    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.setTextDatum(TL_DATUM);

    // Title
    tft.setTextColor(TFT_CYAN, COLOR_BG);
    tft.setTextSize(3);
    tft.drawString("STATISTICS", SCREEN_WIDTH / 2 - 80, yPos);
    yPos += lineHeight + 10;

    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, COLOR_BG);

    // Uptime
    tft.drawString("Uptime:", 30, yPos);
    tft.setTextColor(TFT_GREEN, COLOR_BG);
    tft.drawString(formatTime(millis() - startTime), 200, yPos);
    yPos += lineHeight;

    // Total packets
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.drawString("Total Packets:", 30, yPos);
    tft.setTextColor(TFT_YELLOW, COLOR_BG);
    tft.drawString(String(totalPackets), 200, yPos);
    yPos += lineHeight;

    // Valid readings
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.drawString("Valid Readings:", 30, yPos);
    tft.setTextColor(TFT_GREEN, COLOR_BG);
    tft.drawString(String(decoder.getValidPackets()), 200, yPos);
    yPos += lineHeight;

    // Unique sensors
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.drawString("Unique Sensors:", 30, yPos);
    tft.setTextColor(TFT_CYAN, COLOR_BG);
    tft.drawString(String(decoder.getUniqueSensors()), 200, yPos);
    yPos += lineHeight;

    // Active sensors
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.drawString("Active Sensors:", 30, yPos);
    tft.setTextColor(TFT_GREEN, COLOR_BG);
    tft.drawString(String(decoder.getSensorCount()), 200, yPos);
    yPos += lineHeight;

    // Current RSSI
    tft.setTextColor(TFT_WHITE, COLOR_BG);
    tft.drawString("Current RSSI:", 30, yPos);
    if (currentRSSI > -80) tft.setTextColor(TFT_GREEN, COLOR_BG);
    else if (currentRSSI > -95) tft.setTextColor(TFT_YELLOW, COLOR_BG);
    else tft.setTextColor(TFT_RED, COLOR_BG);
    tft.drawString(String(currentRSSI) + " dBm", 200, yPos);
  }

  // ==========================================================================
  // MODERN UI (default) - see UI_STYLE_CLASSIC to switch back
  // ==========================================================================

  int binX(int bin) { return MP_X0 + (bin * MP_X_SPAN) / (PSI_BINS - 1); }
  int rowTop(int r) { return MP_AXIS_Y - 1 - MP_DOT_H - r * MP_PITCH_Y; }

  void mFont2(uint16_t fg, uint16_t bg) {
    tft.setTextFont(2); tft.setTextSize(1); tft.setTextColor(fg, bg); tft.setTextPadding(0);
  }
  void mFree(const GFXfont* f, uint16_t fg) {
    tft.setFreeFont(f); tft.setTextSize(1); tft.setTextColor(fg); tft.setTextPadding(0);
  }

  uint16_t mPsiColor(float psi) {
    int p = (int)psi;
    if (p >= BAND_PSI_LO && p <= BAND_PSI_HI) return M_GREEN;
    if (p >= BAND_PSI_LO - 4 && p <= BAND_PSI_HI + 8) return M_AMBER;
    return M_RED;
  }

  String mUptime(unsigned long ms) {
    unsigned long s = ms / 1000, m = s / 60, h = m / 60;
    char buf[20];
    if (h > 0)      sprintf(buf, "%luh %02lum", h, m % 60);
    else if (m > 0) sprintf(buf, "%lum %02lus", m, s % 60);
    else            sprintf(buf, "%lus", s);
    return String(buf);
  }

  String mAge(unsigned long ms) {
    unsigned long s = ms / 1000;
    char buf[16];
    if (s < 5)         return String("now");
    else if (s < 60)   sprintf(buf, "%lus ago", s);
    else               sprintf(buf, "%lum ago", s / 60);
    return String(buf);
  }

  void mResetCaches() {
    memset(m_dots, 0xFF, sizeof(m_dots));
    m_hlBin = -2;
    m_scale = 0;
    m_waiting = false;
    for (int i = 0; i < 6; i++) m_tile[i] = "";
    for (int i = 0; i < M_LIST_ROWS; i++) m_row[i] = "";
    m_uptime = "";
    m_footer = "";
    m_listCount = -1;
  }

  void drawModern(TPMSDecoder& decoder, unsigned long totalPackets, unsigned long startTime,
                  uint16_t frequency, bool scanning, int8_t currentRSSI) {
    bool full = needsFullRedraw;
    needsFullRedraw = false;
    if (full) {
      tft.fillScreen(M_BG);
      mResetCaches();
      mDrawHeaderStatic(frequency);
    }
    mDrawHeader(startTime, scanning);

    switch (displayMode) {
      case DISPLAY_MODE_SCATTER: mDrawScatter(decoder, full); break;
      case DISPLAY_MODE_SENSORS: mDrawSensorList(decoder, full); break;
      case DISPLAY_MODE_STATS:   mDrawStats(decoder, totalPackets, startTime, currentRSSI, full); break;
    }
  }

  // --- Header ---------------------------------------------------------------

  void mDrawHeaderStatic(uint16_t frequency) {
    tft.fillRect(0, 0, SCREEN_WIDTH, M_HEADER_H, M_HEADER_BG);

    mFree(&FreeSansBold9pt7b, M_TEXT);
    tft.setTextDatum(ML_DATUM);
    tft.drawString("TPMS Scanner", 12, M_HEADER_H / 2);

    char buf[16];
    sprintf(buf, "%d MHz", frequency);
    mFont2(M_ACCENT, M_HEADER_BG);
    tft.setTextDatum(ML_DATUM);
    tft.drawString(buf, 156, M_HEADER_H / 2);

    // Mode tabs (BOOT button cycles)
    const char* tabs[] = {"PLOT", "SENSORS", "STATS"};
    int x = 240;
    for (int i = 0; i < DISPLAY_MODE_COUNT; i++) {
      mFont2(i == displayMode ? M_TEXT : M_DIM, M_HEADER_BG);
      tft.drawString(tabs[i], x, M_HEADER_H / 2);
      int w = tft.textWidth(tabs[i]);
      if (i == displayMode) tft.drawFastHLine(x, M_HEADER_H - 4, w, M_ACCENT);
      x += w + 14;
    }
  }

  void mDrawHeader(unsigned long startTime, bool scanning) {
    // Receiving indicator (blinks while scanning)
    static unsigned long lastBlink = 0;
    static bool blinkOn = false;
    if (millis() - lastBlink > 500) { blinkOn = !blinkOn; lastBlink = millis(); }
    tft.fillCircle(146, M_HEADER_H / 2, 4, (scanning && blinkOn) ? M_GREEN : M_HEADER_BG);

    String up = mUptime(millis() - startTime);
    if (up != m_uptime) {
      m_uptime = up;
      mFont2(M_LABEL, M_HEADER_BG);
      tft.setTextDatum(MR_DATUM);
      tft.setTextPadding(70);
      tft.drawString(up, SCREEN_WIDTH - 12, M_HEADER_H / 2);
      tft.setTextPadding(0);
    }
  }

  // Label + big value (+ small unit). Repaints the value only when it changes.
  void mTile(int i, int x, int yLabel, const char* label, const String& value,
             const char* unit, uint16_t color, bool full, const GFXfont* font, int w, int h) {
    if (full) {
      mFont2(M_LABEL, M_BG);
      tft.setTextDatum(TL_DATUM);
      tft.drawString(label, x, yLabel);
    }
    String key = value + "|" + unit + "|" + String(color);
    if (!full && key == m_tile[i]) return;
    m_tile[i] = key;

    int vy = yLabel + 20;
    tft.fillRect(x, vy - 2, w, h, M_BG);
    mFree(font, color);
    tft.setTextDatum(TL_DATUM);
    tft.drawString(value, x, vy);
    int vw = tft.textWidth(value);
    if (unit[0]) {
      mFont2(M_LABEL, M_BG);
      tft.setTextDatum(BL_DATUM);
      tft.drawString(unit, x + vw + 5, vy + h - 8);
    }
  }

  // --- Scatter plot ---------------------------------------------------------

  void mDrawPlotChrome() {
    int pitch = MP_X_SPAN / (PSI_BINS - 1);
    int top = rowTop(MP_ROWS - 1) - 2;

    // Normal-pressure band
    int bx1 = binX(BAND_PSI_LO - PSI_MIN) - pitch / 2;
    int bx2 = binX(BAND_PSI_HI - PSI_MIN) + pitch / 2;
    tft.fillRect(bx1, top, bx2 - bx1, MP_AXIS_Y - top, M_BAND);

    // Gridlines every 5 dot-rows (in the gaps between dots)
    for (int k = 5; k <= MP_ROWS; k += 5) {
      tft.drawFastHLine(MP_YAXIS_X + 1, rowTop(k - 1) - 1, MP_RIGHT - MP_YAXIS_X, M_GRID);
    }

    // Axes
    tft.drawFastVLine(MP_YAXIS_X, top, MP_AXIS_Y - top + 1, M_AXIS);
    tft.drawFastHLine(MP_YAXIS_X, MP_AXIS_Y, MP_RIGHT - MP_YAXIS_X + 1, M_AXIS);

    // Ticks: 1 PSI short, 5 PSI medium, 10 PSI long
    for (int psi = PSI_MIN; psi <= PSI_MAX; psi++) {
      int len = (psi % 10 == 0) ? 7 : (psi % 5 == 0) ? 5 : 3;
      tft.drawFastVLine(binX(psi - PSI_MIN), MP_AXIS_Y + 1, len, M_AXIS);
    }

    // X labels
    mFree(&FreeSans9pt7b, M_TEXT);
    tft.setTextDatum(TC_DATUM);
    for (int psi = PSI_MIN; psi <= PSI_MAX; psi += 10) {
      tft.drawString(String(psi), binX(psi - PSI_MIN), MP_AXIS_Y + 12);
    }
    mFont2(M_LABEL, M_BG);
    tft.setTextDatum(TC_DATUM);
    tft.drawString("psi", MP_X0 + MP_X_SPAN / 2, MP_AXIS_Y + 30);

    // Force dots + Y labels to repaint
    memset(m_dots, 0xFF, sizeof(m_dots));
    m_hlBin = -2;
    m_scale = 0;
  }

  void mDrawYLabels() {
    tft.fillRect(0, MP_TOP, MP_YAXIS_X - 1, MP_AXIS_Y - MP_TOP, M_BG);
    mFont2(M_LABEL, M_BG);
    tft.setTextDatum(MR_DATUM);
    for (int k = 5; k <= MP_ROWS; k += 5) {
      tft.drawString(String(k * m_scale), MP_YAXIS_X - 4, rowTop(k - 1) - 1);
    }
    tft.setTextDatum(TR_DATUM);
    tft.setTextPadding(150);
    tft.drawString(m_scale == 1 ? "1 dot = 1 reading" : ("1 dot = " + String(m_scale) + " readings"),
                   MP_RIGHT, MP_AXIS_Y + 30);
    tft.setTextPadding(0);
  }

  void mDrawScatter(TPMSDecoder& decoder, bool full) {
    uint8_t* hist = decoder.getHistogram();

    // --- Stats row ---
    int total = 0, maxC = 0;
    for (int b = 0; b < PSI_BINS; b++) { total += hist[b]; if (hist[b] > maxC) maxC = hist[b]; }

    String median = "--";
    if (total > 0) {
      int cum = 0;
      for (int b = 0; b < PSI_BINS; b++) {
        cum += hist[b];
        if (cum * 2 >= total) { median = String(PSI_MIN + b); break; }
      }
    }
    String last = "--";
    uint16_t lastColor = M_TEXT;
    if (decoder.hasLast()) {
      last = String(decoder.getLastPsi(), 1);
      lastColor = mPsiColor(decoder.getLastPsi());
    }

    mTile(0, 12,  32, "SENSORS",  String(decoder.getUniqueSensors()), "", M_TEXT, full, &FreeSansBold12pt7b, 112, 30);
    mTile(1, 126, 32, "READINGS", String(decoder.getValidPackets()),  "", M_TEXT, full, &FreeSansBold12pt7b, 112, 30);
    mTile(2, 240, 32, "LAST",     last,   last == "--" ? "" : "psi", lastColor, full, &FreeSansBold12pt7b, 112, 30);
    mTile(3, 354, 32, "MEDIAN",   median, median == "--" ? "" : "psi", M_TEXT, full, &FreeSansBold12pt7b, 112, 30);
    if (full) tft.drawFastHLine(12, M_STATS_DIV_Y, SCREEN_WIDTH - 24, M_DIVIDER);

    // --- Plot ---
    if (full) mDrawPlotChrome();

    if (decoder.getValidPackets() == 0) {
      if (!m_waiting) {
        mFree(&FreeSans9pt7b, M_LABEL);
        tft.setTextDatum(MC_DATUM);
        tft.drawString("Listening for tire sensors...", MP_X0 + MP_X_SPAN / 2, 170);
        m_waiting = true;
      }
      return;
    }
    if (m_waiting) {
      tft.fillRect(0, MP_TOP, SCREEN_WIDTH, SCREEN_HEIGHT - MP_TOP, M_BG);
      mDrawPlotChrome();
      m_waiting = false;
    }

    // Auto scale: readings per dot so the tallest column fits
    const int steps[] = {1, 2, 5, 10, 20, 50};
    int scale = 50;
    for (int i = 0; i < 6; i++) {
      if ((maxC + steps[i] - 1) / steps[i] <= MP_ROWS) { scale = steps[i]; break; }
    }
    if (scale != m_scale) {
      m_scale = scale;
      memset(m_dots, 0xFF, sizeof(m_dots));
      mDrawYLabels();
    }

    // Newest reading gets a white cap dot for a while
    int hl = -1;
    if (decoder.hasLast() && millis() - decoder.getLastReadingMs() < MP_HIGHLIGHT_MS) {
      hl = constrain((int)decoder.getLastPsi() - PSI_MIN, 0, PSI_BINS - 1);
    }

    int pitch = MP_X_SPAN / (PSI_BINS - 1);
    int dotW = min(8, pitch - 3);
    for (int b = 0; b < PSI_BINS; b++) {
      int dots = hist[b] ? min((hist[b] + scale - 1) / scale, MP_ROWS) : 0;
      bool hlChanged = (b == hl) != (b == m_hlBin);
      if (dots == m_dots[b] && !hlChanged) continue;
      m_dots[b] = dots;

      int psi = PSI_MIN + b;
      uint16_t color = mPsiColor(psi);
      uint16_t empty = (psi >= BAND_PSI_LO && psi <= BAND_PSI_HI) ? M_BAND : M_BG;
      int x = binX(b) - dotW / 2;
      for (int r = 0; r < MP_ROWS; r++) {
        uint16_t c = empty;
        if (r < dots) c = (b == hl && r == dots - 1) ? M_TEXT : color;
        tft.fillRect(x, rowTop(r), dotW, MP_DOT_H, c);
      }
    }
    m_hlBin = hl;
  }

  // --- Sensor list ----------------------------------------------------------

  void mDrawSensorList(TPMSDecoder& decoder, bool full) {
    int n = decoder.getSensorCount();
    if (!full && n != m_listCount) {
      tft.fillRect(0, M_HEADER_H, SCREEN_WIDTH, SCREEN_HEIGHT - M_HEADER_H, M_BG);
      full = true;
    }
    m_listCount = n;

    if (full) {
      for (int i = 0; i < M_LIST_ROWS; i++) m_row[i] = "";
      m_footer = "";
      if (n == 0) {
        mFree(&FreeSans9pt7b, M_LABEL);
        tft.setTextDatum(MC_DATUM);
        tft.drawString("Listening for tire sensors...", SCREEN_WIDTH / 2, 170);
        return;
      }
      mFont2(M_LABEL, M_BG);
      tft.setTextDatum(TL_DATUM);
      tft.drawString("SENSOR", 30, 33);
      tft.drawString("PRESSURE", 190, 33);
      tft.drawString("TEMP", 300, 33);
      tft.drawString("SIGNAL", 370, 33);
      tft.setTextDatum(TR_DATUM);
      tft.drawString("SEEN", SCREEN_WIDTH - 12, 33);
      tft.drawFastHLine(12, 52, SCREEN_WIDTH - 24, M_DIVIDER);
    }
    if (n == 0) return;

    // Most recently seen first
    TPMSSensor* s = decoder.getSensors();
    int idx[MAX_TRACKED_SENSORS];
    for (int i = 0; i < n; i++) idx[i] = i;
    for (int i = 1; i < n; i++) {
      int k = idx[i], j = i - 1;
      while (j >= 0 && s[idx[j]].lastSeen < s[k].lastSeen) { idx[j + 1] = idx[j]; j--; }
      idx[j + 1] = k;
    }

    int vis = min(n, M_LIST_ROWS);
    for (int i = 0; i < vis; i++) mDrawSensorRowM(i, s[idx[i]]);

    char buf[48];
    if (n > M_LIST_ROWS) sprintf(buf, "+%d more  (%d active)", n - M_LIST_ROWS, n);
    else sprintf(buf, "%d active sensor%s", n, n == 1 ? "" : "s");
    if (m_footer != buf) {
      m_footer = buf;
      mFont2(M_LABEL, M_BG);
      tft.setTextDatum(TL_DATUM);
      tft.setTextPadding(300);
      tft.drawString(buf, 12, 298);
      tft.setTextPadding(0);
    }
  }

  void mDrawSensorRowM(int i, TPMSSensor& s) {
    String age = mAge(millis() - s.lastSeen);
    char key[96];
    snprintf(key, sizeof(key), "%08X|%.1f|%.0f|%d|%s|%d|%lu|%s", s.id, s.pressure_psi,
             s.temperature_c, s.rssi, age.c_str(), s.isNew, (unsigned long)s.detectionCount,
             s.protocol.c_str());
    if (m_row[i] == key) return;
    m_row[i] = key;

    int y = M_LIST_Y0 + i * M_LIST_ROW_H;
    char buf[32];
    tft.fillRect(0, y, SCREEN_WIDTH, M_LIST_ROW_H - 1, M_BG);
    if (i < M_LIST_ROWS - 1) tft.drawFastHLine(12, y + M_LIST_ROW_H - 1, SCREEN_WIDTH - 24, M_GRID);

    if (s.isNew) tft.fillCircle(18, y + 13, 4, M_AMBER);

    // ID + protocol
    sprintf(buf, "%08X", s.id);
    mFree(&FreeSansBold9pt7b, M_TEXT);
    tft.setTextDatum(TL_DATUM);
    tft.drawString(buf, 30, y + 5);
    sprintf(buf, "%s  x%lu", s.protocol.c_str(), (unsigned long)s.detectionCount);
    mFont2(M_LABEL, M_BG);
    tft.drawString(buf, 30, y + 24);

    // Pressure
    sprintf(buf, "%.1f", s.pressure_psi);
    mFree(&FreeSansBold12pt7b, mPsiColor(s.pressure_psi));
    tft.drawString(buf, 190, y + 3);
    int w = tft.textWidth(buf);
    mFont2(M_LABEL, M_BG);
    tft.drawString("psi", 190 + w + 4, y + 7);
    sprintf(buf, "%.0f kPa", s.pressure_kpa);
    tft.drawString(buf, 190, y + 26);

    // Temperature (F)
    sprintf(buf, "%.0fF", s.temperature_c * 9.0 / 5.0 + 32.0);
    mFree(&FreeSans9pt7b, s.temperature_c > 60 ? M_RED : M_TEXT);
    tft.drawString(buf, 300, y + 7);

    // Signal bars + dBm
    int bars = (s.rssi >= -50) ? 5 : (s.rssi >= -60) ? 4 : (s.rssi >= -70) ? 3 :
               (s.rssi >= -80) ? 2 : (s.rssi >= -90) ? 1 : 0;
    uint16_t barColor = bars >= 4 ? M_GREEN : bars >= 2 ? M_AMBER : M_RED;
    for (int b = 0; b < 5; b++) {
      int bh = 4 + b * 3;
      tft.fillRect(370 + b * 7, y + 20 - bh, 5, bh, b < bars ? barColor : M_DIVIDER);
    }
    sprintf(buf, "%d dBm", s.rssi);
    mFont2(M_LABEL, M_BG);
    tft.drawString(buf, 370, y + 26);

    // Age
    tft.setTextDatum(TR_DATUM);
    tft.drawString(age, SCREEN_WIDTH - 12, y + 7);
  }

  // --- Statistics -----------------------------------------------------------

  void mDrawStats(TPMSDecoder& decoder, unsigned long totalPackets, unsigned long startTime,
                  int8_t currentRSSI, bool full) {
    const int col[3] = {12, 168, 324};
    const int row[2] = {44, 144};
    uint16_t rssiColor = currentRSSI > -80 ? M_GREEN : currentRSSI > -95 ? M_AMBER : M_RED;

    mTile(0, col[0], row[0], "UPTIME",         mUptime(millis() - startTime),      "", M_TEXT, full, &FreeSansBold18pt7b, 150, 44);
    mTile(1, col[1], row[0], "PACKETS",        String(totalPackets),               "", M_TEXT, full, &FreeSansBold18pt7b, 150, 44);
    mTile(2, col[2], row[0], "READINGS",       String(decoder.getValidPackets()),  "", M_TEXT, full, &FreeSansBold18pt7b, 150, 44);
    mTile(3, col[0], row[1], "UNIQUE SENSORS", String(decoder.getUniqueSensors()), "", M_TEXT, full, &FreeSansBold18pt7b, 150, 44);
    mTile(4, col[1], row[1], "ACTIVE NOW",     String(decoder.getSensorCount()),   "", M_TEXT, full, &FreeSansBold18pt7b, 150, 44);
    mTile(5, col[2], row[1], "SIGNAL",         String(currentRSSI),             "dBm", rssiColor, full, &FreeSansBold18pt7b, 150, 44);

    if (full) {
      tft.drawFastHLine(12, 128, SCREEN_WIDTH - 24, M_GRID);
      tft.drawFastHLine(12, 270, SCREEN_WIDTH - 24, M_DIVIDER);
      char buf[64];
      sprintf(buf, "315 MHz  |  2-FSK  |  19.2 kbps  |  normal band %d-%d psi", BAND_PSI_LO, BAND_PSI_HI);
      mFont2(M_LABEL, M_BG);
      tft.setTextDatum(TL_DATUM);
      tft.drawString(buf, 12, 284);
    }
  }
#endif  // USE_TFT_DISPLAY

#ifdef USE_OLED_DISPLAY
  // ============================================================================
  // OLED Display Functions (128x64)
  // ============================================================================

  void drawScatterPlotOLED(TPMSDecoder& decoder) {
    // Stats in yellow zone
    oled.setCursor(2, 0);
    oled.setTextSize(2);
    oled.print(decoder.getUniqueSensors());

    oled.setTextSize(2);
    int digits = (decoder.getValidPackets() >= 1000) ? 4 :
                 (decoder.getValidPackets() >= 100) ? 3 :
                 (decoder.getValidPackets() >= 10) ? 2 : 1;
    int xPos = 128 - (digits * 12) - 2;
    oled.setCursor(xPos, 0);
    oled.print(decoder.getValidPackets());

    #define GRAPH_LEFT 8
    #define GRAPH_RIGHT 120
    #define GRAPH_TOP 18
    #define GRAPH_BOTTOM 54
    #define GRAPH_WIDTH (GRAPH_RIGHT - GRAPH_LEFT)
    #define GRAPH_HEIGHT (GRAPH_BOTTOM - GRAPH_TOP)

    // Draw axes
    oled.drawFastVLine(GRAPH_LEFT - 1, GRAPH_TOP, GRAPH_HEIGHT + 2, SSD1306_WHITE);
    oled.drawFastHLine(GRAPH_LEFT - 1, GRAPH_BOTTOM + 1, GRAPH_WIDTH + 2, SSD1306_WHITE);

    // X-axis labels
    oled.setTextSize(1);
    for (int psi = PSI_MIN; psi <= PSI_MAX; psi += 10) {
      int x = GRAPH_LEFT + ((psi - PSI_MIN) * GRAPH_WIDTH) / (PSI_BINS - 1);
      oled.setCursor(x - 5, 56);
      oled.print(psi);
    }

    // Draw scatter dots
    uint8_t* histogram = decoder.getHistogram();
    for (int bin = 0; bin < PSI_BINS; bin++) {
      if (histogram[bin] > 0) {
        int x = GRAPH_LEFT + (bin * GRAPH_WIDTH) / (PSI_BINS - 1);
        int count = min((int)histogram[bin], GRAPH_HEIGHT / 3);
        for (int d = 0; d < count; d++) {
          int y = GRAPH_BOTTOM - 2 - (d * 3);
          if (y >= GRAPH_TOP) {
            oled.fillRect(x, y, 2, 2, SSD1306_WHITE);
          }
        }
      }
    }

    // Waiting indicator
    if (decoder.getValidPackets() == 0) {
      static int waitAnim = 0;
      waitAnim = (waitAnim + 1) % 4;
      int cx = GRAPH_LEFT + GRAPH_WIDTH/2;
      int cy = GRAPH_TOP + GRAPH_HEIGHT/2;
      oled.drawCircle(cx, cy, 4 + waitAnim, SSD1306_WHITE);
    }
  }

  void drawSensorListOLED(TPMSDecoder& decoder) {
    oled.setTextSize(1);
    oled.setCursor(0, 0);
    oled.print("SENSORS (");
    oled.print(decoder.getSensorCount());
    oled.print(")");

    oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);

    if (decoder.getSensorCount() == 0) {
      oled.setCursor(20, 28);
      oled.print("No sensors");
      return;
    }

    TPMSSensor* sensors = decoder.getSensors();
    int startIdx = max(0, decoder.getSensorCount() - 4);
    int y = 16;

    for (int i = decoder.getSensorCount() - 1; i >= startIdx && y < 64; i--) {
      TPMSSensor& s = sensors[i];

      oled.setCursor(0, y);
      oled.printf("%06X", s.id & 0xFFFFFF);

      oled.setCursor(44, y);
      oled.printf("%2.0f", s.pressure_psi);

      float tempF = s.temperature_c * 9.0 / 5.0 + 32.0;
      oled.setCursor(68, y);
      oled.printf("%3.0fF", tempF);

      oled.setCursor(100, y);
      if (s.rssi >= -70) oled.print("+++");
      else if (s.rssi >= -85) oled.print("++ ");
      else if (s.rssi >= -100) oled.print("+  ");
      else oled.print("-  ");

      if (s.isNew) {
        oled.setCursor(120, y);
        oled.print("*");
      }

      y += 12;
    }
  }

  void drawStatsScreenOLED(TPMSDecoder& decoder, unsigned long totalPackets,
                           unsigned long startTime, int8_t currentRSSI) {
    oled.setTextSize(1);

    oled.setCursor(30, 0);
    oled.print("STATISTICS");
    oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);

    oled.setCursor(0, 16);
    oled.print("Uptime: ");
    oled.print(formatTime(millis() - startTime));

    oled.setCursor(0, 26);
    oled.print("Packets: ");
    oled.print(totalPackets);

    oled.setCursor(0, 36);
    oled.print("Valid:   ");
    oled.print(decoder.getValidPackets());

    oled.setCursor(0, 46);
    oled.print("Sensors: ");
    oled.print(decoder.getUniqueSensors());
    oled.print(" (");
    oled.print(decoder.getSensorCount());
    oled.print(" active)");

    oled.setCursor(0, 56);
    oled.print("RSSI: ");
    oled.print(currentRSSI);
    oled.print(" dBm");
  }
#endif  // USE_OLED_DISPLAY
};

#endif // DISPLAY_H
