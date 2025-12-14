#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include "pins.h"

// TFT display object
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

// Warning threshold
#define MQ2_WARNING_THRESHOLD 300

// Custom color definitions (RGB565 format)
#define ST7735_NAVY        0x000F  // Dark blue
#define ST7735_DARKGREEN   0x03E0  // Dark green
#define ST7735_MAGENTA     0xF81F  // Magenta

void tftInit() {
  // Initialize backlight pin
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH); // Turn on backlight
  
  // Initialize SPI with correct pins for ESP32-S3
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS); // SCLK, MISO (not used), MOSI, CS
  
  // Small delay for hardware to stabilize
  delay(100);
  
  // Initialize TFT - try GREENTAB first (common for ST7735V)
  tft.initR(INITR_GREENTAB);
  
  // Set rotation (1 = portrait, 3 = landscape)
  tft.setRotation(1);
  
  // Fill screen with black first
  tft.fillScreen(ST7735_BLACK);
  delay(50);
  
  Serial.println("TFT initialized successfully");
}

void tftShowLoading() {
  tft.fillScreen(ST7735_BLACK);
  tft.setTextColor(ST7735_YELLOW);
  tft.setTextSize(1);
  tft.setCursor(10, 40);
  tft.print("Loading...");
  tft.setCursor(10, 60);
  tft.setTextColor(ST7735_RED);
  tft.print("Do not touch");
  tft.setCursor(10, 72);
  tft.print("joysticks");
}

void tftDisplayMQ2(uint16_t value) {
  // Clear the value area (middle section)
  tft.fillRect(0, 30, 160, 100, ST7735_BLACK);
  
  // Determine color based on value
  uint16_t textColor;
  uint16_t bgColor;
  
  if (value > MQ2_WARNING_THRESHOLD) {
    // Warning: red background
    textColor = ST7735_WHITE;
    bgColor = ST7735_RED;
    tft.fillRect(0, 30, 160, 100, bgColor);
  } else {
    // Normal: green text
    textColor = ST7735_GREEN;
    bgColor = ST7735_BLACK;
  }
  
  // Display value in large text
  tft.setTextColor(textColor, bgColor);
  tft.setTextSize(3);
  
  // Center the value
  char valueStr[10];
  snprintf(valueStr, sizeof(valueStr), "%u", value);
  
  // Calculate center position (approximately)
  int16_t x1, y1;
  uint16_t w, h;
  tft.getTextBounds(valueStr, 0, 0, &x1, &y1, &w, &h);
  int16_t x = (160 - w) / 2;
  int16_t y = 80 - h / 2; // Center vertically in the cleared area
  
  tft.setCursor(x, y);
  tft.print(valueStr);
  
  // Draw warning indicator if needed
  if (value > MQ2_WARNING_THRESHOLD) {
    tft.setTextColor(ST7735_WHITE, ST7735_RED);
    tft.setTextSize(1);
    tft.setCursor(10, 110);
    tft.print("WARNING!");
  }
}

// Helper function to draw rounded rectangle (simplified)
void drawRoundedRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  // Draw main rectangle
  tft.fillRect(x + 1, y, w - 2, h, color);
  tft.fillRect(x, y + 1, w, h - 2, color);
  // Draw corners (simplified rounded effect)
  tft.drawPixel(x, y, color);
  tft.drawPixel(x + w - 1, y, color);
  tft.drawPixel(x, y + h - 1, color);
  tft.drawPixel(x + w - 1, y + h - 1, color);
}

// Helper function to draw progress bar
void drawProgressBar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t value, uint16_t color, uint16_t bgColor) {
  // Draw background
  tft.fillRect(x, y, w, h, bgColor);
  // Draw border
  tft.drawRect(x, y, w, h, ST7735_WHITE);
  // Calculate filled width (0-255 maps to 0-w)
  int16_t filled = (int16_t)((long)value * (w - 4) / 255);
  if (filled > 0) {
    tft.fillRect(x + 2, y + 2, filled, h - 4, color);
  }
}

void tftDisplayControlParams(uint8_t speed, uint8_t height, uint8_t length, uint8_t mode,
                             uint8_t selectedParam, uint8_t dirX, uint8_t dirY, uint16_t mq2_value) {
  // Layout: tối giản, nền đen, text gọn
  tft.fillScreen(ST7735_BLACK);

  // Header
  tft.fillRect(0, 0, 160, 16, ST7735_NAVY);
  tft.setTextColor(ST7735_CYAN);
  tft.setTextSize(1);
  tft.setCursor(4, 4);
  tft.print("TX-1709");
  uint16_t statusColor = mode ? ST7735_GREEN : ST7735_RED;
  tft.fillCircle(150, 8, 3, statusColor);

  // Dòng thông số chính
  tft.setTextColor(ST7735_WHITE);
  tft.setTextSize(1);
  tft.setCursor(4, 22);
  char buf[32];
  snprintf(buf, sizeof(buf), "SPD:%3u HT:%3u LG:%3u", speed, height, length);
  tft.print(buf);

  // Tham số đang chọn (highlight nhẹ)
  tft.setCursor(4, 34);
  tft.setTextColor(ST7735_YELLOW);
  const char* names[3] = {"SPD", "HT ", "LG "};
  tft.print("SEL:");
  tft.print(names[selectedParam % 3]);

  // Mode text
  tft.setCursor(70, 34);
  tft.setTextColor(statusColor);
  tft.print("MODE:");
  tft.print(mode ? "ON " : "OFF");

  // Direction (joy1)
  int dirXSigned = (int)dirX - 100;
  int dirYSigned = (int)dirY - 100;
  tft.setCursor(4, 48);
  tft.setTextColor(ST7735_CYAN);
  snprintf(buf, sizeof(buf), "DIR X%+3d Y%+3d", dirXSigned, dirYSigned);
  tft.print(buf);

  // MQ-2 raw + voltage
  float voltage = (mq2_value / 4095.0f) * 3.3f;
  tft.setCursor(4, 62);
  tft.setTextColor(ST7735_YELLOW);
  snprintf(buf, sizeof(buf), "MQ2 %4u  %.2fV", mq2_value, voltage);
  tft.print(buf);

  // ESP-NOW indicator
  tft.setCursor(4, 76);
  tft.setTextColor(ST7735_CYAN);
  tft.print("ESP-NOW");
  tft.fillCircle(60, 78, 3, ST7735_GREEN);
}

void tftClear() {
  tft.fillScreen(ST7735_BLACK);
}

