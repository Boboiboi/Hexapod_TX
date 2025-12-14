#pragma once
#include <Arduino.h>

// Initialize TFT display
void tftInit();

// Show loading/calibration notice
void tftShowLoading();

// Display MQ-2 sensor value on TFT
void tftDisplayMQ2(uint16_t value);

// Display control parameters and status (direction, MQ-2)
void tftDisplayControlParams(uint8_t speed, uint8_t height, uint8_t length, uint8_t mode,
                             uint8_t selectedParam, uint8_t dirX, uint8_t dirY, uint16_t mq2_value);

// Clear TFT screen
void tftClear();

