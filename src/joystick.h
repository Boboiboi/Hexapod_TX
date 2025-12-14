#pragma once
#include <Arduino.h>

void joystickInit();
void joystickCalibrate(uint16_t samples = 100, uint16_t delay_ms = 2);
void joystickGetCenters(int &j1x_center, int &j1y_center, int &j2x_center, int &j2y_center);

// Khởi tạo bộ lọc nhiễu (median + EMA + deadzone). Mặc định: EMA alpha=1/4, cửa sổ median=5, deadzone=12.
void joystickFilterInit(uint8_t ema_alpha_num = 1, uint8_t ema_alpha_den = 4, uint8_t median_window = 5, uint16_t deadzone = 12);

int readJoystick1X();
int readJoystick1Y();
int readJoystick2X();
int readJoystick2Y();

void readJoystick1(int &x, int &y);
void readJoystick2(int &x, int &y);

// Đọc đã lọc (giá trị ADC sau lọc):
void readJoystick1Filtered(int &x, int &y);
void readJoystick2Filtered(int &x, int &y);


