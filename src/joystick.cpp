#include <Arduino.h>
#include "pins.h"

// Gọi hàm này một lần trong setup() trước khi đọc
void joystickInit() {
  pinMode(JOYSTICK1_X_PIN, INPUT);
  pinMode(JOYSTICK1_Y_PIN, INPUT);
  pinMode(JOYSTICK2_X_PIN, INPUT);
  pinMode(JOYSTICK2_Y_PIN, INPUT);
}

static int j1x_center = 2048;
static int j1y_center = 2048;
static int j2x_center = 2048;
static int j2y_center = 2048;

void joystickCalibrate(uint16_t samples, uint16_t delay_ms) {
  long sx1 = 0, sy1 = 0, sx2 = 0, sy2 = 0;
  for (uint16_t i = 0; i < samples; ++i) {
    sx1 += analogRead(JOYSTICK1_X_PIN);
    sy1 += analogRead(JOYSTICK1_Y_PIN);
    sx2 += analogRead(JOYSTICK2_X_PIN);
    sy2 += analogRead(JOYSTICK2_Y_PIN);
    if (delay_ms) delay(delay_ms);
  }
  j1x_center = sx1 / samples;
  j1y_center = sy1 / samples;
  j2x_center = sx2 / samples;
  j2y_center = sy2 / samples;
}

void joystickGetCenters(int &j1x, int &j1y, int &j2x, int &j2y) {
  j1x = j1x_center;
  j1y = j1y_center;
  j2x = j2x_center;
  j2y = j2y_center;
}

int readJoystick1X() { return analogRead(JOYSTICK1_X_PIN); }
int readJoystick1Y() { return analogRead(JOYSTICK1_Y_PIN); }
int readJoystick2X() { return analogRead(JOYSTICK2_X_PIN); }
int readJoystick2Y() { return analogRead(JOYSTICK2_Y_PIN); }

// Hàm tiện ích: đọc cả 2 trục của mỗi joystick
void readJoystick1(int &x, int &y) {
  x = readJoystick1X();
  y = readJoystick1Y();
}

void readJoystick2(int &x, int &y) {
  x = readJoystick2X();
  y = readJoystick2Y();
}


// ================== LỌC NHIỄU: median + EMA + deadzone + adaptive center ==================

static uint8_t g_median_window = 5;
static uint16_t g_deadzone = 12;
static uint16_t g_hysteresis = 2; // Hysteresis để tránh dao động quanh deadzone
static uint8_t g_ema_num = 1, g_ema_den = 4; // alpha = num/den
static bool g_adaptive_center = true; // Bật adaptive center tracking
static uint16_t g_center_alpha_num = 1;
static uint16_t g_center_alpha_den = 1000; // Tốc độ cập nhật center (rất chậm)

static int j1x_hist[9], j1y_hist[9], j2x_hist[9], j2y_hist[9];
static uint8_t j1_hist_idx = 0;
static uint8_t j2_hist_idx = 0;
static int j1x_ema = 2048, j1y_ema = 2048;
static int j2x_ema = 2048, j2y_ema = 2048;
static bool j1_in_deadzone = true, j2_in_deadzone = true; // Trạng thái deadzone với hysteresis

static int medianOfWindow(const int *buf, uint8_t win) {
  // sao chép và sort nhỏ (win <= 9)
  int tmp[9];
  for (uint8_t i = 0; i < win; ++i) tmp[i] = buf[i];
  for (uint8_t i = 0; i < win; ++i) {
    for (uint8_t j = i + 1; j < win; ++j) {
      if (tmp[j] < tmp[i]) { int t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t; }
    }
  }
  return tmp[win / 2];
}

void joystickFilterInit(uint8_t ema_alpha_num, uint8_t ema_alpha_den, uint8_t median_window, uint16_t deadzone) {
  g_ema_num = ema_alpha_num == 0 ? 1 : ema_alpha_num;
  g_ema_den = ema_alpha_den == 0 ? 4 : ema_alpha_den;
  g_median_window = median_window;
  if (g_median_window < 3) g_median_window = 3;
  if (g_median_window > 9) g_median_window = 9;
  g_deadzone = deadzone;
  uint16_t hysteresisCandidate = deadzone / 6;
  if (hysteresisCandidate < 1) {
    hysteresisCandidate = 1;
  }
  g_hysteresis = hysteresisCandidate; // Hysteresis = 1/6 deadzone

  // seed từ center để tránh giật ban đầu
  j1x_ema = j1x_center; j1y_ema = j1y_center;
  j2x_ema = j2x_center; j2y_ema = j2y_center;

  for (uint8_t i = 0; i < 9; ++i) {
    j1x_hist[i] = j1x_center; j1y_hist[i] = j1y_center;
    j2x_hist[i] = j2x_center; j2y_hist[i] = j2y_center;
  }
  j1_hist_idx = 0;
  j2_hist_idx = 0;
  j1_in_deadzone = true;
  j2_in_deadzone = true;
}

// Hàm kiểm tra deadzone với hysteresis
static inline bool isInDeadzone(int value, int center, int dz, int hysteresis, bool currently_in_dz) {
  int diff = abs(value - center);
  if (currently_in_dz) {
    // Đang trong deadzone: cần vượt quá (dz + hysteresis) để ra khỏi
    return diff <= (dz + hysteresis);
  } else {
    // Đang ngoài deadzone: cần vào trong (dz - hysteresis) để vào
    return diff <= (dz - hysteresis);
  }
}

// Hàm áp dụng deadzone - luôn trả về center nếu trong deadzone
static inline int applyDeadzone(int value, int center, int dz, int hysteresis, bool &in_dz) {
  bool was_in_dz = in_dz;
  in_dz = isInDeadzone(value, center, dz, hysteresis, was_in_dz);
  
  if (in_dz) {
    return center; // Luôn trả về center khi trong deadzone
  }
  return value;
}

static void filterPair(int raw_x, int raw_y, int &center_x, int &center_y, int &out_x, int &out_y,
                       int *hist_x, int *hist_y, uint8_t &hist_idx,
                       int &ema_x, int &ema_y, bool &in_deadzone) {
  // thêm vào vòng đệm
  hist_x[hist_idx] = raw_x; hist_y[hist_idx] = raw_y;

  // lấy cửa sổ gần nhất g_median_window phần tử
  int buf_x[9], buf_y[9];
  for (uint8_t i = 0; i < g_median_window; ++i) {
    int idx = (hist_idx + 9 - i) % 9;
    buf_x[i] = hist_x[idx];
    buf_y[i] = hist_y[idx];
  }

  int mx = medianOfWindow(buf_x, g_median_window);
  int my = medianOfWindow(buf_y, g_median_window);

  // Kiểm tra xem có trong deadzone không (trước khi cập nhật EMA)
  bool was_in_dz = in_deadzone;
  bool now_in_dz = isInDeadzone(mx, center_x, g_deadzone, g_hysteresis, was_in_dz) &&
                   isInDeadzone(my, center_y, g_deadzone, g_hysteresis, was_in_dz);

  // Logic cập nhật EMA:
  if (!now_in_dz) {
    // Ngoài deadzone: cập nhật EMA bình thường với giá trị raw
    ema_x = (ema_x * (g_ema_den - g_ema_num) + mx * g_ema_num) / g_ema_den;
    ema_y = (ema_y * (g_ema_den - g_ema_num) + my * g_ema_num) / g_ema_den;
  } else if (now_in_dz && !was_in_dz) {
    // Vừa vào deadzone: kéo EMA về center nhanh hơn để tránh drift
    int pullback_alpha_num = g_ema_num * 2; // Kéo về nhanh gấp đôi
    if (pullback_alpha_num >= g_ema_den) pullback_alpha_num = g_ema_den - 1; // Đảm bảo không vượt quá
    ema_x = (ema_x * (g_ema_den - pullback_alpha_num) + center_x * pullback_alpha_num) / g_ema_den;
    ema_y = (ema_y * (g_ema_den - pullback_alpha_num) + center_y * pullback_alpha_num) / g_ema_den;
  }
  // Nếu đã trong deadzone và vẫn trong deadzone (was_in_dz && now_in_dz): 
  // KHÔNG cập nhật EMA để tránh drift - giữ nguyên giá trị EMA hiện tại

  // Adaptive center tracking (chỉ khi trong deadzone và không có input)
  if (g_adaptive_center && now_in_dz) {
    // Cập nhật center rất chậm để theo dõi drift
    center_x = (center_x * (g_center_alpha_den - g_center_alpha_num) + mx * g_center_alpha_num) / g_center_alpha_den;
    center_y = (center_y * (g_center_alpha_den - g_center_alpha_num) + my * g_center_alpha_num) / g_center_alpha_den;
  }

  // Áp dụng deadzone với hysteresis
  out_x = applyDeadzone(ema_x, center_x, g_deadzone, g_hysteresis, in_deadzone);
  out_y = applyDeadzone(ema_y, center_y, g_deadzone, g_hysteresis, in_deadzone);

  // Cập nhật trạng thái deadzone
  in_deadzone = now_in_dz;

  // tăng index riêng
  hist_idx = (hist_idx + 1) % 9;
}

void readJoystick1Filtered(int &x, int &y) {
  int rx = analogRead(JOYSTICK1_X_PIN);
  int ry = analogRead(JOYSTICK1_Y_PIN);
  filterPair(rx, ry, j1x_center, j1y_center, x, y, j1x_hist, j1y_hist, j1_hist_idx, j1x_ema, j1y_ema, j1_in_deadzone);
}

void readJoystick2Filtered(int &x, int &y) {
  int rx = analogRead(JOYSTICK2_X_PIN);
  int ry = analogRead(JOYSTICK2_Y_PIN);
  filterPair(rx, ry, j2x_center, j2y_center, x, y, j2x_hist, j2y_hist, j2_hist_idx, j2x_ema, j2y_ema, j2_in_deadzone);
}


