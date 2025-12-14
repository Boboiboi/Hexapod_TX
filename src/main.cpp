#include <Arduino.h>
#include "joystick.h"
#include <KeypadMatrix.h>
#include "espnow.h"
#include <WiFi.h>
#include "pins.h"
#include "tft.h"

// Ma trận phím 4x3 (4 hàng x 3 cột)
static const uint8_t COLUMN_PINS[3] = {KEYPAD_COLUMN_PIN_0, KEYPAD_COLUMN_PIN_1, KEYPAD_COLUMN_PIN_2};
static const uint8_t ROW_PINS[4] = {KEYPAD_ROW_PIN_0, KEYPAD_ROW_PIN_1, KEYPAD_ROW_PIN_2, KEYPAD_ROW_PIN_3};
static KeypadMatrix keypad(COLUMN_PINS, 3, ROW_PINS, 4, 20);

// ============================================================================
// KEYPAD MAPPING - Cấu trúc vật lý
// ============================================================================
//
// C0 (4 nút điều hướng phải):
//   R0: Trên (UP_RIGHT)        -> SELECT
//   R1: Phải (RIGHT_RIGHT)     -> INCREASE
//   R2: Trái (LEFT_RIGHT)      -> DECREASE
//   R3: Dưới (DOWN_RIGHT)      -> MODE
//
// C1 (4 nút điều hướng trái):
//   R0: Trên (UP_LEFT)         -> (chưa gán)
//   R1: Phải (RIGHT_LEFT)      -> (chưa gán)
//   R2: Trái (LEFT_LEFT)       -> (chưa gán)
//   R3: Dưới (DOWN_LEFT)       -> (chưa gán)
//
// C2 (4 nút riêng):
//   R0: Nút trên joystick phải (J1_TOP)    -> (chưa gán)
//   R1: Nút trên joystick trái (J2_TOP)    -> (chưa gán)
//   R2: Nút dưới bên phải (BOTTOM_RIGHT)   -> (chưa gán)
//   R3: Nút dưới bên trái (BOTTOM_LEFT)    -> (chưa gán)
//
// ============================================================================

// Keypad button states
static volatile bool btnSelect = false;    // C0R0 - Select parameter (speed/height/length)
static volatile bool btnIncrease = false; // C0R1 - Increase value
static volatile bool btnDecrease = false; // C0R2 - Decrease value
static volatile bool btnMode = false;     // C0R3 - Toggle mode
static volatile bool btnCamTiltUp = false;    // C1R0 - Camera tilt up
static volatile bool btnCamPanRight = false;  // C1R1 - Camera pan right
static volatile bool btnCamPanLeft = false;   // C1R2 - Camera pan left
static volatile bool btnCamTiltDown = false;  // C1R3 - Camera tilt down

// Control parameters (global to share between setup and loop)
static uint8_t g_speed = 150;
static uint8_t g_height = 50;
static uint8_t g_length = 50;
static uint8_t g_mode = 0;
static uint8_t g_selectedParam = 0; // 0=speed, 1=height, 2=length
static uint8_t g_dirX = 100; // 0-200 center=100 (joy1_y mapped)
static uint8_t g_dirY = 100; // 0-200 center=100 (joy1_x mapped)
static uint16_t g_mq2_value = 0;
static uint16_t g_seq = 0;
static uint8_t g_camPan = 100;  // 0-200
static uint8_t g_camTilt = 100; // 0-200

// Helper function to get button name based on physical layout
static const char* getKeypadButtonName(uint8_t r, uint8_t c) {
  if (c == 0) {
    // C0 - Điều hướng phải
    if (r == 0) return "UP_RIGHT (SELECT)";
    if (r == 1) return "RIGHT_RIGHT (INCREASE)";
    if (r == 2) return "LEFT_RIGHT (DECREASE)";
    if (r == 3) return "DOWN_RIGHT (MODE)";
  } else if (c == 1) {
    // C1 - Điều hướng trái
    if (r == 0) return "UP_LEFT";
    if (r == 1) return "RIGHT_LEFT";
    if (r == 2) return "LEFT_LEFT";
    if (r == 3) return "DOWN_LEFT";
  } else if (c == 2) {
    // C2 - Nút riêng
    if (r == 0) return "J1_TOP";
    if (r == 1) return "J2_TOP";
    if (r == 2) return "BOTTOM_RIGHT";
    if (r == 3) return "BOTTOM_LEFT";
  }
  return "UNKNOWN";
}

static void onKey(uint8_t r, uint8_t c, bool pressed) {
  // Hiển thị tất cả các nút được nhấn - chỉ hiển thị khi PRESSED
  if (pressed) {
    const char* keyName = getKeypadButtonName(r, c);
    Serial.printf(">>> NUT NHAN: %s (R%uC%u)\n", keyName, r, c);
  }
  
  // Update button states based on new mapping
  // C0R0: SELECT
  if (c == 0 && r == 0) btnSelect = pressed;
  // C0R1: INCREASE
  if (c == 0 && r == 1) btnIncrease = pressed;
  // C0R2: DECREASE
  if (c == 0 && r == 2) btnDecrease = pressed;
  // C0R3: MODE
  if (c == 0 && r == 3) btnMode = pressed;

  // Camera controls on left cluster (C1)
  if (c == 1 && r == 0) btnCamTiltUp = pressed;     // UP_LEFT
  if (c == 1 && r == 1) btnCamPanRight = pressed;   // RIGHT_LEFT
  if (c == 1 && r == 2) btnCamPanLeft = pressed;    // LEFT_LEFT
  if (c == 1 && r == 3) btnCamTiltDown = pressed;   // DOWN_LEFT
}

void setup() {
  Serial.begin(115200);
  Serial.printf("Free heap at boot: %u\n", (unsigned)ESP.getFreeHeap());
  WiFi.mode(WIFI_STA);
  joystickInit();
  tftInit();
  tftShowLoading(); // cảnh báo không chạm joystick trong khi hiệu chỉnh
  // Hướng dẫn: để tay thả tự nhiên ở vị trí trung tâm rồi hiệu chỉnh
  delay(300);
  // Lấy nhiều mẫu hơn để trung bình nhiễu ADC
  joystickCalibrate(300, 2); // 300 mẫu, 2ms
  // Lọc mạnh hơn: EMA 1/6, median 7 mẫu, deadzone 20 với hysteresis nội bộ
  joystickFilterInit(1, 6, 7, 20);
  keypad.begin();
  keypad.onEvent(onKey);
  
  if (espnowInit()) {
    // Gửi gói khởi tạo giống tham khảo: joystick = 100, defaults set
    joystick_data_t initPkt;
    initPkt.joy1_x = 100;
    initPkt.joy1_y = 100;
    initPkt.joy2_x = 100;
    initPkt.joy2_y = 100;
    initPkt.speed  = g_speed;
    initPkt.height = g_height;
    initPkt.length = g_length;
    initPkt.mode   = g_mode;
    initPkt.cam_pan  = g_camPan;
    initPkt.cam_tilt = g_camTilt;
    espnowSend((const uint8_t*)&initPkt, sizeof(initPkt));
  }
  
  // Initial display of control parameters
  tftDisplayControlParams(g_speed, g_height, g_length, g_mode, g_selectedParam, g_dirX, g_dirY, g_mq2_value);
  
  // Register sensor data callback (optional - can show MQ-2 separately if needed)
  espnowOnSensorReceive([](const sensor_data_t& data) {
    g_mq2_value = data.mq2_value;
    Serial.printf("MQ-2: %u\n", data.mq2_value);
  });
  
  Serial.printf("Free heap after init: %u\n", (unsigned)ESP.getFreeHeap());
}

void loop() {
  int x1, y1, x2, y2;
  readJoystick1Filtered(x1, y1);
  readJoystick2Filtered(x2, y2);

  keypad.scan();
  
  // Button state tracking for edge detection
  static bool prevSelectBtn = false;
  static bool prevIncreaseBtn = false;
  static bool prevDecreaseBtn = false;
  static bool prevModeBtn = false;
  static bool prevCamPanRight = false;
  static bool prevCamPanLeft = false;
  static bool prevCamTiltUp = false;
  static bool prevCamTiltDown = false;
  static uint32_t increaseFirstPressMs = 0; // Thời điểm bắt đầu nhấn giữ nút tăng
  static uint32_t decreaseFirstPressMs = 0; // Thời điểm bắt đầu nhấn giữ nút giảm
  static uint32_t increaseLastUpdateMs = 0;
  static uint32_t decreaseLastUpdateMs = 0;
  static uint32_t camPanRightFirstMs = 0;
  static uint32_t camPanRightLastMs = 0;
  static uint32_t camPanLeftFirstMs = 0;
  static uint32_t camPanLeftLastMs = 0;
  static uint32_t camTiltUpFirstMs = 0;
  static uint32_t camTiltUpLastMs = 0;
  static uint32_t camTiltDownFirstMs = 0;
  static uint32_t camTiltDownLastMs = 0;
  static bool displayNeedsUpdate = false;
  static uint8_t prevDirX = 100;
  static uint8_t prevDirY = 100;
  static uint16_t prevMQ2 = 0;
  static uint32_t lastSendMs = 0;
  static uint32_t lastInputChangeMs = 0;
  
  // Step configuration
  const uint8_t STEP_SINGLE = 1;      // Step khi nhấn một lần
  const uint8_t STEP_HOLD = 5;         // Step khi giữ nút
  const uint32_t HOLD_DELAY_MS = 500; // Sau 500ms giữ nút thì dùng step lớn hơn
  const uint32_t HOLD_REPEAT_MS = 100; // Lặp lại mỗi 100ms khi giữ nút
  const uint8_t CAMERA_MIN_VALUE = 0;
  const uint8_t CAMERA_MAX_VALUE = 200;
  
  uint32_t now = millis();
  
  // Handle parameter selection (C0R0 - UP_RIGHT)
  if (btnSelect && !prevSelectBtn) {
    g_selectedParam = (g_selectedParam + 1) % 3; // Cycle: speed -> height -> length -> speed
    displayNeedsUpdate = true;
    const char* paramName = (g_selectedParam == 0) ? "Speed" : (g_selectedParam == 1) ? "Height" : "Length";
    Serial.printf(">>> Chon tham so: %s\n", paramName);
  }
  prevSelectBtn = btnSelect;
  
  // Handle increase (C0R1 - RIGHT_RIGHT)
  if (btnIncrease && !prevIncreaseBtn) {
    // Lần nhấn đầu tiên - luôn tăng 1 đơn vị
    increaseFirstPressMs = now;
    increaseLastUpdateMs = now;
    uint8_t step = STEP_SINGLE;
    const char* paramName = (g_selectedParam == 0) ? "Speed" : (g_selectedParam == 1) ? "Height" : "Length";
    if (g_selectedParam == 0) {
      uint8_t oldSpeed = g_speed;
      g_speed = constrain(g_speed + step, 0, 255);
      Serial.printf(">>> %s: %u -> %u (+%u)\n", paramName, oldSpeed, g_speed, step);
    } else if (g_selectedParam == 1) {
      uint8_t oldHeight = g_height;
      g_height = constrain(g_height + step, 0, 255);
      Serial.printf(">>> %s: %u -> %u (+%u)\n", paramName, oldHeight, g_height, step);
    } else if (g_selectedParam == 2) {
      uint8_t oldLength = g_length;
      g_length = constrain(g_length + step, 0, 255);
      Serial.printf(">>> %s: %u -> %u (+%u)\n", paramName, oldLength, g_length, step);
    }
    displayNeedsUpdate = true;
  } else if (btnIncrease && prevIncreaseBtn) {
    // Đang giữ nút (đã nhấn từ lần trước)
    uint32_t holdDuration = now - increaseFirstPressMs;
    if (holdDuration > HOLD_DELAY_MS) {
      // Sau khi giữ > 500ms, tự động tăng với step lớn hơn
      if (now - increaseLastUpdateMs >= HOLD_REPEAT_MS) {
        uint8_t step = STEP_HOLD;
        const char* paramName = (g_selectedParam == 0) ? "Speed" : (g_selectedParam == 1) ? "Height" : "Length";
        if (g_selectedParam == 0) {
          uint8_t oldSpeed = g_speed;
          g_speed = constrain(g_speed + step, 0, 255);
          Serial.printf(">>> %s: %u -> %u (+%u hold)\n", paramName, oldSpeed, g_speed, step);
        } else if (g_selectedParam == 1) {
          uint8_t oldHeight = g_height;
          g_height = constrain(g_height + step, 0, 255);
          Serial.printf(">>> %s: %u -> %u (+%u hold)\n", paramName, oldHeight, g_height, step);
        } else if (g_selectedParam == 2) {
          uint8_t oldLength = g_length;
          g_length = constrain(g_length + step, 0, 255);
          Serial.printf(">>> %s: %u -> %u (+%u hold)\n", paramName, oldLength, g_length, step);
        }
        displayNeedsUpdate = true;
        increaseLastUpdateMs = now;
      }
    }
  } else if (!btnIncrease && prevIncreaseBtn) {
    // Vừa thả nút - reset để lần nhấn tiếp theo là nhấn mới
    increaseFirstPressMs = 0;
  }
  prevIncreaseBtn = btnIncrease;
  
  // Handle decrease (C0R2 - LEFT_RIGHT)
  if (btnDecrease && !prevDecreaseBtn) {
    // Lần nhấn đầu tiên - luôn giảm 1 đơn vị
    decreaseFirstPressMs = now;
    decreaseLastUpdateMs = now;
    uint8_t step = STEP_SINGLE;
    const char* paramName = (g_selectedParam == 0) ? "Speed" : (g_selectedParam == 1) ? "Height" : "Length";
    if (g_selectedParam == 0) {
      uint8_t oldSpeed = g_speed;
      g_speed = constrain(g_speed - step, 0, 255);
      Serial.printf(">>> %s: %u -> %u (-%u)\n", paramName, oldSpeed, g_speed, step);
    } else if (g_selectedParam == 1) {
      uint8_t oldHeight = g_height;
      g_height = constrain(g_height - step, 0, 255);
      Serial.printf(">>> %s: %u -> %u (-%u)\n", paramName, oldHeight, g_height, step);
    } else if (g_selectedParam == 2) {
      uint8_t oldLength = g_length;
      g_length = constrain(g_length - step, 0, 255);
      Serial.printf(">>> %s: %u -> %u (-%u)\n", paramName, oldLength, g_length, step);
    }
    displayNeedsUpdate = true;
  } else if (btnDecrease && prevDecreaseBtn) {
    // Đang giữ nút (đã nhấn từ lần trước)
    uint32_t holdDuration = now - decreaseFirstPressMs;
    if (holdDuration > HOLD_DELAY_MS) {
      // Sau khi giữ > 500ms, tự động giảm với step lớn hơn
      if (now - decreaseLastUpdateMs >= HOLD_REPEAT_MS) {
        uint8_t step = STEP_HOLD;
        const char* paramName = (g_selectedParam == 0) ? "Speed" : (g_selectedParam == 1) ? "Height" : "Length";
        if (g_selectedParam == 0) {
          uint8_t oldSpeed = g_speed;
          g_speed = constrain(g_speed - step, 0, 255);
          Serial.printf(">>> %s: %u -> %u (-%u hold)\n", paramName, oldSpeed, g_speed, step);
        } else if (g_selectedParam == 1) {
          uint8_t oldHeight = g_height;
          g_height = constrain(g_height - step, 0, 255);
          Serial.printf(">>> %s: %u -> %u (-%u hold)\n", paramName, oldHeight, g_height, step);
        } else if (g_selectedParam == 2) {
          uint8_t oldLength = g_length;
          g_length = constrain(g_length - step, 0, 255);
          Serial.printf(">>> %s: %u -> %u (-%u hold)\n", paramName, oldLength, g_length, step);
        }
        displayNeedsUpdate = true;
        decreaseLastUpdateMs = now;
      }
    }
  } else if (!btnDecrease && prevDecreaseBtn) {
    // Vừa thả nút - reset để lần nhấn tiếp theo là nhấn mới
    decreaseFirstPressMs = 0;
  }
  prevDecreaseBtn = btnDecrease;
  
  // Handle mode toggle (C0R3 - DOWN_RIGHT)
  if (btnMode && !prevModeBtn) {
    g_mode ^= 1;
    displayNeedsUpdate = true;
    Serial.printf(">>> Mode: %u\n", g_mode);
    // Khi chuyển mode, ép hướng về tâm và gửi lại gói trung tâm để RX dừng ngay
    g_dirX = 100;
    g_dirY = 100;
    lastSendMs = 0; // ép gửi ở nhịp kế tiếp
  }
  prevModeBtn = btnMode;

  auto adjustCamera = [&](uint8_t &value, int delta, const char *label) {
    uint8_t oldValue = value;
    int newValue = constrain((int)value + delta, CAMERA_MIN_VALUE, CAMERA_MAX_VALUE);
    if (oldValue != newValue) {
      value = (uint8_t)newValue;
      displayNeedsUpdate = true;
      Serial.printf(">>> %s: %u -> %u (%+d)\n", label, oldValue, value, delta);
    }
  };

  auto handleCameraButton = [&](volatile bool &btnState, bool &prevState, uint32_t &firstPressMs,
                                uint32_t &lastRepeatMs, int delta, const char *label, uint8_t &valueRef) {
    if (btnState && !prevState) {
      firstPressMs = now;
      lastRepeatMs = now;
      adjustCamera(valueRef, delta * STEP_SINGLE, label);
    } else if (btnState && prevState) {
      uint32_t holdDuration = now - firstPressMs;
      if (holdDuration > HOLD_DELAY_MS && now - lastRepeatMs >= HOLD_REPEAT_MS) {
        adjustCamera(valueRef, delta * STEP_HOLD, label);
        lastRepeatMs = now;
      }
    } else if (!btnState && prevState) {
      firstPressMs = 0;
    }
    prevState = btnState;
  };

  handleCameraButton(btnCamPanRight, prevCamPanRight, camPanRightFirstMs, camPanRightLastMs, +1, "Cam Pan", g_camPan);
  handleCameraButton(btnCamPanLeft,  prevCamPanLeft,  camPanLeftFirstMs,  camPanLeftLastMs,  -1, "Cam Pan", g_camPan);
  handleCameraButton(btnCamTiltUp,   prevCamTiltUp,   camTiltUpFirstMs,   camTiltUpLastMs,   +1, "Cam Tilt", g_camTilt);
  handleCameraButton(btnCamTiltDown, prevCamTiltDown, camTiltDownFirstMs, camTiltDownLastMs, -1, "Cam Tilt", g_camTilt);
  
  // Update TFT display if needed
  if (displayNeedsUpdate) {
    tftDisplayControlParams(g_speed, g_height, g_length, g_mode, g_selectedParam, g_dirX, g_dirY, g_mq2_value);
    displayNeedsUpdate = false;
  }
  
  // Send joystick data
  if (espnowIsReady() && now - lastSendMs >= 100) {
    lastSendMs = now;
    joystick_data_t pkt;
    // Chuẩn hoá quanh tâm -> thang 0..200, trung tâm = 100
    int c1x, c1y, c2x, c2y;
    joystickGetCenters(c1x, c1y, c2x, c2y);
    auto mapTo200Center100 = [](int raw, int center){
      int off = raw - center; // khoảng -~2048..+~2048
      long scaled = map(off, -2048, 2048, -100, 100); // -100..100
      int value = 100 + (int)scaled; // 0..200
      return (uint8_t)constrain(value, 0, 200);
    };
    pkt.joy1_y = mapTo200Center100(x1, c1x);
    pkt.joy1_x = mapTo200Center100(y1, c1y);
    pkt.joy2_y = mapTo200Center100(x2, c2x);
    pkt.joy2_x = mapTo200Center100(y2, c2y);

    // Snap nhỏ quanh tâm để tránh trôi khi không chạm joystick
    // Deadband sau lọc: joy1 dùng ±6, joy2 rộng hơn (±12) để triệt trôi
    auto snapCenterJoy1 = [](uint8_t v) -> uint8_t {
      int diff = (int)v - 100;
      if (abs(diff) <= 6) return 100;
      return v;
    };
    auto snapCenterJoy2 = [](uint8_t v) -> uint8_t {
      int diff = (int)v - 100;
      if (abs(diff) <= 12) return 100;
      return v;
    };
    pkt.joy1_x = snapCenterJoy1(pkt.joy1_x);
    pkt.joy1_y = snapCenterJoy1(pkt.joy1_y);
    pkt.joy2_x = snapCenterJoy2(pkt.joy2_x);
    pkt.joy2_y = snapCenterJoy2(pkt.joy2_y);
    pkt.speed  = g_speed;
    pkt.height = g_height;
    pkt.length = g_length;
    pkt.mode   = g_mode;
    pkt.cam_pan  = g_camPan;
    pkt.cam_tilt = g_camTilt;
    pkt.seq = ++g_seq;

    // Lưu hướng di chuyển cho hiển thị (joy1: x=lat, y=fwd)
    g_dirX = pkt.joy1_x;
    g_dirY = pkt.joy1_y;

    // Nếu hướng thay đổi đáng kể thì cần cập nhật màn hình
    if (abs((int)g_dirX - (int)prevDirX) > 3 || abs((int)g_dirY - (int)prevDirY) > 3) {
      displayNeedsUpdate = true;
      prevDirX = g_dirX;
      prevDirY = g_dirY;
      lastInputChangeMs = now;
    }

    bool sent = espnowSendIfChanged(pkt);
  }

  // Cập nhật màn hình khi nhận sensor MQ-2 mới
  if (g_mq2_value != prevMQ2) {
    displayNeedsUpdate = true;
    prevMQ2 = g_mq2_value;
    lastInputChangeMs = now;
  }

  // Heartbeat/auto-stop: nếu không có thay đổi nhập liệu trong 300ms, gửi gói trung tâm
  if (espnowIsReady() && (millis() - lastInputChangeMs) > 300 && (millis() - lastSendMs) > 150) {
    joystick_data_t hb = {};
    hb.seq = ++g_seq;
    hb.joy1_x = 100; hb.joy1_y = 100;
    hb.joy2_x = 100; hb.joy2_y = 100;
    hb.speed = g_speed; hb.height = g_height; hb.length = g_length; hb.mode = g_mode;
    hb.cam_pan = g_camPan; hb.cam_tilt = g_camTilt;
    espnowSend((const uint8_t*)&hb, sizeof(hb));
    lastSendMs = millis();
  }

  delay(5);
}

// Không dùng thêm hàm phụ ở ví dụ này