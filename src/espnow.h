#pragma once
#include <Arduino.h>

typedef struct __attribute__((packed)) {
    uint16_t seq;      // sequence counter for ordering/heartbeats
    uint8_t joy1_x;
    uint8_t joy1_y;
    uint8_t joy2_x;
    uint8_t joy2_y;
    uint8_t speed;      // Fixed default: 150
    uint8_t height;     // Fixed default: 50
    uint8_t length;     // Fixed default: 50
    uint8_t mode;       // 0/1, toggle bởi nút trái joystick 2 (R2C2)
    uint8_t cam_pan;    // Camera pan 0-200 (100 center)
    uint8_t cam_tilt;   // Camera tilt 0-200 (100 center)
} joystick_data_t;

typedef struct __attribute__((packed)) {
    uint8_t type;      // 1 = sensor data
    uint16_t mq2_value; // MQ-2 sensor value (0-4095)
} sensor_data_t;

// Khởi tạo WiFi (STA) + ESP-NOW và đăng ký peer broadcastAddress
bool espnowInit();
bool espnowIsReady();

// Gửi dữ liệu thô tới peer đã đăng ký
bool espnowSend(const uint8_t* data, size_t len);
bool espnowSendIfChanged(const joystick_data_t& pkt);

// Đăng ký callback nhận dữ liệu (tuỳ chọn). Nếu không cần, bỏ qua.
typedef void (*EspNowRecvCallback)(const uint8_t* mac, const uint8_t* data, int len);
void espnowOnReceive(EspNowRecvCallback cb);

// Đăng ký callback nhận dữ liệu cảm biến
typedef void (*EspNowSensorCallback)(const sensor_data_t& data);
void espnowOnSensorReceive(EspNowSensorCallback cb);


