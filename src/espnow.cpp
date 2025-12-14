#include "espnow.h"
#include <WiFi.h>
#include <esp_now.h>

static uint8_t broadcastAddress[6] = {0x14, 0x08, 0x08, 0xAC, 0x7C, 0x5C};
static EspNowRecvCallback g_recv_cb = nullptr;
static EspNowSensorCallback g_sensor_cb = nullptr;
static bool g_peer_added = false;
static bool g_ready = false;
static joystick_data_t g_last_sent = {};
static const uint8_t THRESHOLD = 3; // giống dự án tham chiếu

static void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  (void)mac_addr;
  (void)status;
}

static void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  // Distinguish packet types by length
  if (len == sizeof(sensor_data_t)) {
    // Sensor data packet
    sensor_data_t* sensorData = (sensor_data_t*)incomingData;
    if (sensorData->type == 1 && g_sensor_cb) {
      g_sensor_cb(*sensorData);
    }
  } else if (len == sizeof(joystick_data_t)) {
    // Joystick data packet (not used on TX, but handle for compatibility)
    if (g_recv_cb) g_recv_cb(mac, incomingData, len);
  }
}

bool espnowInit() {
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    return false;
  }
  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;  // current WiFi channel
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) == ESP_OK) {
    g_peer_added = true;
  } else {
    g_peer_added = false;
    return false;
  }
  g_ready = true;
  
  // Print TX MAC address for reference
  uint8_t macAddr[6];
  WiFi.macAddress(macAddr);
  Serial.print("TX MAC Address: ");
  for (int i = 0; i < 6; i++) {
    if (macAddr[i] < 0x10) Serial.print("0");
    Serial.print(macAddr[i], HEX);
    if (i < 5) Serial.print(":");
  }
  Serial.println();
  
  return true;
}

bool espnowSend(const uint8_t* data, size_t len) {
  if (!g_peer_added) return false;
  esp_err_t res = esp_now_send(broadcastAddress, data, len);
  return res == ESP_OK;
}

void espnowOnReceive(EspNowRecvCallback cb) {
  g_recv_cb = cb;
}

void espnowOnSensorReceive(EspNowSensorCallback cb) {
  g_sensor_cb = cb;
}

bool espnowIsReady() { return g_ready && g_peer_added; }

bool espnowSendIfChanged(const joystick_data_t& pkt) {
  // Kiểm tra thay đổi đáng kể hoặc vừa về trung tâm
  bool centered = (pkt.joy1_x == 100) && (pkt.joy1_y == 100) && (pkt.joy2_x == 100) && (pkt.joy2_y == 100);
  bool significant = (
    pkt.seq != g_last_sent.seq || // luôn gửi heartbeat mới
    abs((int)pkt.joy1_x - (int)g_last_sent.joy1_x) > THRESHOLD ||
    abs((int)pkt.joy1_y - (int)g_last_sent.joy1_y) > THRESHOLD ||
    abs((int)pkt.joy2_x - (int)g_last_sent.joy2_x) > THRESHOLD ||
    abs((int)pkt.joy2_y - (int)g_last_sent.joy2_y) > THRESHOLD ||
    pkt.speed  != g_last_sent.speed ||
    pkt.height != g_last_sent.height ||
    pkt.length != g_last_sent.length ||
    pkt.mode   != g_last_sent.mode ||
    pkt.cam_pan  != g_last_sent.cam_pan ||
    pkt.cam_tilt != g_last_sent.cam_tilt
  );
  static bool wasCentered = false;
  bool justCentered = (!wasCentered && centered);
  if (significant || justCentered) {
    if (espnowSend((const uint8_t*)&pkt, sizeof(pkt))) {
      g_last_sent = pkt;
      wasCentered = centered;
      return true;
    }
  }
  wasCentered = centered;
  return false;
}


