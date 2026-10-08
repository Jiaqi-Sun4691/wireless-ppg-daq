#include <WiFi.h>
#include <esp_now.h>

uint8_t receiverMac[] = {0x44, 0x1D, 0x64, 0xD4, 0xF2, 0x30};


// ---- 发送间隔、无线速率：在烧录页里选，烧录时自动改下面两行，格式别动 ----
// 发送间隔比 Master 的采样间隔短一点（几块板各短几毫秒、互相错开）：Master 每次
// 取值时都有新数据，又不多发——无线带宽紧，多发的包只会增加碰撞。
#define SEND_INTERVAL_MS 46
// ESP-NOW 的空中速率（Mbps）。1 是 ESP-NOW 的默认值，最稳、传得最远；2 / 6 / 12
// 每个包占用的空中时间更短，但抗干扰差、传得近。
#define ESPNOW_RATE_MBPS 1

#if ESPNOW_RATE_MBPS == 2
#define ESPNOW_PHYMODE WIFI_PHY_MODE_11B
#define ESPNOW_PHY_RATE WIFI_PHY_RATE_2M_L
#elif ESPNOW_RATE_MBPS == 6
#define ESPNOW_PHYMODE WIFI_PHY_MODE_11G
#define ESPNOW_PHY_RATE WIFI_PHY_RATE_6M
#elif ESPNOW_RATE_MBPS == 12
#define ESPNOW_PHYMODE WIFI_PHY_MODE_11G
#define ESPNOW_PHY_RATE WIFI_PHY_RATE_12M
#elif ESPNOW_RATE_MBPS != 1
#error "ESPNOW_RATE_MBPS 只能是 1、2、6、12"
#endif

// 发给 Master 用多快的空中速率。1 Mbps 什么都不用设。
void applyEspNowRate() {
#if ESPNOW_RATE_MBPS != 1
  esp_now_rate_config_t rate = {};
  rate.phymode = ESPNOW_PHYMODE;
  rate.rate = ESPNOW_PHY_RATE;
  if (esp_now_set_peer_rate_config(receiverMac, &rate) != ESP_OK) {
    Serial.println("Set ESP-NOW rate failed, using 1 Mbps");
  }
#endif
}

#define FINGER_PPG_PIN 35

// Battery voltage must NEVER be connected directly to an ESP32 ADC pin.
// Use a voltage divider. For two equal resistors the ratio is 2.0.
#define BATTERY_MONITOR_ENABLED 0
#define BATTERY_ADC_PIN 34
#define BATTERY_DIVIDER_RATIO 2.0f

static const uint8_t PACKET_MAGIC = 0xA7;
static const uint8_t NODE_FINGER = 0;
static const uint8_t FLAG_PPG_OK = 0x01;
static const uint8_t FLAG_BATTERY_VALID = 0x04;

struct __attribute__((packed)) PPGPacketV2 {
  uint8_t magic;
  uint8_t nodeId;
  uint8_t flags;
  uint8_t reserved;
  uint32_t sequence;
  uint16_t batteryMv;
  int32_t ppg;
};

static_assert(sizeof(PPGPacketV2) == 14, "Unexpected PPGPacketV2 padding");
uint32_t sequenceNumber = 0;
uint16_t cachedBatteryMv = 0;
uint32_t lastBatteryReadMs = 0;

uint16_t readBatteryMv(uint32_t now) {
#if BATTERY_MONITOR_ENABLED
  if (now - lastBatteryReadMs >= 1000 || lastBatteryReadMs == 0) {
    lastBatteryReadMs = now;
    cachedBatteryMv = (uint16_t)(analogReadMilliVolts(BATTERY_ADC_PIN) * BATTERY_DIVIDER_RATIO);
  }
  return cachedBatteryMv;
#else
  return 0;
#endif
}

void setup() {
  Serial.begin(115200);
  pinMode(FINGER_PPG_PIN, INPUT);
#if BATTERY_MONITOR_ENABLED
  pinMode(BATTERY_ADC_PIN, INPUT);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
#endif
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Add peer failed");
    return;
  }
  applyEspNowRate();
  Serial.println("Finger monitor firmware ready");
}

uint32_t lastSendMs = 0;

void loop() {
  uint32_t now = millis();
  if (now - lastSendMs < SEND_INTERVAL_MS) {
    delay(1);
    return;
  }
  lastSendMs = now;
  int ppg = analogRead(FINGER_PPG_PIN);
  PPGPacketV2 packet = {};
  packet.magic = PACKET_MAGIC;
  packet.nodeId = NODE_FINGER;
  packet.sequence = ++sequenceNumber;
  packet.ppg = ppg;
  if (ppg > 5 && ppg < 4090) packet.flags |= FLAG_PPG_OK;
#if BATTERY_MONITOR_ENABLED
  packet.flags |= FLAG_BATTERY_VALID;
#endif
  packet.batteryMv = readBatteryMv(now);
  esp_now_send(receiverMac, (uint8_t *)&packet, sizeof(packet));
}
