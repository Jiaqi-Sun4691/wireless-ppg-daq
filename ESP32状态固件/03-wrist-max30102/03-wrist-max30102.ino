// Wrist 从机固件 · MAX30102 版
//
// 和 Pulse Sensor 版（03-wrist-monitor）发一模一样的数据包，Master 不用改。区别只有两处：
//   * PPG 换成 MAX30102（I²C 数字传感器，地址 0x57），发的是红外那一路的 18 位原始值
//   * flags 里置 FLAG_SENSOR_MAX30102，界面据此知道这一路是 MAX30102
//
// 接线（详见同目录上一层的 接线说明.md）：
//   MAX30102  VIN → 3V3   GND → GND   SDA → GPIO21   SCL → GPIO22   INT 不用接
//   和六轴 IMU 并在同一组 SDA/SCL 上：MAX30102 地址 0x57，IMU 0x23，不冲突
//
// receiverMac 那一行烧录时会被自动换成 Master 的 MAC，这里的值无所谓，格式别动。

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>

uint8_t receiverMac[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};


// ---- 发送间隔、无线速率：在烧录页里选，烧录时自动改下面两行，格式别动 ----
// 发送间隔比 Master 的采样间隔短一点（几块板各短几毫秒、互相错开）：Master 每次
// 取值时都有新数据，又不多发——无线带宽紧，多发的包只会增加碰撞。
#define SEND_INTERVAL_MS 43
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

#define SDA_PIN 21
#define SCL_PIN 22
#define IMU_ADDR 0x23
#define REG_ACCEL_X_L 0x04
#define REG_GYRO_X_L 0x0A

// ---- MAX30102 设置 ----
// 读数接近 262143（满量程）就把 LED_CURRENT 调小；脉搏起伏太小就调大。
#define PPG_ADDR 0x57
#define LED_CURRENT 0x24      // 每格 0.2 mA：0x24 = 7.2 mA，最大 0xFF = 51 mA
#define ADC_RANGE 2           // 0=2048 nA，1=4096，2=8192，3=16384。越大越不容易饱和
#define SAMPLE_RATE 2         // 0=50，1=100，2=200，3=400 次/秒（芯片内部采样）
#define SAMPLE_AVERAGE 2      // 0=1，1=2，2=4，3=8 次平均成一个 → 200÷4 = 每秒 50 个样本

// Battery voltage must NEVER be connected directly to an ESP32 ADC pin.
// Use a voltage divider. For two equal resistors the ratio is 2.0.
#define BATTERY_MONITOR_ENABLED 0
#define BATTERY_ADC_PIN 34
#define BATTERY_DIVIDER_RATIO 2.0f

static const uint8_t PACKET_MAGIC = 0xA7;
static const uint8_t NODE_WRIST = 1;
static const uint8_t FLAG_PPG_OK = 0x01;
static const uint8_t FLAG_IMU_OK = 0x02;
static const uint8_t FLAG_BATTERY_VALID = 0x04;
static const uint8_t FLAG_SENSOR_MAX30102 = 0x08;

struct __attribute__((packed)) WristPacketV2 {
  uint8_t magic;
  uint8_t nodeId;
  uint8_t flags;
  uint8_t reserved;
  uint32_t sequence;
  uint16_t batteryMv;
  int32_t ppg;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
};

static_assert(sizeof(WristPacketV2) == 26, "Unexpected WristPacketV2 padding");

// ---- MAX30102 寄存器 ----
static const uint8_t REG_FIFO_WR_PTR = 0x04;
static const uint8_t REG_OVF_COUNTER = 0x05;
static const uint8_t REG_FIFO_RD_PTR = 0x06;
static const uint8_t REG_FIFO_DATA = 0x07;
static const uint8_t REG_FIFO_CONFIG = 0x08;
static const uint8_t REG_MODE_CONFIG = 0x09;
static const uint8_t REG_SPO2_CONFIG = 0x0A;
static const uint8_t REG_LED1_PA = 0x0C;      // 红光
static const uint8_t REG_LED2_PA = 0x0D;      // 红外
static const uint8_t REG_PART_ID = 0xFF;
static const uint8_t MAX30102_PART_ID = 0x15;
static const int32_t PPG_SATURATED = 260000;  // 18 位满量程是 262143
static const uint32_t PPG_STALE_MS = 200;     // 这么久没有新样本，PPG_OK 就清掉
static const uint32_t PPG_LOST_MS = 1000;     // 这么久都读不到，当作掉线，回去重新初始化

bool ppgReady = false;
int32_t lastIr = 0;
uint32_t lastPpgSampleMs = 0;
uint32_t lastPpgInitMs = 0;
uint32_t sequenceNumber = 0;
uint16_t cachedBatteryMv = 0;
uint32_t lastBatteryReadMs = 0;

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buffer, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buffer[i] = Wire.read();
  return true;
}

bool ppgBegin() {
  uint8_t id = 0;
  if (!i2cRead(PPG_ADDR, REG_PART_ID, &id, 1) || id != MAX30102_PART_ID) return false;
  i2cWrite(PPG_ADDR, REG_MODE_CONFIG, 0x40);            // 软复位
  for (int i = 0; i < 20; i++) {                          // 复位位自己清零才算完成
    delay(5);
    uint8_t mode = 0x40;
    if (i2cRead(PPG_ADDR, REG_MODE_CONFIG, &mode, 1) && !(mode & 0x40)) break;
  }
  bool ok = true;
  // FIFO：几次平均成一个样本；满了循环覆盖旧的（读得慢也不会卡住）。
  ok = i2cWrite(PPG_ADDR, REG_FIFO_CONFIG, (SAMPLE_AVERAGE << 5) | 0x10) && ok;
  // 量程、采样率、脉宽 411 µs（= 18 位分辨率）。
  ok = i2cWrite(PPG_ADDR, REG_SPO2_CONFIG, (ADC_RANGE << 5) | (SAMPLE_RATE << 2) | 0x03) && ok;
  ok = i2cWrite(PPG_ADDR, REG_LED1_PA, LED_CURRENT) && ok;
  ok = i2cWrite(PPG_ADDR, REG_LED2_PA, LED_CURRENT) && ok;
  ok = i2cWrite(PPG_ADDR, REG_FIFO_WR_PTR, 0) && ok;
  ok = i2cWrite(PPG_ADDR, REG_OVF_COUNTER, 0) && ok;
  ok = i2cWrite(PPG_ADDR, REG_FIFO_RD_PTR, 0) && ok;
  // SpO2 模式：红光、红外轮流亮，两路都采。现在只发红外，以后要红光不用改芯片设置。
  ok = i2cWrite(PPG_ADDR, REG_MODE_CONFIG, 0x03) && ok;
  return ok;
}

// 把 FIFO 里攒下的新样本全读出来，红外取平均。没有新样本返回 false。
bool ppgReadAverage(int32_t &ir) {
  uint8_t pointers[3];                  // 写指针、溢出计数、读指针，地址连着
  if (!i2cRead(PPG_ADDR, REG_FIFO_WR_PTR, pointers, 3)) return false;
  int available = (pointers[0] - pointers[2]) & 0x1F;
  if (pointers[1] > 0) available = 32;  // 溢出过：FIFO 满了，写指针追上了读指针
  if (available == 0) return false;
  int64_t sum = 0;
  int count = 0;
  uint8_t sample[6];                    // 红光 3 字节，然后红外 3 字节
  for (int i = 0; i < available; i++) {
    if (!i2cRead(PPG_ADDR, REG_FIFO_DATA, sample, 6)) break;
    sum += (((int32_t)sample[3] << 16) | ((int32_t)sample[4] << 8) | sample[5]) & 0x3FFFF;
    count++;
  }
  if (count == 0) return false;
  ir = (int32_t)(sum / count);
  return true;
}

void updatePpg(uint32_t now) {
  if (!ppgReady) {
    // 没找到芯片（没接、线松）就每秒重试一次，插好就能用，不用重启。
    if (lastPpgInitMs == 0 || now - lastPpgInitMs >= 1000) {
      lastPpgInitMs = now;
      ppgReady = ppgBegin();
      if (ppgReady) {
        lastPpgSampleMs = now;
        Serial.println("MAX30102 ready");
      }
    }
    return;
  }
  int32_t ir;
  if (ppgReadAverage(ir)) {
    lastIr = ir;
    lastPpgSampleMs = now;
  } else if (now - lastPpgSampleMs > PPG_LOST_MS) {
    ppgReady = false;
    Serial.println("MAX30102 lost, retrying");
  }
}

bool ppgOk(uint32_t now) {
  return ppgReady && now - lastPpgSampleMs <= PPG_STALE_MS && lastIr > 0 && lastIr < PPG_SATURATED;
}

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

int16_t bytesToInt16(uint8_t lowByte, uint8_t highByte) {
  return (int16_t)((highByte << 8) | lowByte);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);      // 和 IMU 共用总线，沿用 IMU 原来的 100 kHz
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
  updatePpg(millis());
  Serial.println("Wrist monitor firmware ready (MAX30102)");
}

uint32_t lastSampleTime = 0;

void loop() {
  uint32_t now = millis();
  if (now - lastSampleTime < SEND_INTERVAL_MS) {
    delay(1);
    return;
  }
  lastSampleTime = now;

  updatePpg(now);
  WristPacketV2 packet = {};
  packet.magic = PACKET_MAGIC;
  packet.nodeId = NODE_WRIST;
  packet.sequence = ++sequenceNumber;
  packet.ppg = lastIr;
  packet.flags = FLAG_SENSOR_MAX30102;
  if (ppgOk(now)) packet.flags |= FLAG_PPG_OK;

  uint8_t accBuf[6];
  uint8_t gyroBuf[6];
  bool accOK = i2cRead(IMU_ADDR, REG_ACCEL_X_L, accBuf, 6);
  bool gyroOK = i2cRead(IMU_ADDR, REG_GYRO_X_L, gyroBuf, 6);
  if (accOK && gyroOK) {
    packet.ax = bytesToInt16(accBuf[0], accBuf[1]);
    packet.ay = bytesToInt16(accBuf[2], accBuf[3]);
    packet.az = bytesToInt16(accBuf[4], accBuf[5]);
    packet.gx = bytesToInt16(gyroBuf[0], gyroBuf[1]);
    packet.gy = bytesToInt16(gyroBuf[2], gyroBuf[3]);
    packet.gz = bytesToInt16(gyroBuf[4], gyroBuf[5]);
    packet.flags |= FLAG_IMU_OK;
  }

#if BATTERY_MONITOR_ENABLED
  packet.flags |= FLAG_BATTERY_VALID;
#endif
  packet.batteryMv = readBatteryMv(now);

  // Send even after a sensor read failure, so the GUI can show:
  // "ESP32 online / IMU failed" instead of incorrectly reporting it offline.
  esp_now_send(receiverMac, (uint8_t *)&packet, sizeof(packet));
}
