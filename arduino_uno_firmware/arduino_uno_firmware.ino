/*
 * =====================================================================
 *  Arduino Uno R3 (预留 ESP32-S3 升级架构) 5舵机机械臂控制固件 v13.0
 * =====================================================================
 *  【支持的 4 种上位机连接模式】
 *    1. USB 高速二进制串口 (115200, 帧头 0xAA)
 *    2. W5500 以太网 UDP   (端口 8888, 帧头 0xAA)
 *    3. Modbus TCP 从站    (端口 502, 标准 FC01/03/05/06/16) -> 上位机或外部 PLC 均可直连
 *    4. Modbus RTU 从站    (串口自动识别从站 ID + CRC16, 标准 FC01/03/05/06/16)
 *
 *  【保留主站能力 & 未来升级 ESP32-S3 自主读写 PLC】
 *    - 当前 Uno R3 已内置 W5500 Modbus TCP 主站函数:
 *        plcMasterReadHR / plcMasterWriteHR / plcMasterReadCoil / plcMasterWriteCoil
 *    - 既可由上位机发 0x70 指令代读写 PLC，也可开启 ENABLE_AUTONOMOUS_MASTER 在板内自主周期读写
 *    - 未来更换 ESP32-S3 时，仅需改选 ESP32-S3 开发板、调整引脚/WiFi，主站接口与寄存器表 100% 通用
 *
 *  【标准 Modbus 寄存器与线圈映射表 (Uno R3 / ESP32-S3 通用)】
 *    保持寄存器 (Holding Registers, FC03/06/16):
 *      HR 0 ~ HR 3  : 目标关节角 J1~J4 (单位 0.01°, 范围 0~27000)
 *      HR 4         : 目标夹爪开合度   (0~100 %)
 *      HR 5         : 控制命令字 (写 1=急停, 2=复位中位, 3=开电位器接管, 4=关电位器接管)
 *      HR 6         : 状态字 (只读: bit0=急停, bit1=电位器接管, bit2=网络就绪, bit3=1表示ESP32)
 *      HR 7         : ADC 最大量程 (只读: Uno R3=1023, ESP32-S3=4095)
 *      HR 10 ~ HR 14: 外置 5 路电位器实时 ADC 原始值 (A0~A4)
 *      HR 20 ~ HR 23: 当前平滑插补执行中的实时角度 J1~J4 (0.01°)
 *      HR 24        : 当前实时夹爪开合度 (0~100 %)
 *    线圈 (Coils, FC01/05):
 *      Coil 0       : 急停锁死 (1=急停, 0=解除)
 *      Coil 1       : 外置 5 路电位器接管使能 (1=电位器接管, 0=上位机/PLC接管)
 *      Coil 2 ~ 9   : 通用数字输出 D2~D9 (D10~D13 保留给 W5500 SPI)
 */

#include <Wire.h>
#include <SPI.h>
#include <EEPROM.h>
#include <Adafruit_PWMServoDriver.h>

#if defined(ESP32)
  // 未来升级 ESP32-S3 时使用板载 Wi-Fi，无需外接 W5500
  #include <WiFi.h>
  #include <WiFiUdp.h>
  #define IS_ESP32_BOARD   1
  #define ADC_MAX_VAL      4095
  const uint8_t POT_PINS[5] = { 1, 2, 4, 5, 6 }; // ESP32-S3 ADC1 (3.3V耐压!)
  // 未来升级 ESP32-S3 填入您的 Wi-Fi 账号密码：
  const char* WIFI_SSID = "Your_WiFi_SSID";
  const char* WIFI_PASS = "Your_WiFi_Password";
  WiFiUDP udp;
  WiFiServer mbServer(502);
  WiFiClient mbSrvClient;
  WiFiClient mbMasterClient;
#else
  // 当前 Arduino Uno R3 + W5500 以太网模块
  #include <Ethernet.h>
  #include <EthernetUdp.h>
  #define IS_ESP32_BOARD   0
  #define ADC_MAX_VAL      1023
  const uint8_t POT_PINS[5] = { A0, A1, A2, A3, A4 }; // Uno R3 5V 模拟口
  byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
  IPAddress localIp(192, 168, 1, 177);
  EthernetUDP udp;
  EthernetServer mbServer(502);
  EthernetClient mbSrvClient;
  EthernetClient mbMasterClient;
#endif

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// ================= 网络与 Modbus 基础配置 =================
#define UDP_LOCAL_PORT     8888   // 二进制高速 UDP 端口
#define MODBUS_TCP_PORT    502    // 标准 Modbus TCP 从站端口
#define MODBUS_SLAVE_ID    1      // 本机 Modbus RTU / TCP 从站站号 (1~247)

// 开启下行为 1 时，控制板将在 loop() 中按周期自主作为 Modbus 主站读写外部 PLC (升级 ESP32-S3 推荐开启)
#define ENABLE_AUTONOMOUS_MASTER  0
IPAddress targetPlcIp(192, 168, 1, 10);
#define TARGET_PLC_PORT    502
#define TARGET_PLC_UNIT    1

bool netInitialized = false;
uint16_t mbTransId = 1;

enum ChannelType : uint8_t { CH_SERIAL = 0, CH_UDP = 1 };
ChannelType lastCmdChannel = CH_SERIAL;
ChannelType potChannel     = CH_SERIAL;
bool potPushAsync          = false; // 仅在二进制 USB/UDP 模式下主动推送 0x81，Modbus 模式下由主站轮询 HR10~14
IPAddress pcUdpIp(0, 0, 0, 0);
uint16_t pcUdpPort = 0;

// ================= RDS3120 舵机参数配置（共 5 个舵机：4运动轴 + 1开合夹爪） =================
#define SERVO_MIN_US       500
#define SERVO_MAX_US       2500
#define SERVO_MAX_ANGLE    270.0  // 若为 180度版本请改为 180.0
#define PWM_FREQ           50

#define NUM_JOINTS         4      // J1~J4 -> PCA9685 CH0~CH3
#define GRIPPER_CH         4      // 夹爪开合 -> PCA9685 CH4
#define GRIPPER_CLOSE_DEG  30.0
#define GRIPPER_OPEN_DEG   120.0

// ================= 外置 5 路电位器状态 =================
bool potModeEnabled = false;
int lastPotAdc[5] = { 512, 512, 512, 512, 512 };
const int POT_DEADBAND = (IS_ESP32_BOARD ? 12 : 3);
unsigned long lastPotPollMs = 0;
const unsigned long POT_POLL_INTERVAL_MS = 40; // 25Hz

// ================= 串口双协议解析（0xAA 二进制帧 + Modbus RTU 从站自动识别） =================
#define FRAME_HEADER       0xAA
#define MAX_PAYLOAD        28

enum RxState : uint8_t { WAIT_HEADER, WAIT_LEN, WAIT_CMD, WAIT_PAYLOAD, WAIT_CHK };
RxState rxState = WAIT_HEADER;
uint8_t rxLen = 0, rxCmd = 0, rxPos = 0, rxChk = 0;
uint8_t rxPayload[MAX_PAYLOAD];
uint8_t txBuf[32];

// Modbus RTU 从站接收缓冲
uint8_t rtuBuf[32];
uint8_t rtuLen = 0;
unsigned long lastRtuRxMs = 0;

// ================= 运动与平滑插补变量 =================
float currentAngles[NUM_JOINTS] = {135.0, 135.0, 135.0, 135.0};
float targetAngles[NUM_JOINTS]  = {135.0, 135.0, 135.0, 135.0};
float currentGripper = 50.0;
float targetGripper  = 50.0;

const float SMOOTH_FACTOR = 0.20;
const unsigned long UPDATE_INTERVAL_US = 5000; // 5ms 周期微步插补
unsigned long lastUpdateMicros = 0;
bool isEmergencyStop = false;
bool spiInitialized = false;
uint8_t coilOutMask = 0; // 记录 Coil 2~9 (D2~D9) 输出状态

// 函数声明
void setServoAngle(uint8_t ch, float angle);
void setServoUs(uint8_t ch, uint16_t pulseUs);
void readSerialDualProtocol();
void readUdpFrames();
void handleModbusTcpServer();
void dispatchBinaryCommand();
void updateServosSmoothly();
void updatePotentiometers();
uint16_t calcModbusCrc16(const uint8_t* buf, uint8_t len);
bool processModbusPdu(const uint8_t* pdu, uint8_t pduLen, uint8_t* resp, uint8_t& respLen);
bool modbusTcpMasterExchange(IPAddress ip, uint16_t port, uint8_t unit, uint8_t func,
                             uint16_t regAddr, uint16_t valOrCnt, uint8_t* outData, uint8_t& outLen);
void controllerAutonomousMasterLoop();

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(PWM_FREQ);
  Wire.setClock(400000);

  for (int i = 0; i < NUM_JOINTS; i++) {
    setServoAngle(i, currentAngles[i]);
  }
  setServoAngle(GRIPPER_CH, GRIPPER_CLOSE_DEG + (currentGripper / 100.0) * (GRIPPER_OPEN_DEG - GRIPPER_CLOSE_DEG));

  // 读取一次初始电位器值
  for (int i = 0; i < 5; i++) {
    analogRead(POT_PINS[i]);
    lastPotAdc[i] = analogRead(POT_PINS[i]);
  }

#if defined(ESP32)
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long wt0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wt0 < 8000) {
    delay(200);
  }
  netInitialized = (WiFi.status() == WL_CONNECTED);
#else
  Ethernet.init(10); // W5500 CS = D10
  Ethernet.begin(mac, localIp);
  spiInitialized = true;
  netInitialized = (Ethernet.hardwareStatus() != EthernetNoHardware);
#endif

  if (netInitialized) {
    udp.begin(UDP_LOCAL_PORT);
    mbServer.begin();
  }
}

void loop() {
  // 1. 串口双协议非阻塞监听（自动识别 0xAA 二进制帧 与 Modbus RTU 从站帧）
  readSerialDualProtocol();

  // 2. 以太网 / Wi-Fi 双服务监听（UDP 8888 二进制 + TCP 502 Modbus 从站）
  if (netInitialized) {
    readUdpFrames();
    handleModbusTcpServer();
  }

  // 3. 外置 5 路电位器采集（25Hz）
  unsigned long nowMs = millis();
  if (potModeEnabled && (nowMs - lastPotPollMs >= POT_POLL_INTERVAL_MS)) {
    lastPotPollMs = nowMs;
    updatePotentiometers();
  }

  // 4. 控制器自主 Modbus 主站任务钩子（预留给 R3 / 未来 ESP32-S3 自主读写 PLC）
#if ENABLE_AUTONOMOUS_MASTER
  controllerAutonomousMasterLoop();
#endif

  // 5. 5ms 高频平滑微步插补驱动舵机
  unsigned long nowUs = micros();
  if (nowUs - lastUpdateMicros >= UPDATE_INTERVAL_US) {
    lastUpdateMicros = nowUs;
    if (!isEmergencyStop) {
      updateServosSmoothly();
    }
  }
}

// ================= Modbus CRC16 计算 =================
uint16_t calcModbusCrc16(const uint8_t* buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (uint8_t i = 0; i < 8; i++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

// ================= 统一 Modbus 寄存器/线圈读写映射 =================
uint16_t readHoldingReg(uint16_t addr) {
  if (addr < NUM_JOINTS) return (uint16_t)(targetAngles[addr] * 100.0 + 0.5);
  if (addr == 4) return (uint16_t)(targetGripper + 0.5);
  if (addr == 5) return 0;
  if (addr == 6) {
    uint16_t st = 0;
    if (isEmergencyStop) st |= (1 << 0);
    if (potModeEnabled)  st |= (1 << 1);
    if (netInitialized)  st |= (1 << 2);
    if (IS_ESP32_BOARD)  st |= (1 << 3);
    return st;
  }
  if (addr == 7) return (uint16_t)ADC_MAX_VAL;
  if (addr >= 10 && addr <= 14) {
    uint8_t idx = addr - 10;
    if (!potModeEnabled) {
      analogRead(POT_PINS[idx]);
      lastPotAdc[idx] = analogRead(POT_PINS[idx]);
    }
    return (uint16_t)lastPotAdc[idx];
  }
  if (addr >= 20 && addr < 20 + NUM_JOINTS) return (uint16_t)(currentAngles[addr - 20] * 100.0 + 0.5);
  if (addr == 24) return (uint16_t)(currentGripper + 0.5);
  return 0;
}

bool writeHoldingReg(uint16_t addr, uint16_t val) {
  if (addr < NUM_JOINTS) {
    if (!potModeEnabled) {
      isEmergencyStop = false;
      targetAngles[addr] = constrain(val / 100.0, 0.0, SERVO_MAX_ANGLE);
    }
    return true;
  }
  if (addr == 4) {
    if (!potModeEnabled) {
      isEmergencyStop = false;
      targetGripper = constrain((float)val, 0.0, 100.0);
    }
    return true;
  }
  if (addr == 5) {
    if (val == 1) { // 急停
      isEmergencyStop = true;
      for (int i = 0; i < NUM_JOINTS; i++) targetAngles[i] = currentAngles[i];
      targetGripper = currentGripper;
    } else if (val == 2) { // 解除急停回中位
      isEmergencyStop = false;
      potModeEnabled = false;
      potPushAsync = false;
      for (int i = 0; i < NUM_JOINTS; i++) targetAngles[i] = SERVO_MAX_ANGLE * 0.5;
      targetGripper = 50.0;
    } else if (val == 3) { // 开启电位器接管(Modbus轮询模式，不主动推串口)
      isEmergencyStop = false;
      potModeEnabled = true;
      potPushAsync = false;
      for (int i = 0; i < 5; i++) lastPotAdc[i] = -100;
    } else if (val == 4) { // 关闭电位器接管
      potModeEnabled = false;
      potPushAsync = false;
    }
    return true;
  }
  return false;
}

bool readCoilBit(uint16_t addr) {
  if (addr == 0) return isEmergencyStop;
  if (addr == 1) return potModeEnabled;
  if (addr >= 2 && addr <= 9) return (coilOutMask >> (addr - 2)) & 0x01;
  return false;
}

bool writeCoilBit(uint16_t addr, bool state) {
  if (addr == 0) {
    isEmergencyStop = state;
    if (state) {
      for (int i = 0; i < NUM_JOINTS; i++) targetAngles[i] = currentAngles[i];
      targetGripper = currentGripper;
    }
    return true;
  }
  if (addr == 1) {
    potModeEnabled = state;
    potPushAsync = false;
    if (state) {
      isEmergencyStop = false;
      for (int i = 0; i < 5; i++) lastPotAdc[i] = -100;
    }
    return true;
  }
  if (addr >= 2 && addr <= 9) {
    pinMode((uint8_t)addr, OUTPUT);
    digitalWrite((uint8_t)addr, state ? HIGH : LOW);
    if (state) coilOutMask |= (1 << (addr - 2));
    else coilOutMask &= ~(1 << (addr - 2));
    return true;
  }
  return false;
}

// ================= 公共 Modbus PDU 处理核心 (TCP 从站与 RTU 从站共用) =================
bool processModbusPdu(const uint8_t* pdu, uint8_t pduLen, uint8_t* resp, uint8_t& respLen) {
  if (pduLen < 5) return false;
  uint8_t fc = pdu[0];
  uint16_t startAddr = ((uint16_t)pdu[1] << 8) | pdu[2];
  uint16_t qtyOrVal  = ((uint16_t)pdu[3] << 8) | pdu[4];

  if (fc == 0x01) { // Read Coils
    if (qtyOrVal < 1 || qtyOrVal > 16) return false;
    uint8_t byteCnt = (uint8_t)((qtyOrVal + 7) / 8);
    resp[0] = 0x01;
    resp[1] = byteCnt;
    for (uint8_t b = 0; b < byteCnt; b++) resp[2 + b] = 0;
    for (uint16_t i = 0; i < qtyOrVal; i++) {
      if (readCoilBit(startAddr + i)) resp[2 + (i / 8)] |= (1 << (i % 8));
    }
    respLen = 2 + byteCnt;
    return true;
  }
  if (fc == 0x03) { // Read Holding Registers
    if (qtyOrVal < 1 || qtyOrVal > 12) return false;
    resp[0] = 0x03;
    resp[1] = (uint8_t)(qtyOrVal * 2);
    for (uint16_t i = 0; i < qtyOrVal; i++) {
      uint16_t v = readHoldingReg(startAddr + i);
      resp[2 + i * 2]     = (uint8_t)(v >> 8);
      resp[2 + i * 2 + 1] = (uint8_t)(v & 0xFF);
    }
    respLen = 2 + qtyOrVal * 2;
    return true;
  }
  if (fc == 0x05) { // Write Single Coil
    writeCoilBit(startAddr, (qtyOrVal == 0xFF00));
    for (uint8_t i = 0; i < 5; i++) resp[i] = pdu[i];
    respLen = 5;
    return true;
  }
  if (fc == 0x06) { // Write Single Holding Register
    writeHoldingReg(startAddr, qtyOrVal);
    for (uint8_t i = 0; i < 5; i++) resp[i] = pdu[i];
    respLen = 5;
    return true;
  }
  if (fc == 0x10) { // Write Multiple Holding Registers (上位机高频写 HR0~4 控5舵机)
    if (pduLen < 6) return false;
    uint8_t byteCnt = pdu[5];
    if (qtyOrVal < 1 || qtyOrVal > 10 || byteCnt != qtyOrVal * 2 || pduLen < 6 + byteCnt) return false;
    for (uint16_t i = 0; i < qtyOrVal; i++) {
      uint16_t v = ((uint16_t)pdu[6 + i * 2] << 8) | pdu[6 + i * 2 + 1];
      writeHoldingReg(startAddr + i, v);
    }
    for (uint8_t i = 0; i < 5; i++) resp[i] = pdu[i];
    respLen = 5;
    return true;
  }

  // 不支持的功能码返回标准异常响应 (0x01)
  resp[0] = fc | 0x80;
  resp[1] = 0x01;
  respLen = 2;
  return true;
}

// ================= Modbus TCP 从站服务 (端口 502, 持久连接低延迟) =================
void handleModbusTcpServer() {
  if (!mbSrvClient || !mbSrvClient.connected()) {
    if (mbSrvClient) mbSrvClient.stop();
    mbSrvClient = mbServer.available();
  }
  if (mbSrvClient && mbSrvClient.connected() && mbSrvClient.available() >= 7) {
    uint8_t mbap[7];
    mbSrvClient.read(mbap, 7);
    uint16_t lenField = ((uint16_t)mbap[4] << 8) | mbap[5];
    if (lenField < 2 || lenField > 30) {
      mbSrvClient.flush();
      return;
    }
    uint8_t pduLen = (uint8_t)(lenField - 1);
    unsigned long t0 = millis();
    while (mbSrvClient.available() < pduLen) {
      if (millis() - t0 > 120) return;
    }
    uint8_t pdu[30];
    mbSrvClient.read(pdu, pduLen);

    // 站号校验 (支持本机站号或广播/通用 0 / 255)
    uint8_t unit = mbap[6];
    if (unit != MODBUS_SLAVE_ID && unit != 0 && unit != 255) return;

    uint8_t respPdu[30];
    uint8_t respLen = 0;
    if (processModbusPdu(pdu, pduLen, respPdu, respLen)) {
      uint8_t out[37];
      out[0] = mbap[0]; out[1] = mbap[1]; // Transaction ID
      out[2] = 0x00;    out[3] = 0x00;    // Protocol ID
      uint16_t outLenField = (uint16_t)respLen + 1;
      out[4] = (uint8_t)(outLenField >> 8);
      out[5] = (uint8_t)(outLenField & 0xFF);
      out[6] = unit;
      for (uint8_t i = 0; i < respLen; i++) out[7 + i] = respPdu[i];
      mbSrvClient.write(out, 7 + respLen);
    }
  }
}

// ================= Modbus RTU 从站处理 =================
void tryProcessRtuFrame() {
  if (rtuLen < 8) return;
  uint16_t rxCrc = (uint16_t)rtuBuf[rtuLen - 2] | ((uint16_t)rtuBuf[rtuLen - 1] << 8);
  if (calcModbusCrc16(rtuBuf, rtuLen - 2) != rxCrc) return;

  uint8_t respPdu[28];
  uint8_t respLen = 0;
  if (processModbusPdu(&rtuBuf[1], rtuLen - 3, respPdu, respLen)) {
    uint8_t out[32];
    out[0] = rtuBuf[0];
    for (uint8_t i = 0; i < respLen; i++) out[1 + i] = respPdu[i];
    uint16_t crc = calcModbusCrc16(out, 1 + respLen);
    out[1 + respLen] = (uint8_t)(crc & 0xFF);
    out[2 + respLen] = (uint8_t)(crc >> 8);
    Serial.write(out, 3 + respLen);
  }
  rtuLen = 0;
}

uint8_t expectedRtuLength() {
  if (rtuLen < 2) return 0;
  uint8_t fc = rtuBuf[1];
  if (fc == 0x01 || fc == 0x03 || fc == 0x05 || fc == 0x06) return 8;
  if (fc == 0x10) {
    if (rtuLen < 7) return 0;
    return (uint8_t)(9 + rtuBuf[6]);
  }
  return 0;
}

// ================= 串口双协议接收器 (0xAA 二进制帧 + Modbus RTU 从站) =================
void readSerialDualProtocol() {
  while (Serial.available() > 0) {
    uint8_t b = Serial.read();

    // 优先判断正在接收中的 Modbus RTU 帧
    if (rxState == WAIT_HEADER && rtuLen > 0) {
      if (millis() - lastRtuRxMs > 30) {
        rtuLen = 0;
      } else {
        if (rtuLen < sizeof(rtuBuf)) rtuBuf[rtuLen++] = b;
        lastRtuRxMs = millis();
        uint8_t expLen = expectedRtuLength();
        if (expLen > 0 && rtuLen >= expLen) {
          tryProcessRtuFrame();
          rtuLen = 0;
        }
        continue;
      }
    }

    switch (rxState) {
      case WAIT_HEADER:
        if (b == FRAME_HEADER) {
          rxChk = b; rxState = WAIT_LEN;
        } else if (b == MODBUS_SLAVE_ID) {
          rtuBuf[0] = b; rtuLen = 1; lastRtuRxMs = millis();
        }
        break;
      case WAIT_LEN:
        if (b <= MAX_PAYLOAD) { rxLen = b; rxChk += b; rxState = WAIT_CMD; }
        else { rxState = WAIT_HEADER; }
        break;
      case WAIT_CMD:
        rxCmd = b; rxChk += b; rxPos = 0;
        rxState = (rxLen == 0) ? WAIT_CHK : WAIT_PAYLOAD;
        break;
      case WAIT_PAYLOAD:
        rxPayload[rxPos++] = b; rxChk += b;
        if (rxPos >= rxLen) rxState = WAIT_CHK;
        break;
      case WAIT_CHK:
        if (b == rxChk) {
          lastCmdChannel = CH_SERIAL;
          dispatchBinaryCommand();
        }
        rxState = WAIT_HEADER;
        break;
    }
  }

  // 帧间静默超时兜底处理
  if (rtuLen > 0 && (millis() - lastRtuRxMs > 25)) {
    tryProcessRtuFrame();
    rtuLen = 0;
  }
}

// ================= 二进制帧发送辅助 =================
void sendResponseTo(ChannelType ch, uint8_t cmd, const uint8_t* data, uint8_t len) {
  uint8_t chk = FRAME_HEADER + len + cmd;
  txBuf[0] = FRAME_HEADER;
  txBuf[1] = len;
  txBuf[2] = cmd;
  for (uint8_t i = 0; i < len; i++) {
    txBuf[3 + i] = data[i];
    chk += data[i];
  }
  txBuf[3 + len] = chk;

  if (ch == CH_UDP) {
    if (netInitialized && pcUdpPort != 0) {
      udp.beginPacket(pcUdpIp, pcUdpPort);
      udp.write(txBuf, 4 + len);
      udp.endPacket();
    }
  } else {
    Serial.write(txBuf, 4 + len);
  }
}

void sendResponse(uint8_t cmd, const uint8_t* data, uint8_t len) {
  sendResponseTo(lastCmdChannel, cmd, data, len);
}

void sendAck(uint8_t cmd, uint8_t status = 1) {
  sendResponseTo(lastCmdChannel, cmd, &status, 1);
}

// ================= 外置 5 路电位器采集 =================
void updatePotentiometers() {
  uint8_t resp[10];
  for (int i = 0; i < 5; i++) {
    analogRead(POT_PINS[i]);
    int adc = analogRead(POT_PINS[i]);
    if (abs(adc - lastPotAdc[i]) >= POT_DEADBAND) {
      lastPotAdc[i] = adc;
    } else {
      adc = lastPotAdc[i];
    }
    resp[i * 2]     = (uint8_t)(adc & 0xFF);
    resp[i * 2 + 1] = (uint8_t)(adc >> 8);

    if (!isEmergencyStop) {
      if (i < NUM_JOINTS) {
        targetAngles[i] = (adc / (float)ADC_MAX_VAL) * SERVO_MAX_ANGLE;
      } else {
        targetGripper = (adc / (float)ADC_MAX_VAL) * 100.0;
      }
    }
  }
  if (potPushAsync) {
    sendResponseTo(potChannel, 0x81, resp, 10);
  }
}

// ================= 控制器 Modbus TCP 主站收发核心 (Uno R3 W5500 / ESP32-S3 Wi-Fi 通用) =================
bool modbusTcpMasterExchange(IPAddress ip, uint16_t port, uint8_t unit, uint8_t func,
                             uint16_t regAddr, uint16_t valOrCnt, uint8_t* outData, uint8_t& outLen) {
  outLen = 0;
  if (!netInitialized) return false;

  if (mbMasterClient.connected()) {
    mbMasterClient.stop();
  }
  mbMasterClient.setTimeout(300);
  if (!mbMasterClient.connect(ip, port)) {
    return false;
  }

  uint16_t tid = mbTransId++;
  uint8_t adu[12] = {
    (uint8_t)(tid >> 8), (uint8_t)(tid & 0xFF),
    0x00, 0x00,
    0x00, 0x06,
    unit,
    func,
    (uint8_t)(regAddr >> 8), (uint8_t)(regAddr & 0xFF),
    (uint8_t)(valOrCnt >> 8), (uint8_t)(valOrCnt & 0xFF)
  };
  mbMasterClient.write(adu, 12);

  unsigned long t0 = millis();
  while (mbMasterClient.available() < 7) {
    if (millis() - t0 > 350) { mbMasterClient.stop(); return false; }
  }
  uint8_t mbap[7];
  mbMasterClient.read(mbap, 7);
  uint16_t pduLen = ((uint16_t)mbap[4] << 8) | mbap[5];
  if (pduLen < 2 || pduLen > 28) { mbMasterClient.stop(); return false; }
  uint8_t rem = (uint8_t)(pduLen - 1);

  while (mbMasterClient.available() < rem) {
    if (millis() - t0 > 350) { mbMasterClient.stop(); return false; }
  }
  uint8_t pdu[28];
  mbMasterClient.read(pdu, rem);
  mbMasterClient.stop();

  if (pdu[0] != func) return false;

  if (func == 0x01 || func == 0x03) {
    uint8_t byteCnt = pdu[1];
    if (byteCnt > 24 || rem < byteCnt + 2) return false;
    for (uint8_t i = 0; i < byteCnt; i++) outData[i] = pdu[2 + i];
    outLen = byteCnt;
  } else {
    outData[0] = 1;
    outLen = 1;
  }
  return true;
}

// 供 Uno R3 / 未来 ESP32-S3 直接调用的标准化主站读写 PLC 接口
bool plcMasterReadHR(IPAddress ip, uint16_t port, uint8_t unit, uint16_t reg, uint16_t count, uint16_t* outVals) {
  uint8_t buf[24]; uint8_t len = 0;
  if (!modbusTcpMasterExchange(ip, port, unit, 0x03, reg, count, buf, len) || len < count * 2) return false;
  for (uint16_t i = 0; i < count; i++) outVals[i] = ((uint16_t)buf[i * 2] << 8) | buf[i * 2 + 1];
  return true;
}

bool plcMasterWriteHR(IPAddress ip, uint16_t port, uint8_t unit, uint16_t reg, uint16_t val) {
  uint8_t buf[4]; uint8_t len = 0;
  return modbusTcpMasterExchange(ip, port, unit, 0x06, reg, val, buf, len);
}

bool plcMasterReadCoil(IPAddress ip, uint16_t port, uint8_t unit, uint16_t reg, bool& outState) {
  uint8_t buf[4]; uint8_t len = 0;
  if (!modbusTcpMasterExchange(ip, port, unit, 0x01, reg, 1, buf, len) || len < 1) return false;
  outState = (buf[0] & 0x01) != 0;
  return true;
}

bool plcMasterWriteCoil(IPAddress ip, uint16_t port, uint8_t unit, uint16_t reg, bool state) {
  uint8_t buf[4]; uint8_t len = 0;
  return modbusTcpMasterExchange(ip, port, unit, 0x05, reg, state ? 0xFF00 : 0x0000, buf, len);
}

// 预留：未来升级 ESP32-S3 后（或当前 R3 开启 ENABLE_AUTONOMOUS_MASTER=1）可在此编写脱机主站逻辑
void controllerAutonomousMasterLoop() {
  static unsigned long lastPoll = 0;
  if (millis() - lastPoll < 500) return;
  lastPoll = millis();
  uint16_t plcCmd = 0;
  if (plcMasterReadHR(targetPlcIp, TARGET_PLC_PORT, TARGET_PLC_UNIT, 0, 1, &plcCmd)) {
    // 示例：PLC 寄存器 HR0 写 1 时自动触发动作并回写 HR2 = 1
    if (plcCmd == 1) {
      plcMasterWriteHR(targetPlcIp, TARGET_PLC_PORT, TARGET_PLC_UNIT, 2, 1);
    }
  }
}

// ================= UDP 8888 二进制帧解析 =================
void readUdpFrames() {
  int pktSize = udp.parsePacket();
  if (pktSize < 4 || pktSize > (MAX_PAYLOAD + 4)) {
    if (pktSize > 0) udp.flush();
    return;
  }
  uint8_t ubuf[MAX_PAYLOAD + 4];
  int n = udp.read(ubuf, sizeof(ubuf));
  if (n < 4 || ubuf[0] != FRAME_HEADER) return;

  uint8_t ulen = ubuf[1];
  if (ulen > MAX_PAYLOAD || n < (int)(ulen + 4)) return;

  uint8_t chk = 0;
  for (uint8_t i = 0; i < ulen + 3; i++) chk += ubuf[i];
  if (chk != ubuf[ulen + 3]) return;

  pcUdpIp = udp.remoteIP();
  pcUdpPort = udp.remotePort();
  lastCmdChannel = CH_UDP;
  rxLen = ulen;
  rxCmd = ubuf[2];
  for (uint8_t i = 0; i < ulen; i++) rxPayload[i] = ubuf[3 + i];
  dispatchBinaryCommand();
}

// ================= 自定义二进制协议分发 =================
void dispatchBinaryCommand() {
  switch (rxCmd) {
    case 0x00: { // 握手心跳 (附带 ADC 最大量程供上位机自动识别 Uno R3 / ESP32-S3)
      uint8_t resp[3] = { 1, (uint8_t)(ADC_MAX_VAL & 0xFF), (uint8_t)(ADC_MAX_VAL >> 8) };
      sendResponse(0x00, resp, 3);
      break;
    }
    case 0x01: { // 4轴(J1~J4)高频流控 + 夹爪开合 (9字节)
      if (rxLen != 9 || potModeEnabled) break;
      isEmergencyStop = false;
      for (int i = 0; i < NUM_JOINTS; i++) {
        int16_t raw = (int16_t)(rxPayload[i * 2] | (rxPayload[i * 2 + 1] << 8));
        targetAngles[i] = constrain(raw / 100.0, 0.0, SERVO_MAX_ANGLE);
      }
      targetGripper = constrain((float)rxPayload[8], 0.0, 100.0);
      break;
    }
    case 0x02: { // 急停锁定
      isEmergencyStop = true;
      for (int i = 0; i < NUM_JOINTS; i++) targetAngles[i] = currentAngles[i];
      targetGripper = currentGripper;
      sendAck(0x02, 1);
      break;
    }
    case 0x03: { // 解除急停回中位
      isEmergencyStop = false;
      for (int i = 0; i < NUM_JOINTS; i++) targetAngles[i] = SERVO_MAX_ANGLE * 0.5;
      targetGripper = 50.0;
      sendAck(0x03, 1);
      break;
    }
    case 0x80: { // 切换外置 5 路电位器接管模式
      if (rxLen < 1) break;
      potModeEnabled = (rxPayload[0] != 0);
      potPushAsync = potModeEnabled;
      if (potModeEnabled) {
        potChannel = lastCmdChannel;
        isEmergencyStop = false;
        for (int i = 0; i < 5; i++) lastPotAdc[i] = -100;
      }
      sendAck(0x80, potModeEnabled ? 1 : 0);
      break;
    }
    case 0x10: {
      if (rxLen < 2) break;
      uint8_t m = rxPayload[1] == 1 ? OUTPUT : (rxPayload[1] == 2 ? INPUT_PULLUP : INPUT);
      pinMode(rxPayload[0], m);
      sendAck(0x10, 1);
      break;
    }
    case 0x11: {
      if (rxLen < 2) break;
      digitalWrite(rxPayload[0], rxPayload[1] ? HIGH : LOW);
      sendAck(0x11, 1);
      break;
    }
    case 0x12: {
      if (rxLen < 1) break;
      uint8_t resp[2] = { rxPayload[0], (uint8_t)digitalRead(rxPayload[0]) };
      sendResponse(0x12, resp, 2);
      break;
    }
    case 0x13: {
      if (rxLen < 2) break;
      analogWrite(rxPayload[0], rxPayload[1]);
      sendAck(0x13, 1);
      break;
    }
    case 0x14: {
      if (rxLen < 1) break;
      uint16_t val = analogRead(rxPayload[0]);
      uint8_t resp[3] = { rxPayload[0], (uint8_t)(val & 0xFF), (uint8_t)(val >> 8) };
      sendResponse(0x14, resp, 3);
      break;
    }
    case 0x15: {
      if (rxLen < 4) break;
      uint8_t pin = rxPayload[0];
      uint8_t st  = rxPayload[1] ? HIGH : LOW;
      unsigned long timeoutUs = (unsigned long)(rxPayload[2] | (rxPayload[3] << 8)) * 10UL;
      unsigned long dur = pulseIn(pin, st, timeoutUs);
      uint8_t resp[4] = {
        (uint8_t)(dur & 0xFF), (uint8_t)((dur >> 8) & 0xFF),
        (uint8_t)((dur >> 16) & 0xFF), (uint8_t)((dur >> 24) & 0xFF)
      };
      sendResponse(0x15, resp, 4);
      break;
    }
    case 0x20: {
      if (rxLen < 3) break;
      uint8_t ch = rxPayload[0];
      uint16_t us = rxPayload[1] | (rxPayload[2] << 8);
      setServoUs(ch, constrain(us, SERVO_MIN_US, SERVO_MAX_US));
      sendAck(0x20, 1);
      break;
    }
    case 0x30: {
      if (rxLen < 2) break;
      Wire.beginTransmission(rxPayload[0]);
      for (uint8_t i = 1; i < rxLen; i++) Wire.write(rxPayload[i]);
      sendAck(0x30, Wire.endTransmission());
      break;
    }
    case 0x31: {
      if (rxLen < 3) break;
      uint8_t addr = rxPayload[0], reg = rxPayload[1];
      uint8_t rlen = min((uint8_t)MAX_PAYLOAD, rxPayload[2]);
      Wire.beginTransmission(addr);
      Wire.write(reg);
      Wire.endTransmission(false);
      Wire.requestFrom(addr, rlen);
      uint8_t buf[MAX_PAYLOAD], cnt = 0;
      while (Wire.available() && cnt < rlen) buf[cnt++] = Wire.read();
      sendResponse(0x31, buf, cnt);
      break;
    }
    case 0x40: {
      if (rxLen < 2) break;
      if (!spiInitialized) { SPI.begin(); spiInitialized = true; }
      uint8_t cs = rxPayload[0], n = rxLen - 1;
      uint8_t rxData[MAX_PAYLOAD];
      pinMode(cs, OUTPUT);
      digitalWrite(cs, LOW);
      for (uint8_t i = 0; i < n; i++) rxData[i] = SPI.transfer(rxPayload[1 + i]);
      digitalWrite(cs, HIGH);
      sendResponse(0x40, rxData, n);
      break;
    }
    case 0x50: {
      if (rxLen < 5) break;
      uint8_t pin = rxPayload[0];
      uint16_t freq = rxPayload[1] | (rxPayload[2] << 8);
      uint16_t dur  = rxPayload[3] | (rxPayload[4] << 8);
      if (freq == 0) noTone(pin);
      else if (dur == 0) tone(pin, freq);
      else tone(pin, freq, dur);
      sendAck(0x50, 1);
      break;
    }
    case 0x60: {
      if (rxLen < 3) break;
      uint8_t rw = rxPayload[0];
      uint16_t addr = (rxPayload[1] | (rxPayload[2] << 8)) % EEPROM.length();
      if (rw == 1 && rxLen >= 4) {
        EEPROM.update(addr, rxPayload[3]);
        sendAck(0x60, rxPayload[3]);
      } else {
        uint8_t v = EEPROM.read(addr);
        sendResponse(0x60, &v, 1);
      }
      break;
    }
    case 0x70: { // 上位机通过 R3/ESP32 主站代读写外部 PLC (Modbus TCP Master)
      if (rxLen < 12) break;
      IPAddress plcIp(rxPayload[0], rxPayload[1], rxPayload[2], rxPayload[3]);
      uint16_t port = rxPayload[4] | (rxPayload[5] << 8);
      uint8_t unit  = rxPayload[6];
      uint8_t func  = rxPayload[7];
      uint16_t reg  = rxPayload[8] | (rxPayload[9] << 8);
      uint16_t val  = rxPayload[10] | (rxPayload[11] << 8);

      uint8_t resp[26];
      uint8_t dLen = 0;
      bool ok = modbusTcpMasterExchange(plcIp, port, unit, func, reg, val, &resp[1], dLen);
      resp[0] = ok ? 1 : 0;
      sendResponse(0x70, resp, 1 + dLen);
      break;
    }
    default:
      break;
  }
}

void updateServosSmoothly() {
  for (int i = 0; i < NUM_JOINTS; i++) {
    float diff = targetAngles[i] - currentAngles[i];
    if (abs(diff) > 0.02) {
      currentAngles[i] += diff * SMOOTH_FACTOR;
      setServoAngle(i, currentAngles[i]);
    }
  }
  float gDiff = targetGripper - currentGripper;
  if (abs(gDiff) > 0.1) {
    currentGripper += gDiff * SMOOTH_FACTOR;
    float gripAngle = GRIPPER_CLOSE_DEG + (currentGripper / 100.0) * (GRIPPER_OPEN_DEG - GRIPPER_CLOSE_DEG);
    setServoAngle(GRIPPER_CH, gripAngle);
  }
}

void setServoAngle(uint8_t ch, float angle) {
  float pulseUs = SERVO_MIN_US + (angle / SERVO_MAX_ANGLE) * (SERVO_MAX_US - SERVO_MIN_US);
  setServoUs(ch, (uint16_t)pulseUs);
}

void setServoUs(uint8_t ch, uint16_t pulseUs) {
  uint16_t tick = (uint16_t)((pulseUs / 20000.0) * 4096.0);
  pwm.setPWM(ch, 0, tick);
}
