#include <Arduino.h>
#include <PS4Controller.h>

// UART0 = USB Serial。PS4送信用は UART2（ピンは begin で指定）
static constexpr int UART_NUM = 2;
static constexpr int UART_TX_PIN = 5;            // ESP TX → STM USART6_RX (PC7 / Arduino D9)
static constexpr int UART_RX_PIN = 4;            // STM からの応答用（現状未使用）
static constexpr uint32_t UART_BAUD = 115200;    // ボーレート
static constexpr uint32_t SEND_INTERVAL_MS = 20;  // 50Hz送信

// パケット構造: [0xAA] [0x55] [payload 8 bytes] [checksum 1 byte] = 11 bytes
static constexpr uint8_t PACKET_HEADER_1 = 0xAA;
static constexpr uint8_t PACKET_HEADER_2 = 0x55;
static constexpr size_t PAYLOAD_LEN = 8;
static constexpr size_t PACKET_LEN = 2 + PAYLOAD_LEN + 1;

HardwareSerial CanUart(UART_NUM);  // 元の用途に合わせて命名（任意の名前でOK）
uint32_t last_send_ms = 0;

uint8_t calcChecksum(const uint8_t* data, size_t len) {
  uint8_t sum = 0;
  for (size_t i = 0; i < len; ++i) {
    sum = static_cast<uint8_t>(sum + data[i]);
  }
  return sum;
}

uint8_t buildActionButtons() {
  uint8_t flags = 0;
  if (PS4.Cross())    flags |= (1 << 0);
  if (PS4.Circle())   flags |= (1 << 1);
  if (PS4.Square())   flags |= (1 << 2);
  if (PS4.Triangle()) flags |= (1 << 3);
  if (PS4.L1())       flags |= (1 << 4);
  if (PS4.R1())       flags |= (1 << 5);
  if (PS4.L2())       flags |= (1 << 6);
  if (PS4.R2())       flags |= (1 << 7);
  return flags;
}

uint8_t buildDpadAndSystemButtons() {
  uint8_t flags = 0;
  if (PS4.Up())      flags |= (1 << 0);
  if (PS4.Down())    flags |= (1 << 1);
  if (PS4.Left())    flags |= (1 << 2);
  if (PS4.Right())   flags |= (1 << 3);
  if (PS4.Options()) flags |= (1 << 4);
  if (PS4.Share())   flags |= (1 << 5);
  return flags;
}

void sendPs4UartPacket() {
  uint8_t lx = static_cast<uint8_t>(constrain(PS4.LStickX() + 128, 0, 255));
  uint8_t ly = static_cast<uint8_t>(constrain(PS4.LStickY() + 128, 0, 255));
  uint8_t rx = static_cast<uint8_t>(constrain(PS4.RStickX() + 128, 0, 255));
  uint8_t ry = static_cast<uint8_t>(constrain(PS4.RStickY() + 128, 0, 255));

  uint8_t payload[PAYLOAD_LEN] = {
      lx,
      ly,
      rx,
      ry,
      buildActionButtons(),
      buildDpadAndSystemButtons(),
      static_cast<uint8_t>(PS4.L2Value()),
      static_cast<uint8_t>(PS4.R2Value()),
  };

  uint8_t packet[PACKET_LEN];
  packet[0] = PACKET_HEADER_1;
  packet[1] = PACKET_HEADER_2;
  memcpy(&packet[2], payload, PAYLOAD_LEN);
  packet[PACKET_LEN - 1] = calcChecksum(payload, PAYLOAD_LEN);

  size_t sent = CanUart.write(packet, PACKET_LEN);
  CanUart.flush();
  if (sent != PACKET_LEN) {
    Serial.printf("UART write short: %u/%u\n", static_cast<unsigned>(sent),
                  static_cast<unsigned>(PACKET_LEN));
  }

  // 1行にまとめて見やすく出力（10進数 + 16進数）
  char log_buf[160];
  snprintf(
      log_buf, sizeof(log_buf),
      "UART L:(%3u,%3u) R:(%3u,%3u) Act:0x%02X Dpad:0x%02X L2:%3u R2:%3u",
      payload[0], payload[1],
      payload[2], payload[3],
      payload[4], payload[5],
      payload[6], payload[7]);
  Serial.println(log_buf);
}

void setup() {
  Serial.begin(115200);

  CanUart.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial.printf("UART started at %lu bps (TX:%d, RX:%d)\n",
                static_cast<unsigned long>(UART_BAUD), UART_TX_PIN, UART_RX_PIN);

  // すでにMACアドレス設定済みのPS4コントローラと接続
  PS4.begin();
  Serial.println("Waiting for PS4 controller...");
}

void loop() {
  uint32_t now = millis();
  if (PS4.isConnected() && (now - last_send_ms >= SEND_INTERVAL_MS)) {
    last_send_ms = now;
    sendPs4UartPacket();
  }
}