#include <Arduino.h>
#include <PS4Controller.h>
#include "driver/twai.h"

static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_4;
static constexpr uint32_t CAN_ID = 0x100;
static constexpr uint32_t SEND_INTERVAL_MS = 20;  // 50Hz送信

uint32_t last_send_ms = 0;

bool initCanTwai() {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    return false;
  }
  if (twai_start() != ESP_OK) {
    return false;
  }
  return true;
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

void sendPs4CanFrame() {
  uint8_t lx = static_cast<uint8_t>(constrain(PS4.LStickX() + 128, 0, 255));
  uint8_t ly = static_cast<uint8_t>(constrain(PS4.LStickY() + 128, 0, 255));
  uint8_t rx = static_cast<uint8_t>(constrain(PS4.RStickX() + 128, 0, 255));
  uint8_t ry = static_cast<uint8_t>(constrain(PS4.RStickY() + 128, 0, 255));

  twai_message_t tx_msg = {};
  tx_msg.identifier = CAN_ID;
  tx_msg.extd = 0;  // 標準11-bit ID
  tx_msg.rtr = 0;   // データフレーム
  tx_msg.data_length_code = 8;
  tx_msg.data[0] = lx;
  tx_msg.data[1] = ly;
  tx_msg.data[2] = rx;
  tx_msg.data[3] = ry;
  tx_msg.data[4] = buildActionButtons();
  tx_msg.data[5] = buildDpadAndSystemButtons();
  tx_msg.data[6] = static_cast<uint8_t>(PS4.L2Value());
  tx_msg.data[7] = static_cast<uint8_t>(PS4.R2Value());

  // 1行にまとめて見やすく出力（10進数 + 16進数）
  char log_buf[160];
  snprintf(
      log_buf, sizeof(log_buf),
      "CAN[0x%03X] L:(%3u,%3u) R:(%3u,%3u) Act:0x%02X Dpad:0x%02X L2:%3u R2:%3u",
      tx_msg.identifier,
      tx_msg.data[0], tx_msg.data[1],
      tx_msg.data[2], tx_msg.data[3],
      tx_msg.data[4], tx_msg.data[5],
      tx_msg.data[6], tx_msg.data[7]);
  Serial.print(log_buf);

  esp_err_t err = twai_transmit(&tx_msg, pdMS_TO_TICKS(10));
  if (err != ESP_OK) {
    twai_status_info_t status = {};
    twai_get_status_info(&status);
    Serial.printf("CAN tx failed (%d) state=%d tx_err=%lu rx_err=%lu\n",
                  static_cast<int>(err),
                  static_cast<int>(status.state),
                  static_cast<unsigned long>(status.tx_error_counter),
                  static_cast<unsigned long>(status.rx_error_counter));
  }
}

void setup() {
  Serial.begin(115200);

  if (!initCanTwai()) {
    Serial.println("CAN (TWAI) init failed");
    while (true) {
      delay(1000);
    }
  }
  Serial.println("CAN (TWAI) started at 500kbps");

  // すでにMACアドレス設定済みのPS4コントローラと接続
  PS4.begin();
  Serial.println("Waiting for PS4 controller...");
}

void loop() {
  uint32_t now = millis();
  if (PS4.isConnected() && (now - last_send_ms >= SEND_INTERVAL_MS)) {
    last_send_ms = now;
    sendPs4CanFrame();
  }
}