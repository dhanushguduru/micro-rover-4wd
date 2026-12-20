#include "teleop_espnow.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "rover_state.h"

static const char *TAG = "espnow";

static uint8_t calc_crc8(const uint8_t *buf, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static void on_espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info;
  if (!data || len != (int)sizeof(rover_espnow_cmd_t)) return;

  const rover_espnow_cmd_t *pkt = (const rover_espnow_cmd_t *)data;
  if (pkt->magic != ROVER_ESPNOW_MAGIC) return;

  uint8_t expected = calc_crc8(data, sizeof(rover_espnow_cmd_t) - 1);
  if (pkt->crc8 != expected) {
    ESP_LOGW(TAG, "CRC mismatch: got 0x%02X expected 0x%02X", pkt->crc8, expected);
    return;
  }

  if (pkt->flags & 0x02) {
    rover_state_set_estop(true);
  } else {
    rover_state_set_drive(pkt->linear_mps, pkt->turn_rps, (pkt->flags & 0x01) != 0, CMD_SRC_ESPNOW);
  }
}

esp_err_t teleop_espnow_init(void) {
  esp_err_t err = esp_now_init();
  if (err != ESP_OK) return err;

  err = esp_now_register_recv_cb(on_espnow_recv);
  if (err != ESP_OK) return err;

  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  ESP_LOGI(TAG, "ESP-NOW ready (Rover STA MAC: " MACSTR ")", MAC2STR(mac));
  return ESP_OK;
}
