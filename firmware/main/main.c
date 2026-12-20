#include "control_loop.h"
#include "esp_log.h"
#include "imu_mpu6050.h"
#include "motor_hg7881.h"
#include "nvs_flash.h"
#include "rover_state.h"
#include "teleop_cli.h"
#include "teleop_espnow.h"
#include "teleop_wifi.h"

static const char *TAG = "main";

void app_main(void) {
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  rover_state_init();
  ESP_ERROR_CHECK(motor_hg7881_init());

  if (imu_mpu6050_init() != ESP_OK) {
    ESP_LOGW(TAG, "MPU6050 init failed; heading-hold disabled until IMU responds");
  }

  ESP_ERROR_CHECK(teleop_wifi_init());
  ESP_ERROR_CHECK(teleop_espnow_init());
  ESP_ERROR_CHECK(control_loop_start());
  ESP_ERROR_CHECK(teleop_cli_start());

  ESP_LOGI(TAG, "MicroRover-4WD ESP-IDF firmware running (CLI + Wi-Fi WebSocket + ESP-NOW)");
}
