#include "imu_mpu6050.h"

#include <math.h>
#include "board_pins.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "mpu6050";

#define MPU6050_ADDR          0x68
#define REG_SMPLRT_DIV        0x19
#define REG_CONFIG            0x1A
#define REG_GYRO_CONFIG       0x1B
#define REG_ACCEL_CONFIG      0x1C
#define REG_ACCEL_XOUT_H      0x3B
#define REG_PWR_MGMT_1        0x6B
#define REG_WHO_AM_I          0x75

// Full-scale factors: +/-4g (8192 LSB/g), +/-500 deg/s (65.5 LSB/(deg/s))
#define ACCEL_SCALE_MPS2      (9.80665f / 8192.0f)
#define GYRO_SCALE_RPS        ((float)(M_PI / 180.0) / 65.5f)

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static float s_gyro_z_bias = 0.0f;
static bool s_ready = false;

static esp_err_t write_reg(uint8_t reg, uint8_t val) {
  uint8_t buf[2] = {reg, val};
  return i2c_master_transmit(s_dev, buf, sizeof(buf), 50);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *out, size_t len) {
  return i2c_master_transmit_receive(s_dev, &reg, 1, out, len, 50);
}

esp_err_t imu_mpu6050_init(void) {
  i2c_master_bus_config_t bus_cfg = {
      .i2c_port = I2C_NUM_0,
      .sda_io_num = PIN_IMU_SDA,
      .scl_io_num = PIN_IMU_SCL,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .flags.enable_internal_pullup = true,
  };
  esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
  if (err != ESP_OK) return err;

  i2c_device_config_t dev_cfg = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = MPU6050_ADDR,
      .scl_speed_hz = 400000,
  };
  err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
  if (err != ESP_OK) return err;

  uint8_t who = 0;
  err = read_regs(REG_WHO_AM_I, &who, 1);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "MPU6050 not detected on SDA=%d SCL=%d (%s)", PIN_IMU_SDA, PIN_IMU_SCL, esp_err_to_name(err));
    return err;
  }
  ESP_LOGI(TAG, "MPU6050 WHO_AM_I=0x%02X", who);

  // Wake up (PLL X-gyro clock), DLPF ~42Hz, 200Hz sample rate, +/-500 dps, +/-4g
  if ((err = write_reg(REG_PWR_MGMT_1, 0x01)) != ESP_OK) return err;
  vTaskDelay(pdMS_TO_TICKS(20));
  if ((err = write_reg(REG_CONFIG, 0x03)) != ESP_OK) return err;
  if ((err = write_reg(REG_SMPLRT_DIV, 0x04)) != ESP_OK) return err;
  if ((err = write_reg(REG_GYRO_CONFIG, 0x08)) != ESP_OK) return err;
  if ((err = write_reg(REG_ACCEL_CONFIG, 0x08)) != ESP_OK) return err;

  s_ready = true;
  return imu_mpu6050_calibrate_bias(200);
}

esp_err_t imu_mpu6050_read(float accel_mps2[3], float gyro_rps[3]) {
  if (!s_ready) return ESP_ERR_INVALID_STATE;
  uint8_t raw[14] = {0};
  esp_err_t err = read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw));
  if (err != ESP_OK) return err;

  int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
  int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
  int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

  accel_mps2[0] = (float)ax * ACCEL_SCALE_MPS2;
  accel_mps2[1] = (float)ay * ACCEL_SCALE_MPS2;
  accel_mps2[2] = (float)az * ACCEL_SCALE_MPS2;
  gyro_rps[0] = (float)gx * GYRO_SCALE_RPS;
  gyro_rps[1] = (float)gy * GYRO_SCALE_RPS;
  gyro_rps[2] = (float)gz * GYRO_SCALE_RPS - s_gyro_z_bias;
  return ESP_OK;
}

esp_err_t imu_mpu6050_calibrate_bias(int samples) {
  if (!s_ready || samples <= 0) return ESP_ERR_INVALID_STATE;
  float old_bias = s_gyro_z_bias;
  s_gyro_z_bias = 0.0f;
  double sum = 0.0;
  int ok_cnt = 0;
  float a[3], g[3];
  for (int i = 0; i < samples; i++) {
    if (imu_mpu6050_read(a, g) == ESP_OK) {
      sum += g[2];
      ok_cnt++;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  if (ok_cnt == 0) {
    s_gyro_z_bias = old_bias;
    return ESP_FAIL;
  }
  s_gyro_z_bias = (float)(sum / ok_cnt);
  ESP_LOGI(TAG, "Calibrated GyroZ bias: %.5f rad/s (%d samples)", s_gyro_z_bias, ok_cnt);
  return ESP_OK;
}

float imu_mpu6050_get_gyro_z_bias(void) { return s_gyro_z_bias; }
bool imu_mpu6050_is_ready(void) { return s_ready; }
