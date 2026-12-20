#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t imu_mpu6050_init(void);
esp_err_t imu_mpu6050_read(float accel_mps2[3], float gyro_rps[3]);
esp_err_t imu_mpu6050_calibrate_bias(int samples);
float imu_mpu6050_get_gyro_z_bias(void);
bool imu_mpu6050_is_ready(void);
