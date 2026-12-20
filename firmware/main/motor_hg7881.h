#pragma once

#include "esp_err.h"

typedef enum {
  MOTOR_FL = 0,
  MOTOR_FR = 1,
  MOTOR_RL = 2,
  MOTOR_RR = 3,
} motor_id_t;

esp_err_t motor_hg7881_init(void);
void motor_hg7881_set(motor_id_t id, float cmd_norm);
void motor_hg7881_stop_all(void);
