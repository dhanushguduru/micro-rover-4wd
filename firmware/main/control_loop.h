#pragma once

#include "esp_err.h"
#include "motor_hg7881.h"

esp_err_t control_loop_start(void);
void control_loop_bench_test(motor_id_t motor, float duty, int duration_ms);
