#include "control_loop.h"

#include <math.h>
#include "board_pins.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu_mpu6050.h"
#include "rover_state.h"

static const char *TAG = "ctrl";

// Bench-test override state
static volatile bool s_bench_active = false;
static volatile int s_bench_motor = -1;  // -1 = all 4 motors
static volatile float s_bench_duty = 0.0f;
static volatile int64_t s_bench_end_us = 0;

static float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float slew_step(float cur, float target, float max_delta) {
  float diff = target - cur;
  if (diff > max_delta) return cur + max_delta;
  if (diff < -max_delta) return cur - max_delta;
  return target;
}

static void control_task(void *arg) {
  (void)arg;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_LOOP_HZ);
  const float max_slew = 6.0f / (float)CONTROL_LOOP_HZ;  // Full-scale ramp in ~165 ms

  float accel[3] = {0};
  float gyro[3] = {0};
  float cmd_smooth[4] = {0};

  ESP_LOGI(TAG, "Control loop started at %d Hz on Core %d", CONTROL_LOOP_HZ, xPortGetCoreID());

  while (1) {
    vTaskDelayUntil(&last_wake, period);

    bool imu_ok = imu_mpu6050_is_ready() && (imu_mpu6050_read(accel, gyro) == ESP_OK);
    int64_t now = esp_timer_get_time();

    // Direct single-motor bench test mode (triggered by CLI `test`)
    if (s_bench_active) {
      if (now >= s_bench_end_us) {
        s_bench_active = false;
        motor_hg7881_stop_all();
        for (int i = 0; i < 4; i++) cmd_smooth[i] = 0.0f;
      } else {
        for (int i = 0; i < 4; i++) {
          float c = (s_bench_motor == -1 || s_bench_motor == i) ? s_bench_duty : 0.0f;
          cmd_smooth[i] = c;
          motor_hg7881_set((motor_id_t)i, c);
        }
        rover_state_update_telemetry(accel, gyro, imu_mpu6050_get_gyro_z_bias(), imu_ok, cmd_smooth, false);
        continue;
      }
    }

    rover_state_t st;
    rover_state_get_snapshot(&st);

    bool wd_tripped = st.estop || (st.last_cmd_us == 0) || ((now - st.last_cmd_us) > CMD_WATCHDOG_US);
    float target_cmd[4] = {0};

    if (!wd_tripped) {
      float lin = clampf(st.linear_mps, -ROVER_MAX_LINEAR_MPS, ROVER_MAX_LINEAR_MPS);
      float yaw_cmd = clampf(st.turn_rps, -ROVER_MAX_TURN_RPS, ROVER_MAX_TURN_RPS);

      // Same heading-hold proportional gyro yaw loop validated in MuJoCo simulation/sim_plugin.py
      if (st.heading_hold && imu_ok && fabsf(lin) > 0.005f) {
        yaw_cmd += 0.65f * (yaw_cmd - gyro[2]);
      }

      float omega_l = (lin - yaw_cmd * ROVER_HALF_TRACK_M * ROVER_SKID_FACTOR) / ROVER_WHEEL_RADIUS_M;
      float omega_r = (lin + yaw_cmd * ROVER_HALF_TRACK_M * ROVER_SKID_FACTOR) / ROVER_WHEEL_RADIUS_M;

      float norm_l = clampf(omega_l / ROVER_MAX_WHEEL_RAD_S, -1.0f, 1.0f);
      float norm_r = clampf(omega_r / ROVER_MAX_WHEEL_RAD_S, -1.0f, 1.0f);

      target_cmd[MOTOR_FL] = norm_l;
      target_cmd[MOTOR_RL] = norm_l;
      target_cmd[MOTOR_FR] = norm_r;
      target_cmd[MOTOR_RR] = norm_r;
    }

    for (int i = 0; i < 4; i++) {
      cmd_smooth[i] = slew_step(cmd_smooth[i], target_cmd[i], max_slew);
      motor_hg7881_set((motor_id_t)i, cmd_smooth[i]);
    }

    rover_state_update_telemetry(accel, gyro, imu_mpu6050_get_gyro_z_bias(), imu_ok, cmd_smooth, wd_tripped);
  }
}

esp_err_t control_loop_start(void) {
  BaseType_t ok = xTaskCreatePinnedToCore(control_task, "rover_ctrl", 4096, NULL, 6, NULL, 1);
  return (ok == pdPASS) ? ESP_OK : ESP_FAIL;
}

void control_loop_bench_test(motor_id_t motor, float duty, int duration_ms) {
  if (duration_ms < 50) duration_ms = 50;
  if (duration_ms > 5000) duration_ms = 5000;
  s_bench_motor = (int)motor;
  s_bench_duty = clampf(duty, -1.0f, 1.0f);
  s_bench_end_us = esp_timer_get_time() + (int64_t)duration_ms * 1000LL;
  s_bench_active = true;
}
