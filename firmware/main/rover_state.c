#include "rover_state.h"

#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

static rover_state_t s_state;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

void rover_state_init(void) {
  taskENTER_CRITICAL(&s_mux);
  memset(&s_state, 0, sizeof(s_state));
  s_state.heading_hold = true;
  s_state.watchdog_tripped = true;
  taskEXIT_CRITICAL(&s_mux);
}

void rover_state_set_drive(float linear_mps, float turn_rps, bool heading_hold, cmd_source_t src) {
  int64_t now = esp_timer_get_time();
  taskENTER_CRITICAL(&s_mux);
  s_state.linear_mps = linear_mps;
  s_state.turn_rps = turn_rps;
  s_state.heading_hold = heading_hold;
  s_state.estop = false;
  s_state.last_cmd_us = now;
  s_state.active_source = src;
  taskEXIT_CRITICAL(&s_mux);
}

void rover_state_set_estop(bool estop) {
  taskENTER_CRITICAL(&s_mux);
  s_state.estop = estop;
  if (estop) {
    s_state.linear_mps = 0.0f;
    s_state.turn_rps = 0.0f;
  }
  taskEXIT_CRITICAL(&s_mux);
}

void rover_state_get_snapshot(rover_state_t *out) {
  taskENTER_CRITICAL(&s_mux);
  *out = s_state;
  taskEXIT_CRITICAL(&s_mux);
}

void rover_state_update_telemetry(
    const float accel[3], const float gyro[3], float gyro_z_bias, bool imu_ok,
    const float wheel_cmd[4], bool watchdog_tripped) {
  taskENTER_CRITICAL(&s_mux);
  memcpy(s_state.accel_mps2, accel, sizeof(s_state.accel_mps2));
  memcpy(s_state.gyro_rps, gyro, sizeof(s_state.gyro_rps));
  s_state.gyro_z_bias_rps = gyro_z_bias;
  s_state.imu_ok = imu_ok;
  memcpy(s_state.wheel_cmd, wheel_cmd, sizeof(s_state.wheel_cmd));
  s_state.watchdog_tripped = watchdog_tripped;
  taskEXIT_CRITICAL(&s_mux);
}

const char *rover_source_name(cmd_source_t src) {
  switch (src) {
    case CMD_SRC_CLI: return "CLI";
    case CMD_SRC_WIFI: return "WIFI";
    case CMD_SRC_ESPNOW: return "ESPNOW";
    default: return "NONE";
  }
}
