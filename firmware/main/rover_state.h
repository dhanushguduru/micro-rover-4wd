#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  CMD_SRC_NONE = 0,
  CMD_SRC_CLI,
  CMD_SRC_WIFI,
  CMD_SRC_ESPNOW,
} cmd_source_t;

typedef struct {
  // Command inputs
  float linear_mps;
  float turn_rps;
  bool heading_hold;
  bool estop;
  int64_t last_cmd_us;
  cmd_source_t active_source;

  // Live IMU & actuator telemetry
  float accel_mps2[3];
  float gyro_rps[3];
  float gyro_z_bias_rps;
  bool imu_ok;
  float wheel_cmd[4];  // Normalized [-1, 1] FL, FR, RL, RR
  bool watchdog_tripped;
} rover_state_t;

void rover_state_init(void);
void rover_state_set_drive(float linear_mps, float turn_rps, bool heading_hold, cmd_source_t src);
void rover_state_set_estop(bool estop);
void rover_state_get_snapshot(rover_state_t *out);
void rover_state_update_telemetry(
    const float accel[3], const float gyro[3], float gyro_z_bias, bool imu_ok,
    const float wheel_cmd[4], bool watchdog_tripped);
const char *rover_source_name(cmd_source_t src);
