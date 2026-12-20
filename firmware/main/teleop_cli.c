#include "teleop_cli.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "control_loop.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu_mpu6050.h"
#include "motor_hg7881.h"
#include "rover_state.h"

static void print_help(void) {
  printf(
      "\nMicroRover-4WD Serial CLI Commands:\n"
      "  drive <v_mps> <w_rps>       Set target velocity & yaw rate (auto-stops after 350ms)\n"
      "  test <fl|fr|rl|rr|all> <duty> <ms>   Single-motor polarity & bench test\n"
      "  hold <0|1>                  Toggle MPU6050 gyro heading-hold\n"
      "  imu                         Print live accel/gyro & Z bias\n"
      "  cal                         Re-calibrate stationary MPU6050 gyro bias\n"
      "  stop | estop                Immediately stop all motors\n"
      "  status                      Show current rover state\n"
      "  help                        Show this menu\n\n");
}

static void handle_line(char *line) {
  // Trim trailing whitespace
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "help") == 0) {
    print_help();
    return;
  }
  if (strcmp(line, "stop") == 0 || strcmp(line, "estop") == 0) {
    rover_state_set_estop(true);
    printf("OK: E-STOP engaged\n");
    return;
  }
  if (strncmp(line, "drive ", 6) == 0) {
    float v = 0.0f, w = 0.0f;
    if (sscanf(line + 6, "%f %f", &v, &w) == 2) {
      rover_state_t st;
      rover_state_get_snapshot(&st);
      rover_state_set_drive(v, w, st.heading_hold, CMD_SRC_CLI);
      printf("OK: drive v=%.3f m/s w=%.2f rad/s (350ms watchdog)\n", v, w);
    } else {
      printf("ERR: usage: drive <v_mps> <w_rps>\n");
    }
    return;
  }
  if (strncmp(line, "test ", 5) == 0) {
    char which[16] = {0};
    float duty = 0.0f;
    int ms = 500;
    if (sscanf(line + 5, "%15s %f %d", which, &duty, &ms) >= 2) {
      int m_id = -2;
      if (strcmp(which, "fl") == 0) m_id = MOTOR_FL;
      else if (strcmp(which, "fr") == 0) m_id = MOTOR_FR;
      else if (strcmp(which, "rl") == 0) m_id = MOTOR_RL;
      else if (strcmp(which, "rr") == 0) m_id = MOTOR_RR;
      else if (strcmp(which, "all") == 0) m_id = -1;
      if (m_id >= -1) {
        control_loop_bench_test((motor_id_t)m_id, duty, ms);
        printf("OK: bench test %s duty=%.2f for %d ms\n", which, duty, ms);
      } else {
        printf("ERR: motor must be fl|fr|rl|rr|all\n");
      }
    } else {
      printf("ERR: usage: test <fl|fr|rl|rr|all> <duty -1..1> [ms]\n");
    }
    return;
  }
  if (strncmp(line, "hold ", 5) == 0) {
    int h = atoi(line + 5);
    rover_state_t st;
    rover_state_get_snapshot(&st);
    rover_state_set_drive(st.linear_mps, st.turn_rps, h != 0, st.active_source);
    printf("OK: heading_hold=%d\n", h != 0);
    return;
  }
  if (strcmp(line, "cal") == 0) {
    rover_state_set_estop(true);
    esp_err_t err = imu_mpu6050_calibrate_bias(200);
    printf("OK: imu cal %s (bias=%.5f rad/s)\n", esp_err_to_name(err), imu_mpu6050_get_gyro_z_bias());
    return;
  }
  if (strcmp(line, "imu") == 0 || strcmp(line, "status") == 0) {
    rover_state_t st;
    rover_state_get_snapshot(&st);
    printf("IMU=%s Ax=%.2f Ay=%.2f Az=%.2f | Gx=%.3f Gy=%.3f Gz=%.3f (bias=%.4f)\n",
           st.imu_ok ? "OK" : "ERR",
           st.accel_mps2[0], st.accel_mps2[1], st.accel_mps2[2],
           st.gyro_rps[0], st.gyro_rps[1], st.gyro_rps[2], st.gyro_z_bias_rps);
    printf("Drive: src=%s v=%.3f w=%.2f hold=%d estop=%d wd=%d | PWM=[%.2f, %.2f, %.2f, %.2f]\n",
           rover_source_name(st.active_source), st.linear_mps, st.turn_rps,
           st.heading_hold, st.estop, st.watchdog_tripped,
           st.wheel_cmd[0], st.wheel_cmd[1], st.wheel_cmd[2], st.wheel_cmd[3]);
    return;
  }

  printf("ERR: unknown command '%s' (type 'help')\n", line);
}

static void cli_task(void *arg) {
  (void)arg;
  usb_serial_jtag_driver_config_t cfg = {
      .rx_buffer_size = 256,
      .tx_buffer_size = 256,
  };
  if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
    vTaskDelete(NULL);
    return;
  }

  char line[128];
  size_t pos = 0;
  print_help();

  while (1) {
    uint8_t ch = 0;
    int n = usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(50));
    if (n <= 0) continue;

    if (ch == '\n' || ch == '\r') {
      line[pos] = '\0';
      if (pos > 0) handle_line(line);
      pos = 0;
    } else if (ch == '\b' || ch == 127) {
      if (pos > 0) pos--;
    } else if (pos + 1 < sizeof(line)) {
      line[pos++] = (char)ch;
    }
  }
}

esp_err_t teleop_cli_start(void) {
  BaseType_t ok = xTaskCreatePinnedToCore(cli_task, "rover_cli", 4096, NULL, 3, NULL, 0);
  return (ok == pdPASS) ? ESP_OK : ESP_FAIL;
}
