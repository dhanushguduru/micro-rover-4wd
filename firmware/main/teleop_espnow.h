#pragma once

#include <stdint.h>
#include "esp_err.h"

#define ROVER_ESPNOW_MAGIC  0x5234  // 'R4'

typedef struct __attribute__((packed)) {
  uint16_t magic;       // Must equal ROVER_ESPNOW_MAGIC
  float linear_mps;     // Forward speed (-0.18 .. +0.18)
  float turn_rps;       // Yaw rate (-3.0 .. +3.0)
  uint8_t flags;        // bit0: heading_hold, bit1: estop
  uint8_t crc8;         // XOR/CRC8 over preceding bytes
} rover_espnow_cmd_t;

esp_err_t teleop_espnow_init(void);
