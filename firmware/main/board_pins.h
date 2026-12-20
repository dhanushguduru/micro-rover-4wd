#pragma once

#include "driver/gpio.h"

/**
 * Seeed Studio XIAO ESP32-S3 Pin Assignments
 * Note: USB-C console uses dedicated USB_SERIAL_JTAG (GPIO19/20),
 * leaving UART0 pins D6/D7 (GPIO43/44) free for HG7881 motor PWM.
 */
#define PIN_MOTOR_FL_IN1   GPIO_NUM_1   // D0 -> HG7881 A1
#define PIN_MOTOR_FL_IN2   GPIO_NUM_2   // D1 -> HG7881 A2
#define PIN_MOTOR_FR_IN1   GPIO_NUM_3   // D2 -> HG7881 B1
#define PIN_MOTOR_FR_IN2   GPIO_NUM_4   // D3 -> HG7881 B2

#define PIN_IMU_SDA        GPIO_NUM_5   // D4 -> MPU6050 SDA
#define PIN_IMU_SCL        GPIO_NUM_6   // D5 -> MPU6050 SCL

#define PIN_MOTOR_RL_IN1   GPIO_NUM_43  // D6 -> HG7881 C1
#define PIN_MOTOR_RL_IN2   GPIO_NUM_44  // D7 -> HG7881 C2
#define PIN_MOTOR_RR_IN1   GPIO_NUM_7   // D8 -> HG7881 D1
#define PIN_MOTOR_RR_IN2   GPIO_NUM_8   // D9 -> HG7881 D2

#define PIN_VBAT_ADC_GPIO  GPIO_NUM_9   // D10 -> Optional 3S divider ADC

// Set to 1 if a motor spins backward on positive forward command
#define MOTOR_INV_FL  0
#define MOTOR_INV_FR  1
#define MOTOR_INV_RL  0
#define MOTOR_INV_RR  1

// 12V N20 100 RPM motors on 3S 18650 (11.1-12.6V) allow full PWM scale
#define MOTOR_MAX_DUTY_SCALE   1.00f
#define MOTOR_DEADBAND_DUTY    0.12f
#define MOTOR_PWM_FREQ_HZ      20000

// Kinematic & control constants (matched to MuJoCo model)
#define ROVER_WHEEL_RADIUS_M   0.0170f
#define ROVER_HALF_TRACK_M     0.0408f
#define ROVER_SKID_FACTOR      1.60f
#define ROVER_MAX_WHEEL_RAD_S  11.0f
#define ROVER_MAX_LINEAR_MPS   0.18f
#define ROVER_MAX_TURN_RPS     3.00f

#define CONTROL_LOOP_HZ        200
#define CMD_WATCHDOG_US        350000LL  // 350 ms fail-safe timeout

// Wi-Fi AP + ESP-NOW shared channel
#define ROVER_WIFI_SSID        "MicroRover-4WD"
#define ROVER_WIFI_PASS        "micro1234"
#define ROVER_WIFI_CHANNEL     1
