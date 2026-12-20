#include "motor_hg7881.h"

#include <math.h>
#include "board_pins.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "hg7881";

#define PWM_RES_BITS   LEDC_TIMER_10_BIT
#define PWM_MAX_DUTY   ((1U << 10) - 1U)

typedef struct {
  gpio_num_t in1;
  gpio_num_t in2;
  ledc_channel_t ch1;
  ledc_channel_t ch2;
  int invert;
} motor_hw_t;

static const motor_hw_t s_motors[4] = {
    [MOTOR_FL] = {PIN_MOTOR_FL_IN1, PIN_MOTOR_FL_IN2, LEDC_CHANNEL_0, LEDC_CHANNEL_1, MOTOR_INV_FL},
    [MOTOR_FR] = {PIN_MOTOR_FR_IN1, PIN_MOTOR_FR_IN2, LEDC_CHANNEL_2, LEDC_CHANNEL_3, MOTOR_INV_FR},
    [MOTOR_RL] = {PIN_MOTOR_RL_IN1, PIN_MOTOR_RL_IN2, LEDC_CHANNEL_4, LEDC_CHANNEL_5, MOTOR_INV_RL},
    [MOTOR_RR] = {PIN_MOTOR_RR_IN1, PIN_MOTOR_RR_IN2, LEDC_CHANNEL_6, LEDC_CHANNEL_7, MOTOR_INV_RR},
};

static esp_err_t config_channel(gpio_num_t gpio, ledc_channel_t ch) {
  ledc_channel_config_t cfg = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .channel = ch,
      .timer_sel = LEDC_TIMER_0,
      .intr_type = LEDC_INTR_DISABLE,
      .gpio_num = gpio,
      .duty = 0,
      .hpoint = 0,
  };
  return ledc_channel_config(&cfg);
}

esp_err_t motor_hg7881_init(void) {
  ledc_timer_config_t timer_cfg = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = PWM_RES_BITS,
      .timer_num = LEDC_TIMER_0,
      .freq_hz = MOTOR_PWM_FREQ_HZ,
      .clk_cfg = LEDC_AUTO_CLK,
  };
  esp_err_t err = ledc_timer_config(&timer_cfg);
  if (err != ESP_OK) return err;

  for (int i = 0; i < 4; i++) {
    err = config_channel(s_motors[i].in1, s_motors[i].ch1);
    if (err != ESP_OK) return err;
    err = config_channel(s_motors[i].in2, s_motors[i].ch2);
    if (err != ESP_OK) return err;
  }
  motor_hg7881_stop_all();
  ESP_LOGI(TAG, "HG7881 4-ch LEDC PWM initialized at %d Hz (12V mode)", MOTOR_PWM_FREQ_HZ);
  return ESP_OK;
}

static void set_duty(ledc_channel_t ch, uint32_t duty) {
  ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void motor_hg7881_set(motor_id_t id, float cmd_norm) {
  if (id < 0 || id >= 4) return;
  const motor_hw_t *m = &s_motors[id];

  if (cmd_norm > 1.0f) cmd_norm = 1.0f;
  if (cmd_norm < -1.0f) cmd_norm = -1.0f;
  if (m->invert) cmd_norm = -cmd_norm;

  float mag = fabsf(cmd_norm);
  if (mag < 0.01f) {
    set_duty(m->ch1, 0);
    set_duty(m->ch2, 0);
    return;
  }

  // Compensate motor stiction deadband cleanly
  float scaled = (MOTOR_DEADBAND_DUTY + (1.0f - MOTOR_DEADBAND_DUTY) * mag) * MOTOR_MAX_DUTY_SCALE;
  if (scaled > 1.0f) scaled = 1.0f;
  uint32_t duty = (uint32_t)(scaled * (float)PWM_MAX_DUTY);

  if (cmd_norm > 0.0f) {
    set_duty(m->ch1, duty);
    set_duty(m->ch2, 0);
  } else {
    set_duty(m->ch1, 0);
    set_duty(m->ch2, duty);
  }
}

void motor_hg7881_stop_all(void) {
  for (int i = 0; i < 4; i++) {
    set_duty(s_motors[i].ch1, 0);
    set_duty(s_motors[i].ch2, 0);
  }
}
