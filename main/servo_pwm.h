#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* 周期 3030us，频率 1000000/3030 ≈ 330.03Hz。正脉宽高电平。 */
#define SERVO_PWM_PERIOD_US      3030
#define SERVO_PWM_PULSE_MIN_US   900
#define SERVO_PWM_PULSE_MAX_US   2000

#define SERVO_PWM_GPIO_A         13
#define SERVO_PWM_GPIO_B         14

/* A：前后。B：左右。 */
#define SERVO_PWM_A_IDLE_US      1480
#define SERVO_PWM_A_FORWARD_US   2000
#define SERVO_PWM_A_BACKWARD_US  900
#define SERVO_PWM_B_IDLE_US      1485
#define SERVO_PWM_B_LEFT_US      900
#define SERVO_PWM_B_RIGHT_US     2000

typedef enum {
    SERVO_CH_A = 0,
    SERVO_CH_B = 1,
} servo_ch_t;

typedef enum {
    SERVO_CTRL_STOP = 0,
    SERVO_CTRL_FORWARD,
    SERVO_CTRL_BACKWARD,
    SERVO_CTRL_LEFT,
    SERVO_CTRL_RIGHT,
} servo_ctrl_t;

/* 两路分别输出 A/B 中位，然后持续输出。 */
esp_err_t servo_pwm_init(void);

/* 正脉宽限制在 900–2000us。A、B 互不影响。 */
esp_err_t servo_pwm_set_pulse_us(servo_ch_t ch, uint32_t pulse_us);

/* 读写运行时中值；set 成功后若 apply_now 为 true 则立刻输出该中值。 */
uint32_t servo_pwm_get_idle_us(servo_ch_t ch);
esp_err_t servo_pwm_set_idle_us(servo_ch_t ch, uint32_t pulse_us, bool apply_now);

/* STOP 两路回运行时中位。前进/后退只改 A，左转/右转只改 B。 */
esp_err_t servo_pwm_apply(servo_ctrl_t ctrl);
