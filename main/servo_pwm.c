#include "servo_pwm.h"

#include "esp_check.h"
#include "esp_log.h"
#include "driver/mcpwm_prelude.h"

static const char *TAG = "servo_pwm";

#define SERVO_TIMEBASE_RESOLUTION_HZ 1000000

static mcpwm_cmpr_handle_t s_cmp[2];
static uint32_t s_idle_us[2] = {SERVO_PWM_A_IDLE_US, SERVO_PWM_B_IDLE_US};
static bool s_ready;

static uint32_t clamp_pulse(uint32_t pulse_us)
{
    if (pulse_us < SERVO_PWM_PULSE_MIN_US) {
        return SERVO_PWM_PULSE_MIN_US;
    }
    if (pulse_us > SERVO_PWM_PULSE_MAX_US) {
        return SERVO_PWM_PULSE_MAX_US;
    }
    return pulse_us;
}

static esp_err_t setup_channel(mcpwm_oper_handle_t oper, int index, int gpio_num, uint32_t idle_us)
{
    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper, &comparator_config, &s_cmp[index]), TAG, "new comparator");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(s_cmp[index], idle_us), TAG, "set idle pulse");

    mcpwm_gen_handle_t generator = NULL;
    mcpwm_generator_config_t generator_config = {
        .gen_gpio_num = gpio_num,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &generator_config, &generator), TAG, "new generator");

    /* 计数到 0 拉高，到达比较值拉低，高电平宽度即正脉宽。 */
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_timer_event(
                            generator,
                            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)),
                        TAG, "set timer action");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(
                            generator,
                            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmp[index], MCPWM_GEN_ACTION_LOW)),
                        TAG, "set compare action");
    return ESP_OK;
}

esp_err_t servo_pwm_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    s_idle_us[SERVO_CH_A] = SERVO_PWM_A_IDLE_US;
    s_idle_us[SERVO_CH_B] = SERVO_PWM_B_IDLE_US;

    mcpwm_timer_handle_t timer = NULL;
    mcpwm_timer_config_t timer_config = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = SERVO_TIMEBASE_RESOLUTION_HZ,
        .period_ticks = SERVO_PWM_PERIOD_US,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_config, &timer), TAG, "new timer");

    mcpwm_oper_handle_t oper = NULL;
    mcpwm_operator_config_t operator_config = {
        .group_id = 0,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&operator_config, &oper), TAG, "new operator");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper, timer), TAG, "connect timer");

    ESP_RETURN_ON_ERROR(setup_channel(oper, SERVO_CH_A, SERVO_PWM_GPIO_A, s_idle_us[SERVO_CH_A]), TAG, "setup A");
    ESP_RETURN_ON_ERROR(setup_channel(oper, SERVO_CH_B, SERVO_PWM_GPIO_B, s_idle_us[SERVO_CH_B]), TAG, "setup B");

    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer), TAG, "enable timer");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP), TAG, "start timer");

    s_ready = true;
    ESP_LOGI(TAG, "A=GPIO%d idle=%lus B=GPIO%d idle=%lus period=%dus",
             SERVO_PWM_GPIO_A, (unsigned long)s_idle_us[SERVO_CH_A],
             SERVO_PWM_GPIO_B, (unsigned long)s_idle_us[SERVO_CH_B],
             SERVO_PWM_PERIOD_US);
    return ESP_OK;
}

esp_err_t servo_pwm_set_pulse_us(servo_ch_t ch, uint32_t pulse_us)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ch != SERVO_CH_A && ch != SERVO_CH_B) {
        return ESP_ERR_INVALID_ARG;
    }
    return mcpwm_comparator_set_compare_value(s_cmp[ch], clamp_pulse(pulse_us));
}

uint32_t servo_pwm_get_idle_us(servo_ch_t ch)
{
    if (ch != SERVO_CH_A && ch != SERVO_CH_B) {
        return 0;
    }
    return s_idle_us[ch];
}

esp_err_t servo_pwm_set_idle_us(servo_ch_t ch, uint32_t pulse_us, bool apply_now)
{
    if (ch != SERVO_CH_A && ch != SERVO_CH_B) {
        return ESP_ERR_INVALID_ARG;
    }
    s_idle_us[ch] = clamp_pulse(pulse_us);
    if (!apply_now) {
        return ESP_OK;
    }
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    return servo_pwm_set_pulse_us(ch, s_idle_us[ch]);
}

esp_err_t servo_pwm_apply(servo_ctrl_t ctrl)
{
    switch (ctrl) {
    case SERVO_CTRL_STOP:
        ESP_RETURN_ON_ERROR(servo_pwm_set_pulse_us(SERVO_CH_A, s_idle_us[SERVO_CH_A]), TAG, "A idle");
        return servo_pwm_set_pulse_us(SERVO_CH_B, s_idle_us[SERVO_CH_B]);
    case SERVO_CTRL_FORWARD:
        return servo_pwm_set_pulse_us(SERVO_CH_A, SERVO_PWM_A_FORWARD_US);
    case SERVO_CTRL_BACKWARD:
        return servo_pwm_set_pulse_us(SERVO_CH_A, SERVO_PWM_A_BACKWARD_US);
    case SERVO_CTRL_LEFT:
        return servo_pwm_set_pulse_us(SERVO_CH_B, SERVO_PWM_B_LEFT_US);
    case SERVO_CTRL_RIGHT:
        return servo_pwm_set_pulse_us(SERVO_CH_B, SERVO_PWM_B_RIGHT_US);
    default:
        return ESP_ERR_INVALID_ARG;
    }
}
