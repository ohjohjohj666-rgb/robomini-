/* motor.c - MDD10A PWM+DIR 驱动 */
#include <math.h>
#include "board_pins.h"
#include "app_config.h"
#include "motor.h"
/* ARR + 1 */
static uint32_t pwm_period(TIM_HandleTypeDef *htim)
{
    return (uint32_t)__HAL_TIM_GET_AUTORELOAD(htim) + 1u;
}
/* 绑定定时器通道和 DIR 引脚，PWM 从 0 开始 */
void motor_init(motor_t *m, TIM_HandleTypeDef *htim, uint32_t channel,
                GPIO_TypeDef *dir_port, uint16_t dir_pin)
{
    m->htim        = htim;
    m->channel     = channel;
    m->dir_port    = dir_port;
    m->dir_pin     = dir_pin;
    m->prev_dir    = 0;
    m->blank_until = 0;
    m->duty        = 0.0f;
    __HAL_TIM_SET_COMPARE(htim, channel, 0);
    HAL_TIM_PWM_Start(htim, channel);
    HAL_GPIO_WritePin(dir_port, dir_pin, GPIO_PIN_RESET);
}
/* PWM = 0 */
void motor_stop(motor_t *m)
{
    __HAL_TIM_SET_COMPARE(m->htim, m->channel, 0);
    m->duty = 0.0f;
}
/* 有符号占空比 -1~1 → DIR + PWM，含死区和换向缓冲 */
void motor_set(motor_t *m, float duty)
{
    float    mag;
    int8_t   dir;
    uint32_t now, ccr;
    if (duty > 1.0f)  duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;
    mag = fabsf(duty);
    if (mag < MOT_MIN_DUTY) {
        motor_stop(m);
        return;
    }
    dir = (duty > 0.0f) ? 1 : -1;
    now = HAL_GetTick();
    if (dir != m->prev_dir) {
        __HAL_TIM_SET_COMPARE(m->htim, m->channel, 0);
        HAL_GPIO_WritePin(m->dir_port, m->dir_pin,
                          (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        m->prev_dir    = dir;
        m->blank_until = now + MOT_DIR_BLANK_MS;
        m->duty        = 0.0f;
        return;
    }
    if ((int32_t)(now - m->blank_until) < 0) {
        m->duty = 0.0f;
        return;
    }
    ccr = (uint32_t)(mag * (float)pwm_period(m->htim) + 0.5f);
    if (ccr > pwm_period(m->htim)) {
        ccr = pwm_period(m->htim);
    }
    __HAL_TIM_SET_COMPARE(m->htim, m->channel, ccr);
    m->duty = (dir > 0) ? mag : -mag;
}
