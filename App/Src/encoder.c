/* encoder.c - 编码器测速 */
#include "board_pins.h"
#include "app_config.h"
#include "encoder.h"
static uint32_t s_last_cnt = 0;
static int32_t  s_delta    = 0;
static float    s_rpm_raw  = 0.0f;
static float    s_rpm_filt = 0.0f;
/* TIM2 编码器模式（32 位），PA0/PA1 */
void encoder_start(void)
{
    __HAL_TIM_SET_COUNTER(&ENC_TIM_HANDLE, 0);
    s_last_cnt = 0;
    s_delta    = 0;
    s_rpm_raw  = 0.0f;
    s_rpm_filt = 0.0f;
    HAL_TIM_Encoder_Start(&ENC_TIM_HANDLE, TIM_CHANNEL_ALL);
}
/* 读本次脉冲差，更新滤波后的转速 */
void encoder_update(void)
{
    uint32_t now;
    int32_t  d;
    float    alpha;
    now = __HAL_TIM_GET_COUNTER(&ENC_TIM_HANDLE);
    d = (int32_t)(now - s_last_cnt);
    s_last_cnt = now;
    s_delta = d;
    s_rpm_raw = ((float)d * 60.0f) / (ENC_COUNTS_PER_REV * CTRL_DT) * (float)ENC_SIGN;
    if (SPEED_LPF_TAU > 0.0f) {
        alpha = CTRL_DT / (SPEED_LPF_TAU + CTRL_DT);
        s_rpm_filt += alpha * (s_rpm_raw - s_rpm_filt);
    } else {
        s_rpm_filt = s_rpm_raw;
    }
}
/* 滤波后的转速 */
float encoder_rpm(void)
{
    return s_rpm_filt;
}
/* 未滤波转速 */
float encoder_rpm_raw(void)
{
    return s_rpm_raw;
}
/* 本周期脉冲数（标定用） */
int32_t encoder_delta(void)
{
    return s_delta;
}
static TIM_HandleTypeDef s_htim8;
static uint16_t s_last2    = 0;
static float    s_rpm2_raw = 0.0f;
static float    s_rpm2_filt = 0.0f;
/* TIM8 编码器模式（16 位），PC6/PC7，代码里初始化 */
void encoder2_start(void)
{
    GPIO_InitTypeDef        g = {0};
    TIM_Encoder_InitTypeDef e = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOC, &g);
    s_htim8.Instance               = TIM8;
    s_htim8.Init.Prescaler         = 0;
    s_htim8.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim8.Init.Period            = 0xFFFFu;
    s_htim8.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim8.Init.RepetitionCounter = 0;
    s_htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    e.EncoderMode  = TIM_ENCODERMODE_TI12;
    e.IC1Polarity  = TIM_ICPOLARITY_RISING;
    e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC1Prescaler = TIM_ICPSC_DIV1;
    e.IC1Filter    = 10;
    e.IC2Polarity  = TIM_ICPOLARITY_RISING;
    e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler = TIM_ICPSC_DIV1;
    e.IC2Filter    = 10;
    HAL_TIM_Encoder_Init(&s_htim8, &e);
    __HAL_TIM_SET_COUNTER(&s_htim8, 0);
    HAL_TIM_Encoder_Start(&s_htim8, TIM_CHANNEL_ALL);
    s_last2     = 0u;
    s_rpm2_raw  = 0.0f;
    s_rpm2_filt = 0.0f;
}
/* 16 位计数器，用 uint16 差值处理回绕 */
void encoder2_update(void)
{
    uint16_t now;
    int16_t  d;
    float    alpha;
    now = (uint16_t)__HAL_TIM_GET_COUNTER(&s_htim8);
    d = (int16_t)(uint16_t)(now - s_last2);
    s_last2 = now;
    s_rpm2_raw = ((float)d * 60.0f) / (CH_COUNTS_PER_REV * CTRL_DT) * (float)CH_ENC_SIGN;
    if (SPEED_LPF_TAU > 0.0f) {
        alpha = CTRL_DT / (SPEED_LPF_TAU + CTRL_DT);
        s_rpm2_filt += alpha * (s_rpm2_raw - s_rpm2_filt);
    } else {
        s_rpm2_filt = s_rpm2_raw;
    }
}
/* 底盘滤波后的转速 */
float encoder2_rpm(void)
{
    return s_rpm2_filt;
}
