/* app_hooks.c - TIM6 50 Hz 控制节拍 */
#include "board_pins.h"
#include "app_config.h"
#include "app_control.h"
static TIM_HandleTypeDef s_htim6;
/* TIM6 50 Hz，优先级 1（高于 SysTick） */
void ctrl_timer_start(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();
    s_htim6.Instance               = TIM6;
    s_htim6.Init.Prescaler         = CTRL_TIM_PSC;
    s_htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim6.Init.Period            = CTRL_TIM_ARR;
    s_htim6.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&s_htim6) != HAL_OK) {
        return;
    }
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    HAL_TIM_Base_Start_IT(&s_htim6);
}
/* TIM6 中断入口（CubeMX 不生成） */
void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&s_htim6);
}
/* TIM6 更新中断 → 控制节拍 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        app_control_tick();
    }
}
