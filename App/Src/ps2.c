/* ps2.c - PS2 手柄驱动（软件 SPI） */
#include "board_pins.h"
#include "app_config.h"
#include "ps2.h"
#define PS2_NBYTES   9
#define PS2_DLY_US   4
#define CS_LOW()    HAL_GPIO_WritePin(PS2_CS_Port,  PS2_CS_Pin,  GPIO_PIN_RESET)
#define CS_HIGH()   HAL_GPIO_WritePin(PS2_CS_Port,  PS2_CS_Pin,  GPIO_PIN_SET)
#define CLK_LOW()   HAL_GPIO_WritePin(PS2_CLK_Port, PS2_CLK_Pin, GPIO_PIN_RESET)
#define CLK_HIGH()  HAL_GPIO_WritePin(PS2_CLK_Port, PS2_CLK_Pin, GPIO_PIN_SET)
#define CMD_LOW()   HAL_GPIO_WritePin(PS2_CMD_Port, PS2_CMD_Pin, GPIO_PIN_RESET)
#define CMD_HIGH()  HAL_GPIO_WritePin(PS2_CMD_Port, PS2_CMD_Pin, GPIO_PIN_SET)
#define DAT_READ()  HAL_GPIO_ReadPin(PS2_DAT_Port,  PS2_DAT_Pin)
static const uint8_t c_poll[PS2_NBYTES] = {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
/* DWT 周期计数器，用来做微秒延时 */
static void dwt_delay_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}
/* 忙等延时（可在中断里用） */
static void delay_us(uint32_t us)
{
    uint32_t ticks_per_us, start, ticks;
    ticks_per_us = SystemCoreClock / 1000000u;
    if (ticks_per_us == 0u) {
        ticks_per_us = 168u;
    }
    start = DWT->CYCCNT;
    ticks = us * ticks_per_us;
    while ((DWT->CYCCNT - start) < ticks) {
    }
}
/* 收发 9 字节，LSB 先行，约 125 kHz */
static void ps2_xfer(const uint8_t *tx, uint8_t *rx)
{
    uint8_t i, b, in, out;
    CS_LOW();
    delay_us(10);
    for (i = 0; i < PS2_NBYTES; i++) {
        out = tx[i];
        in  = 0u;
        for (b = 0; b < 8u; b++) {
            if (out & (uint8_t)(1u << b)) {
                CMD_HIGH();
            } else {
                CMD_LOW();
            }
            delay_us(PS2_DLY_US);
            CLK_LOW();
            delay_us(PS2_DLY_US);
            if (DAT_READ() == GPIO_PIN_SET) {
                in |= (uint8_t)(1u << b);
            }
            delay_us(PS2_DLY_US);
            CLK_HIGH();
            delay_us(PS2_DLY_US);
        }
        rx[i] = in;
    }
    CS_HIGH();
    delay_us(PS2_DLY_US * 2u);
    CMD_HIGH();
}
/* 空闲电平，等待接收器上电 */
void ps2_init(void)
{
    dwt_delay_init();
    CS_HIGH();
    CLK_HIGH();
    CMD_HIGH();
    HAL_Delay(20);
}
/* 轮询一帧：01 42 00 ... */
void ps2_poll(ps2_t *p)
{
    uint8_t  rx[PS2_NBYTES];
    uint8_t  i;
    ps2_xfer(c_poll, rx);
    for (i = 0; i < PS2_NBYTES; i++) {
        p->buf[i] = rx[i];
    }
    if (rx[1] == PS2_ID_ANALOG || rx[1] == PS2_ID_DIGITAL) {
        p->analog     = (rx[1] == PS2_ID_ANALOG) ? 1u : 0u;
        p->last_ok_ms = HAL_GetTick();
        p->btn = (uint16_t)(~(uint16_t)(rx[3] | ((uint16_t)rx[4] << 8)));
        p->rx = rx[5];
        p->ry = rx[6];
        p->lx = rx[7];
        p->ly = rx[8];
    } else {
        p->err_cnt++;
    }
}
/* 辅助函数：mask 里的位全部按下返回 1 */
uint8_t ps2_pressed(const ps2_t *p, uint16_t mask)
{
    return ((p->btn & mask) == mask) ? 1u : 0u;
}
