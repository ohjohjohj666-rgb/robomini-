/* dbg.c - USART1 调试打印 */
#include <stdio.h>
#include <stdarg.h>
#include "main.h"
#include "app_config.h"
#include "dbg.h"
#if (DBG_ENABLE && DBG_USE_UART)
extern UART_HandleTypeDef huart1;
#endif
/* USART1 由 CubeMX 初始化（MX_USART1_UART_Init） */
void dbg_init(void)
{
}
/* 类似 printf，走 USART1（阻塞，115200 下约 8 ms） */
void dbg_printf(const char *fmt, ...)
{
#if DBG_ENABLE
    char    buf[160];
    va_list ap;
    int     n;
    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n > (int)sizeof(buf) - 1) {
        n = (int)sizeof(buf) - 1;
    }
#if DBG_USE_UART
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 50);
#else
    {
        char *p;
        for (p = buf; *p != '\0'; p++) {
            ITM_SendChar((uint32_t)(uint8_t)(*p));
        }
    }
#endif
#else
    (void)fmt;
#endif
}
