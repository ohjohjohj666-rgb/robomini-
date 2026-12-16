/* ps2.h - PS2 手柄驱动（软件 SPI） */
#ifndef PS2_H
#define PS2_H
#include <stdint.h>
#define PS2_ID_ANALOG   0x73
#define PS2_ID_DIGITAL  0x41
#define PS2_SELECT      (1u << 0)
#define PS2_L3          (1u << 1)
#define PS2_R3          (1u << 2)
#define PS2_START       (1u << 3)
#define PS2_UP          (1u << 4)
#define PS2_RIGHT       (1u << 5)
#define PS2_DOWN        (1u << 6)
#define PS2_LEFT        (1u << 7)
#define PS2_L2          (1u << 8)
#define PS2_R2          (1u << 9)
#define PS2_L1          (1u << 10)
#define PS2_R1          (1u << 11)
#define PS2_TRIANGLE    (1u << 12)
#define PS2_CIRCLE      (1u << 13)
#define PS2_CROSS       (1u << 14)
#define PS2_SQUARE      (1u << 15)
typedef struct {
    uint8_t  buf[9];
    uint8_t  analog;
    uint16_t btn;
    uint8_t  lx, ly;
    uint8_t  rx, ry;
    uint32_t last_ok_ms;
    uint32_t err_cnt;
} ps2_t;
void ps2_init(void);
void ps2_poll(ps2_t *p);
uint8_t ps2_pressed(const ps2_t *p, uint16_t mask);
#endif
