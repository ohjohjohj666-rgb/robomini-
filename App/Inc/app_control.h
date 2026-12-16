/* app_control.h - 应用入口与遥测 */
#ifndef APP_CONTROL_H
#define APP_CONTROL_H
#include <stdint.h>
typedef struct {
    float    set_rpm;
    float    ref_rpm;
    float    fb_rpm;
    float    duty;
    float    ch_rpm;
    float    ch_fb;
    float    ch_duty;
    int32_t  pos;
    uint16_t btn;
    uint8_t  armed;
    uint8_t  ps2_ok;
    uint8_t  ps2_an;
    uint8_t  lx, ly;
    uint32_t ps2_err;
} app_tele_t;
void app_init(void);
void app_loop(void);
void app_control_tick(void);
void app_get_telemetry(app_tele_t *t);
void ctrl_timer_start(void);
extern volatile app_tele_t g_tel;
#endif
