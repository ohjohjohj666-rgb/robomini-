/* app_control.c - 控制主循环：PS2 → 目标 → PID → 电机 */
#include <math.h>
#include "board_pins.h"
#include "app_config.h"
#include "app_control.h"
#include "ps2.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "dbg.h"
static ps2_t   s_ps2;
static motor_t s_mot;
static pidc_t  s_pid;
static motor_t s_mot_b;
static pidc_t  s_pid_b;
static float   s_ch_rpm  = 0.0f;
static float   s_ch_duty = 0.0f;
static uint8_t  s_armed      = 0u;
static uint16_t s_btn_prev   = 0u;
static float    s_set_rpm    = 0.0f;
static float    s_ref_rpm    = 0.0f;
static float    s_duty       = 0.0f;
static int32_t  s_enc_total  = 0;
static uint32_t s_tick_ms    = 0u;
static uint8_t  s_link_alarm = 0u;
volatile app_tele_t g_tel;
static TIM_HandleTypeDef s_srv_tim;
static float             s_servo_deg = SERVO_DEFAULT_DEG;
/* 舵机：TIM9_CH1 / PA2，50 Hz PWM */
static void servo_hw_init(void)
{
    GPIO_InitTypeDef   g = {0};
    TIM_OC_InitTypeDef oc = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM9_CLK_ENABLE();
    g.Pin       = GPIO_PIN_2;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF3_TIM9;
    HAL_GPIO_Init(GPIOA, &g);
    s_srv_tim.Instance               = TIM9;
    s_srv_tim.Init.Prescaler         = 168u - 1u;
    s_srv_tim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_srv_tim.Init.Period            = 20000u - 1u;
    s_srv_tim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_srv_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&s_srv_tim);
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = SERVO_PULSE_MID_US;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&s_srv_tim, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&s_srv_tim, TIM_CHANNEL_1);
}
/* 0~180° → 500~2500 us 脉宽 */
static void servo_set_deg(float deg)
{
    uint32_t pulse;
    if (deg < 0.0f)   deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    s_servo_deg = deg;
    pulse = (uint32_t)((float)SERVO_PULSE_MIN_US
                       + (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) * deg / 180.0f);
    __HAL_TIM_SET_COMPARE(&s_srv_tim, TIM_CHANNEL_1, pulse);
}
/* 左摇杆 → 有符号目标转速，死区内为 0 */
static float stick_rpm(const ps2_t *p, float max_rpm)
{
    int32_t v, off;
    float   mag;
    if (!p->analog) {
        return 0.0f;
    }
    v = (int32_t)p->ly;
#if STICK_LY_INVERT
    v = 255 - v;
#endif
    off = 128 - v;
    if (off > 127)  off = 127;
    if (off < -127) off = -127;
    if (off > STICK_DEADBAND || off < -STICK_DEADBAND) {
        mag = (fabsf((float)off) - (float)STICK_DEADBAND)
              / (127.0f - (float)STICK_DEADBAND);
        if (mag > 1.0f) mag = 1.0f;
        return (off > 0) ? (mag * max_rpm) : (-mag * max_rpm);
    }
    return 0.0f;
}
/* SYSCLK 不是 168 MHz 时打印警告 */
static void check_ctrl_timer(void)
{
    if ((SystemCoreClock / 1000000u) != 168u) {
        dbg_printf("[WARN] SYSCLK = %lu MHz, expect 168 MHz\r\n",
                   (unsigned long)(SystemCoreClock / 1000000u));
    }
}
/* 在 MX_xxx_Init() 之后调用一次 */
void app_init(void)
{
    dbg_init();
    encoder_start();
    encoder2_start();
    motor_init(&s_mot, &MOT_TIM_HANDLE, MOT_A_CHANNEL,
               MOT_A_DIR_Port, MOT_A_DIR_Pin);
    motor_init(&s_mot_b, &MOT_TIM_HANDLE, MOT_B_CHANNEL,
               MOT_B_DIR_Port, MOT_B_DIR_Pin);
    ps2_init();
    servo_hw_init();
    servo_set_deg(SERVO_DEFAULT_DEG);
    s_ps2.last_ok_ms = HAL_GetTick();
    pid_init(&s_pid, PID_KP, PID_KI, PID_KD, PID_I_LIMIT, PID_D_TAU, PID_OUT_LIMIT);
    pid_reset(&s_pid, 0.0f);
    pid_init(&s_pid_b, CH_KP, CH_KI, CH_KD, CH_I_LIMIT, PID_D_TAU, PID_OUT_LIMIT);
    pid_reset(&s_pid_b, 0.0f);
    check_ctrl_timer();
    s_tick_ms = HAL_GetTick();
    ctrl_timer_start();
    dbg_printf("\r\nPS2 motor speed control ready\r\n");
}
/* 50 Hz 控制循环：读 PS2、升降/底盘 PID、舵机按键 */
void app_control_tick(void)
{
    uint32_t now, dt_ms;
    float    dt, stick, cmd, step, diff, fb, ff, u;
    float    ch_cmd, ch_step, ch_diff, ch_fb, ch_ff, ch_u;
    uint16_t pressed;
    now   = HAL_GetTick();
    dt_ms = now - s_tick_ms;
    s_tick_ms = now;
    dt = (float)dt_ms * 0.001f;
    if ((dt <= 0.0f) || (dt > 0.1f)) {
        dt = CTRL_DT;
    }
    encoder_update();
    encoder2_update();
    s_enc_total += encoder_delta();
    ps2_poll(&s_ps2);
    if ((uint32_t)(now - s_ps2.last_ok_ms) > PS2_TIMEOUT_MS) {
        if (!s_link_alarm) {
            s_link_alarm = 1u;
            dbg_printf("[SAFE] PS2 link lost, motor disabled\r\n");
        }
        s_armed    = 0u;
        s_set_rpm  = 0.0f;
        s_ref_rpm  = 0.0f;
        s_btn_prev = 0u;
        s_duty     = 0.0f;
        s_ch_rpm   = 0.0f;
        s_ch_duty  = 0.0f;
        motor_stop(&s_mot);
        motor_stop(&s_mot_b);
        pid_reset(&s_pid, encoder_rpm());
        pid_reset(&s_pid_b, encoder2_rpm());
        return;
    }
    s_link_alarm = 0u;
    pressed    = (uint16_t)(s_ps2.btn & (uint16_t)(~s_btn_prev));
    s_btn_prev = s_ps2.btn;
    if (pressed & PS2_START) {
        s_armed   = 0u;
        s_set_rpm = 0.0f;
    }
    if (pressed & PS2_CROSS) {
        s_set_rpm = 0.0f;
    }
    if (pressed & PS2_UP) {
        s_set_rpm += RPM_TRIM_STEP;
    }
    if (pressed & PS2_DOWN) {
        s_set_rpm -= RPM_TRIM_STEP;
    }
    if (pressed & PS2_LEFT) {
        s_set_rpm -= LIFT_FINE_STEP;
    }
    if (pressed & PS2_RIGHT) {
        s_set_rpm += LIFT_FINE_STEP;
    }
    if (s_ps2.btn & SERVO_BTN_A) {
        servo_set_deg(s_servo_deg - SERVO_RATE_DPS * dt);
    }
    if (s_ps2.btn & SERVO_BTN_B) {
        servo_set_deg(s_servo_deg + SERVO_RATE_DPS * dt);
    }
    if (s_set_rpm >  RPM_MAX_CMD) s_set_rpm =  RPM_MAX_CMD;
    if (s_set_rpm < -RPM_MAX_CMD) s_set_rpm = -RPM_MAX_CMD;
    stick = stick_rpm(&s_ps2, CH_RPM_MAX);
    if (pressed & PS2_SELECT) {
        if (s_armed) {
            s_armed = 0u;
        } else if (fabsf(stick) < 0.001f) {
            s_armed = 1u;
        }
    }
#if (APP_TEST_OPENLOOP_PERMILLE != 0)
    {
        float td = (float)APP_TEST_OPENLOOP_PERMILLE / 1000.0f;
        s_ref_rpm = 0.0f;
        s_duty = s_armed ? td : 0.0f;
        if (s_armed) {
            motor_set(&s_mot, td);
        } else {
            motor_stop(&s_mot);
        }
        return;
    }
#endif
    cmd = s_armed ? s_set_rpm : 0.0f;
    step = RPM_SLEW * dt;
    diff = cmd - s_ref_rpm;
    if (diff >  step) diff =  step;
    if (diff < -step) diff = -step;
    s_ref_rpm += diff;
    fb = encoder_rpm();
    if ((!s_armed) ||
        (fabsf(s_ref_rpm) < 0.5f && fabsf(fb) < RPM_STOP_BAND)) {
        s_duty = 0.0f;
        motor_stop(&s_mot);
        if (!s_armed) {
            s_ref_rpm = 0.0f;
        }
        pid_reset(&s_pid, fb);
    } else {
        ff = 0.0f;
#if MOT_USE_FF
        ff = s_ref_rpm / RPM_AT_FULL_DUTY;
#endif
        u = pid_step(&s_pid, s_ref_rpm, fb, ff, dt);
        s_duty = u;
        motor_set(&s_mot, u);
    }
    ch_cmd = s_armed ? stick_rpm(&s_ps2, CH_RPM_MAX) : 0.0f;
    ch_step = CH_RPM_SLEW * dt;
    ch_diff = ch_cmd - s_ch_rpm;
    if (ch_diff >  ch_step) ch_diff =  ch_step;
    if (ch_diff < -ch_step) ch_diff = -ch_step;
    s_ch_rpm += ch_diff;
    ch_fb = encoder2_rpm();
    if ((!s_armed) ||
        (fabsf(s_ch_rpm) < 0.5f && fabsf(ch_fb) < CH_STOP_BAND)) {
        s_ch_duty = 0.0f;
        motor_stop(&s_mot_b);
        if (!s_armed) {
            s_ch_rpm = 0.0f;
        }
        pid_reset(&s_pid_b, ch_fb);
    } else {
        ch_ff = s_ch_rpm / CH_RPM_AT_FULL;
        ch_u  = pid_step(&s_pid_b, s_ch_rpm, ch_fb, ch_ff, dt);
        s_ch_duty = ch_u;
        motor_set(&s_mot_b, ch_u);
    }
}
/* 遥测快照，给调试打印 / Watch 用 */
void app_get_telemetry(app_tele_t *t)
{
    uint8_t ok;
    ok = ((uint32_t)(HAL_GetTick() - s_ps2.last_ok_ms) <= PS2_TIMEOUT_MS) ? 1u : 0u;
    t->set_rpm = s_set_rpm;
    t->ref_rpm = s_ref_rpm;
    t->fb_rpm  = encoder_rpm();
    t->duty    = s_duty;
    t->ch_rpm  = s_ch_rpm;
    t->ch_fb   = encoder2_rpm();
    t->ch_duty = s_ch_duty;
    t->pos     = s_enc_total;
    t->btn     = s_ps2.btn;
    t->armed   = s_armed;
    t->ps2_ok  = ok;
    t->ps2_an  = s_ps2.analog;
    t->lx      = s_ps2.lx;
    t->ly      = s_ps2.ly;
    t->ps2_err = s_ps2.err_cnt;
}
/* 20 Hz 串口调试输出 */
void app_loop(void)
{
#if DBG_ENABLE
    static uint32_t last = 0u;
    app_tele_t t;
    if ((uint32_t)(HAL_GetTick() - last) >= DBG_PERIOD_MS) {
        last = HAL_GetTick();
        app_get_telemetry(&t);
        g_tel = t;
#if DBG_VOFA_PLOT
        dbg_printf("%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
                   (double)t.ch_rpm,
                   (double)t.ch_fb,
                   (double)(t.ch_duty * 100.0f),
                   (double)t.ref_rpm,
                   (double)t.fb_rpm);
#else
        dbg_printf("set=%6.1f ref=%6.1f fb=%6.1f duty=%6.1f%% | ch=%6.1f chfb=%6.1f chd=%6.1f%% | pos=%ld arm=%d ps2=%d an=%d LY=%3u sv=%3.0f err=%lu\r\n",
                   (double)t.set_rpm,
                   (double)t.ref_rpm,
                   (double)t.fb_rpm,
                   (double)(t.duty * 100.0f),
                   (double)t.ch_rpm,
                   (double)t.ch_fb,
                   (double)(t.ch_duty * 100.0f),
                   (long)t.pos,
                   (int)t.armed,
                   (int)t.ps2_ok,
                   (int)t.ps2_an,
                   (unsigned)t.ly,
                   (double)s_servo_deg,
                   (unsigned long)t.ps2_err);
#endif
    }
#endif
}
