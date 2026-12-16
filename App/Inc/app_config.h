/* app_config.h - 可调参数 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---- 升降电机（MDD10A 通道1）：编码器与转速量程 ---- */
#define ENCODER_PPR              11
#define ENCODER_EDGES_PER_CYCLE   2
#define GEAR_RATIO              131.0f
#define ENC_SIGN                  1
#define ENC_COUNTS_PER_REV  ((float)(ENCODER_PPR * ENCODER_EDGES_PER_CYCLE) * GEAR_RATIO)

/* ---- 控制周期：50 Hz（TIM6 在 app_hooks.c 里初始化） ---- */
#define CTRL_FREQ_HZ    50
#define CTRL_DT         (1.0f / (float)CTRL_FREQ_HZ)
#define CTRL_TIM_PSC    8399u
#define CTRL_TIM_ARR    199u

/* ---- 升降转速指令 ---- */
#define RPM_MAX_CMD       130.0f
#define RPM_AT_FULL_DUTY  145.0f
#define RPM_SLEW          120.0f
#define RPM_TRIM_STEP      (RPM_MAX_CMD / 4.0f)
#define RPM_STOP_BAND       8.0f

/* ---- 摇杆 ---- */
#define STICK_DEADBAND     12
#define STICK_LY_INVERT     0

/* ---- PID（升降） ---- */
#define PID_KP          0.0020f
#define PID_KI          0.0015f
#define PID_KD          0.0000f
#define PID_I_LIMIT      0.35f
#define PID_D_TAU        0.02f
#define PID_OUT_LIMIT     1.0f

/* ---- 电机输出 ---- */
#define MOT_PWM_FREQ_HZ   20000u
#define MOT_MIN_DUTY       0.03f
#define MOT_DIR_BLANK_MS   20u
#define MOT_USE_FF          1
#define PS2_TIMEOUT_MS    150u
#define SPEED_LPF_TAU    0.02f

/* ---- 底盘电机（MDD10A 通道2，编码器 TIM8） ---- */
#define CH_PPR               11
#define CH_EDGES              2
#define CH_GEAR_RATIO       131.0f
#define CH_COUNTS_PER_REV   ((float)(CH_PPR * CH_EDGES) * CH_GEAR_RATIO)
#define CH_ENC_SIGN          1
#define CH_RPM_MAX         120.0f
#define CH_RPM_AT_FULL     135.0f
#define CH_RPM_SLEW        400.0f
#define CH_STOP_BAND         5.0f
#define CH_KP                0.006f
#define CH_KI                0.005f
#define CH_KD                0.0000f
#define CH_I_LIMIT           0.35f

/* ---- 升降微调（十字键左右） ---- */
#define LIFT_FINE_STEP       2.0f

/* ---- 舵机（TIM9_CH1 / PA2） ---- */
#define SERVO_BTN_A     PS2_L1
#define SERVO_BTN_B     PS2_L2
#define SERVO_PULSE_MIN_US   500u
#define SERVO_PULSE_MID_US  1500u
#define SERVO_PULSE_MAX_US  2400u
#define SERVO_STEP_DEG       10.0f
#define SERVO_RATE_DPS       90.0f
#define SERVO_DEFAULT_DEG    90.0f

/* ---- 调试 ---- */
#define DBG_ENABLE          1
#define DBG_USE_UART        1
#define DBG_PERIOD_MS      50u
#define DBG_VOFA_PLOT       1
#define APP_TEST_OPENLOOP_PERMILLE   0

#endif
