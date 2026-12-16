/* pid.c - PID 控制器 */
#include "pid.h"
/* 限幅 */
static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}
/* 设置增益和限幅 */
void pid_init(pidc_t *p, float kp, float ki, float kd,
              float i_limit, float d_tau, float out_limit)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->i_term = 0.0f;
    p->i_limit = (i_limit < 0.0f) ? -i_limit : i_limit;
    p->d_tau = d_tau;
    p->d_filt = 0.0f;
    p->fb_prev = 0.0f;
    p->out_min = -out_limit;
    p->out_max = out_limit;
    p->out = 0.0f;
}
/* 清积分和微分状态 */
void pid_reset(pidc_t *p, float fb)
{
    p->i_term = 0.0f;
    p->d_filt = 0.0f;
    p->fb_prev = fb;
    p->out = 0.0f;
}
/* 执行一拍：P + I + D(对测量值) + 前馈 */
float pid_step(pidc_t *p, float ref, float fb, float ff, float dt)
{
    float err, d_raw, alpha, d_term, p_term, out_unsat, out;
    if (dt <= 0.0f) {
        return p->out;
    }
    err = ref - fb;
    d_raw = (fb - p->fb_prev) / dt;
    p->fb_prev = fb;
    if (p->d_tau > 0.0f) {
        alpha = dt / (p->d_tau + dt);
        p->d_filt += alpha * (d_raw - p->d_filt);
    } else {
        p->d_filt = d_raw;
    }
    p_term = p->kp * err;
    d_term = -p->kd * p->d_filt;
    out_unsat = p_term + p->i_term + d_term + ff;
    out = clampf(out_unsat, p->out_min, p->out_max);
    if (out == out_unsat) {
        p->i_term += p->ki * err * dt;
        p->i_term = clampf(p->i_term, -p->i_limit, p->i_limit);
    }
    if ((err > 0.0f && p->i_term < 0.0f) || (err < 0.0f && p->i_term > 0.0f)) {
        p->i_term *= 0.9f;
    }
    p->out = out;
    return out;
}
