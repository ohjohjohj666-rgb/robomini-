/* pid.h - PID 控制器 */
#ifndef PID_H
#define PID_H
typedef struct {
    float kp;
    float ki;
    float kd;
    float i_term;
    float i_limit;
    float d_tau;
    float d_filt;
    float fb_prev;
    float out_min;
    float out_max;
    float out;
} pidc_t;
void  pid_init(pidc_t *p, float kp, float ki, float kd,
               float i_limit, float d_tau, float out_limit);
void  pid_reset(pidc_t *p, float fb);
float pid_step(pidc_t *p, float ref, float fb, float ff, float dt);
#endif
