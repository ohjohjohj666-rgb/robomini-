/* encoder.h - 编码器测速（TIM2 / TIM8） */
#ifndef ENCODER_H
#define ENCODER_H
#include <stdint.h>
void    encoder_start(void);
void    encoder_update(void);
float   encoder_rpm(void);
float   encoder_rpm_raw(void);
int32_t encoder_delta(void);
void    encoder2_start(void);
void    encoder2_update(void);
float   encoder2_rpm(void);
#endif
