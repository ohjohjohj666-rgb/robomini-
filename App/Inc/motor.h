/* motor.h - MDD10A PWM+DIR 驱动 */
#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
#include "main.h"
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    int8_t   prev_dir;
    uint32_t blank_until;
    float    duty;
} motor_t;
void motor_init(motor_t *m, TIM_HandleTypeDef *htim, uint32_t channel,
                GPIO_TypeDef *dir_port, uint16_t dir_pin);
void motor_set(motor_t *m, float duty);
void motor_stop(motor_t *m);
#endif
