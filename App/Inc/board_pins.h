/* board_pins.h - 引脚与定时器映射 */

#ifndef BOARD_PINS_H
#define BOARD_PINS_H
#include "main.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

#define ENC_TIM_HANDLE    htim2   /* TIM2: lift encoder */
#define MOT_TIM_HANDLE    htim3   /* TIM3: 20 kHz PWM */

/* MDD10A 通道1（升降） */
#define MOT_A_CHANNEL     TIM_CHANNEL_3
#define MOT_A_DIR_Port    GPIOC
#define MOT_A_DIR_Pin     GPIO_PIN_4

/* MDD10A 通道2（底盘） */
#define MOT_B_CHANNEL     TIM_CHANNEL_4
#define MOT_B_DIR_Port    GPIOC
#define MOT_B_DIR_Pin     GPIO_PIN_5

/* PS2 接收器，软件 SPI（PG2~PG5） */
#define PS2_CS_Port       GPIOG
#define PS2_CS_Pin        GPIO_PIN_2
#define PS2_CLK_Port      GPIOG
#define PS2_CLK_Pin       GPIO_PIN_3
#define PS2_CMD_Port      GPIOG
#define PS2_CMD_Pin       GPIO_PIN_4
#define PS2_DAT_Port      GPIOG
#define PS2_DAT_Pin       GPIO_PIN_5

#endif
