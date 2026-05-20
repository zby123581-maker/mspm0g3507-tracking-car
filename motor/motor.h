#ifndef __MOTOR_H
#define __MOTOR_H

#include "ti_msp_dl_config.h"

// PWM 最大值（period = 3200，对应 10kHz）
#define MOTOR_PWM_MAX  3200

// 电机方向枚举
typedef enum {
    MOTOR_STOP = 0,
    MOTOR_FORWARD,
    MOTOR_REVERSE
} Motor_Direction;

// 初始化电机（启动 PWM 计数器）
void Motor_Init(void);

// 左轮控制
void Motor_Left_SetSpeed(int16_t speed);   // speed: -3200 ~ +3200
void Motor_Left_Forward(uint16_t speed);
void Motor_Left_Reverse(uint16_t speed);
void Motor_Left_Stop(void);

// 右轮控制
void Motor_Right_SetSpeed(int16_t speed);  // speed: -3200 ~ +3200
void Motor_Right_Forward(uint16_t speed);
void Motor_Right_Reverse(uint16_t speed);
void Motor_Right_Stop(void);

// 两个轮子同时控制
void Motor_Both_Stop(void);
void Motor_Both_SetSpeed(int16_t left_speed, int16_t right_speed);

#endif /* __MOTOR_H */
