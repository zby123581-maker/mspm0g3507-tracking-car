#ifndef __PID_H
#define __PID_H

#include "ti_msp_dl_config.h"

// PID 控制器结构体
typedef struct {
    float target_val;   // 目标值
    float actual_val;   // 实际值
    float err;          // 当前误差
    float err_last;     // 上次误差
    float err_sum;      // 误差累积（积分项）
    float Kp;           // 比例系数
    float Ki;           // 积分系数
    float Kd;           // 微分系数
    float int_max;      // 积分限幅
} tPid;

// 初始化所有 PID 实例
void PID_Init(void);

// PID 计算（位置式）
float PID_Realize(tPid *pid, float actual_val);

// 获取 PID 实例指针
tPid* PID_GetMotorLeft(void);
tPid* PID_GetMotorRight(void);
tPid* PID_GetSteering(void);

#endif /* __PID_H */
