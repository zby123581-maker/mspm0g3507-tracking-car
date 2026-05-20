#include "pid.h"

// ============================================================
// PID 控制器模块
// 从 STM32 项目移植，逻辑完全一致
// ============================================================

// PID 实例
static tPid pid_motor_left;    // 左轮速度 PID
static tPid pid_motor_right;   // 右轮速度 PID
static tPid pid_steering;      // 转向 PID


void PID_Init(void)
{
    // ---- 左轮速度 PID ----
    pid_motor_left.target_val = 0.0f;
    pid_motor_left.actual_val = 0.0f;
    pid_motor_left.err = 0.0f;
    pid_motor_left.err_last = 0.0f;
    pid_motor_left.err_sum = 0.0f;
    pid_motor_left.Kp = 2.7f;
    pid_motor_left.Ki = 0.2f;
    pid_motor_left.Kd = 0.0f;
    pid_motor_left.int_max = 60.0f;

    // ---- 右轮速度 PID ----
    pid_motor_right.target_val = 0.0f;
    pid_motor_right.actual_val = 0.0f;
    pid_motor_right.err = 0.0f;
    pid_motor_right.err_last = 0.0f;
    pid_motor_right.err_sum = 0.0f;
    pid_motor_right.Kp = 2.7f;
    pid_motor_right.Ki = 0.2f;
    pid_motor_right.Kd = 0.0f;
    pid_motor_right.int_max = 60.0f;

    // ---- 转向 PID ----
    pid_steering.target_val = 0.0f;   // 目标：线偏差为 0（在线中央）
    pid_steering.actual_val = 0.0f;
    pid_steering.err = 0.0f;
    pid_steering.err_last = 0.0f;
    pid_steering.err_sum = 0.0f;
    pid_steering.Kp = 2.6f;
    pid_steering.Ki = 0.0f;           // 转向不用积分项
    pid_steering.Kd = 0.9f;
    pid_steering.int_max = 2.0f;
}


float PID_Realize(tPid *pid, float actual_val)
{
    float output;

    pid->actual_val = actual_val;
    pid->err = pid->target_val - pid->actual_val;

    // 累积误差（积分项）
    pid->err_sum += pid->err;

    // 积分限幅
    if (pid->err_sum > pid->int_max)  pid->err_sum = pid->int_max;
    if (pid->err_sum < -pid->int_max) pid->err_sum = -pid->int_max;

    // 位置式 PID 计算
    output = pid->Kp * pid->err
           + pid->Ki * pid->err_sum
           + pid->Kd * (pid->err - pid->err_last);

    // 保存本次误差
    pid->err_last = pid->err;

    // 输出限幅（PWM最大值3200）
    if (output > 3200.0f)  output = 3200.0f;
    if (output < -3200.0f) output = -3200.0f;

    return output;
}


tPid* PID_GetMotorLeft(void)
{
    return &pid_motor_left;
}

tPid* PID_GetMotorRight(void)
{
    return &pid_motor_right;
}

tPid* PID_GetSteering(void)
{
    return &pid_steering;
}
