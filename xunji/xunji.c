#include "xunji.h"
#include "../motor/motor.h"
#include <stdlib.h>

// ============================================================
// 循迹模块
// 线位置计算 + 偏差计算 + 循迹状态机 + 转向控制
// ============================================================


void Xunji_Init(Xunji_Data *data)
{
    for (uint8_t i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        data->channel_values[i] = GRAY_WHITE;
    }
    data->line_status = 0;
    data->all_white = 1;
    data->line_position = 50;
    data->line_deviation = 0;
    data->last_deviation = 0;
}


void Xunji_Update(Xunji_Data *data)
{
    // 读取 8 个通道
    GraySensor_Read(data->channel_values);

    uint8_t black_count = 0;
    uint8_t left_found = 0;
    uint8_t left_edge = 0;
    uint8_t right_edge = 7;

    // 统计黑线数量和边缘位置
    for (uint8_t i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        if (data->channel_values[i] == GRAY_BLACK) {
            black_count++;
            if (!left_found) {
                left_edge = i;
                left_found = 1;
            }
            right_edge = i;
        }
    }

    if (black_count > 0) {
        // 检测到线
        data->line_status = 1;
        // 计算线位置 (0~100)，50 = 中间
        data->line_position = (left_edge + right_edge) * 100 / (2 * (GRAY_SENSOR_CHANNELS - 1));
        // 计算偏差 (-50 ~ +50)
        data->line_deviation = (int8_t)data->line_position - 50;
        // 更新最后有效偏差
        data->last_deviation = data->line_deviation;
    } else {
        // 没检测到线
        data->line_status = 0;
        data->line_position = 50;
        data->line_deviation = 0;  // 全白时偏差为0
        // 不更新 last_deviation，保持最后的值
    }

    // 全白检测
    data->all_white = GraySensor_IsAllWhite();
}


// 正常循迹控制
void Xunji_GuoDu(Xunji_Data *data, tPid *pid_steering,
                 tPid *pid_left, tPid *pid_right, float base_speed)
{
    int8_t deviation = data->line_deviation;

    // PID 计算转向调整值
    float steering_adjust = PID_Realize(pid_steering, (float)deviation);

    // 根据偏差大小调整速度（弯道减速）
    float speed_factor = 1.0f;
    if (abs(deviation) > 30) {
        speed_factor = 0.6f;   // 大偏差（直角弯），降到 60%
    } else if (abs(deviation) > 15) {
        speed_factor = 0.8f;   // 中等偏差，降到 80%
    }

    float actual_speed = base_speed * speed_factor;

    // 转向限幅（基础速度的50%）
    float max_steering = base_speed * 0.5f;
    if (steering_adjust > max_steering)  steering_adjust = max_steering;
    if (steering_adjust < -max_steering) steering_adjust = -max_steering;

    // 计算左右轮目标速度
    pid_left->target_val  = actual_speed - steering_adjust;
    pid_right->target_val = actual_speed + steering_adjust;

    // 速度限幅（PWM最大值3200）
    if (pid_left->target_val < 0)  pid_left->target_val = 0;
    if (pid_right->target_val < 0) pid_right->target_val = 0;
    if (pid_left->target_val > 3200)  pid_left->target_val = 3200;
    if (pid_right->target_val > 3200) pid_right->target_val = 3200;
}


// 循迹状态机
void Xunji_StateMachine(Xunji_Data *data, tPid *pid_steering,
                        tPid *pid_left, tPid *pid_right,
                        float base_speed, uint32_t *lost_time,
                        uint8_t *state)
{
    if (data->all_white) {
        // ---- 全白状态 ----
        switch (*state) {
            case XUNJI_STATE_NORMAL:
                // 从正常进入检查状态
                *state = XUNJI_STATE_CHECKING;
                *lost_time = 0;  // TODO: 需要用实际的 tick 替代
                break;

            case XUNJI_STATE_CHECKING:
                // 检查是否确认丢线
                if (*lost_time > 0) {
                    // 确认丢线，根据最后偏差判断转向
                    if (data->last_deviation > 10) {
                        *state = XUNJI_STATE_RIGHT_TURN;
                    } else if (data->last_deviation < -10) {
                        *state = XUNJI_STATE_LEFT_TURN;
                    } else {
                        *state = XUNJI_STATE_RIGHT_TURN;  // 默认右转
                    }
                    *lost_time = 0;
                } else {
                    // 检查中，继续正常循迹
                    Xunji_GuoDu(data, pid_steering, pid_left, pid_right, base_speed);
                }
                break;

            case XUNJI_STATE_LEFT_TURN:
                // 原地左转：左轮反转，右轮正转
                pid_left->target_val  = -4.0f;
                pid_right->target_val = 4.0f;
                // 超时 5 秒停止
                if (*lost_time > 5000) {
                    *state = XUNJI_STATE_STOP;
                    pid_left->target_val = 0;
                    pid_right->target_val = 0;
                }
                break;

            case XUNJI_STATE_RIGHT_TURN:
                // 原地右转：左轮正转，右轮反转
                pid_left->target_val  = 4.0f;
                pid_right->target_val = -4.0f;
                // 超时 5 秒停止
                if (*lost_time > 5000) {
                    *state = XUNJI_STATE_STOP;
                    pid_left->target_val = 0;
                    pid_right->target_val = 0;
                }
                break;

            case XUNJI_STATE_STOP:
                // 停止状态，不动
                pid_left->target_val = 0;
                pid_right->target_val = 0;
                break;
        }
    } else {
        // ---- 非全白状态 ----
        if (data->line_status) {
            // 检测到线，恢复正常
            *state = XUNJI_STATE_NORMAL;
            Xunji_GuoDu(data, pid_steering, pid_left, pid_right, base_speed);
        }
        // 没检测到线但非全白，保持当前状态
    }
}
