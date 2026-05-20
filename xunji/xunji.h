#ifndef __XUNJI_H
#define __XUNJI_H

#include "ti_msp_dl_config.h"
#include "../gray_sensor/gray_sensor.h"
#include "../pid/pid.h"

// 循迹状态定义
#define XUNJI_STATE_NORMAL      0   // 正常循迹
#define XUNJI_STATE_CHECKING    1   // 检查是否丢线
#define XUNJI_STATE_LEFT_TURN   2   // 左转找回线
#define XUNJI_STATE_RIGHT_TURN  3   // 右转找回线
#define XUNJI_STATE_STOP        4   // 停止

// 循迹数据结构
typedef struct {
    uint8_t  channel_values[GRAY_SENSOR_CHANNELS];  // 8 个通道的值
    uint8_t  line_status;       // 1=检测到线，0=没检测到
    uint8_t  all_white;         // 1=全白（丢线）
    uint8_t  line_position;     // 线位置 0~100，50=中间
    int8_t   line_deviation;    // 线偏差 -50~+50，0=中间
    int8_t   last_deviation;    // 最后一次有效偏差（丢线前）
} Xunji_Data;

// 初始化循迹数据
void Xunji_Init(Xunji_Data *data);

// 更新传感器数据并计算线位置
void Xunji_Update(Xunji_Data *data);

// 正常循迹控制（PID 转向 + 弯道减速）
void Xunji_GuoDu(Xunji_Data *data, tPid *pid_steering,
                 tPid *pid_left, tPid *pid_right, float base_speed);

// 循迹状态机
void Xunji_StateMachine(Xunji_Data *data, tPid *pid_steering,
                        tPid *pid_left, tPid *pid_right,
                        float base_speed, uint32_t *lost_time,
                        uint8_t *state);

#endif /* __XUNJI_H */
