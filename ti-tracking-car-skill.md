---
name: TI MSPM0G3507 循迹小车
description: 基于TI MSPM0G3507的8路灰度传感器循迹小车完整项目，包含电机驱动、PID控制、直角转弯状态机
type: reference
tags: [embedded, mspm0, ti, tracking-car, pid, motor]
---

# TI MSPM0G3507 循迹小车 Skill

## 项目概述

基于TI MSPM0G3507 LaunchPad的循迹小车项目，使用8路灰度传感器循迹，支持直角弯自动转弯、PID速度控制、串口调试。

## 硬件配置

### 主控
- **芯片**: MSPM0G3507 (TI MSPM0系列)
- **开发环境**: CCS Theia (Code Composer Studio)
- **时钟**: 32MHz

### 引脚分配

| 功能 | 引脚 | 说明 |
|------|------|------|
| 左轮PWM | PA12 (TIMG0 CCP0) | 电机驱动PWM |
| 右轮PWM | PA13 (TIMG0 CCP1) | 电机驱动PWM |
| 左轮方向AIN1 | PA8 | GPIO输出 |
| 左轮方向AIN2 | PA9 | GPIO输出 |
| 右轮方向BIN1 | PB0 | GPIO输出 |
| 右轮方向BIN2 | PB1 | GPIO输出 |
| 左编码器PHA | PA29 (TIMG8 CCP0) | QEI模式 |
| 左编码器PHB | PA30 (TIMG8 CCP1) | QEI模式 |
| 右编码器PHA | PA2 | GPIO中断 |
| 右编码器PHB | PA14 | GPIO中断 |
| 灰度传感器CH1 | PA15 | GPIO输入 |
| 灰度传感器CH2 | PA16 | GPIO输入 |
| 灰度传感器CH3 | PA17 | GPIO输入 |
| 灰度传感器CH4 | PA7 | GPIO输入 |
| 灰度传感器CH5 | PB2 | GPIO输入 |
| 灰度传感器CH6 | PB3 | GPIO输入 |
| 灰度传感器CH7 | PB4 | GPIO输入 |
| 灰度传感器CH8 | PB5 | GPIO输入 |
| UART TX | PA10 | 串口发送 |
| UART RX | PA11 | 串口接收 |
| LED | PA23 | 状态指示 |

### 传感器逻辑
- **高电平(1) = 白色**
- **低电平(0) = 黑线**

## 项目结构

```
TEXT/
├── empty.c                  # 主程序
├── Debug/
│   ├── ti_msp_dl_config.h   # SysConfig生成的配置头文件
│   └── ti_msp_dl_config.c   # SysConfig生成的配置源文件
├── motor/
│   ├── motor.h              # 电机驱动头文件
│   └── motor.c              # 电机驱动实现
├── gray_sensor/
│   ├── gray_sensor.h        # 灰度传感器头文件
│   └── gray_sensor.c        # 灰度传感器实现
├── encoder/
│   ├── encoder.h            # 编码器头文件
│   └── encoder.c            # 编码器实现
├── pid/
│   ├── pid.h                # PID控制器头文件
│   └── pid.c                # PID控制器实现
└── xunji/
    ├── xunji.h              # 循迹逻辑头文件
    └── xunji.c              # 循迹逻辑实现
```

## 核心代码

### 主程序 (empty.c)

```c
/*
 * MSPM0G3507 循迹小车完整程序
 *
 * 模块结构：
 *   motor/       — 电机驱动（TB6612）
 *   gray_sensor/ — 灰度传感器读取（8路GPIO）
 *   encoder/     — 编码器（硬件QEI + 软件计数）
 *   pid/         — PID 控制器
 *   xunji/       — 循迹逻辑（线位置 + 状态机）
 */

#include "ti_msp_dl_config.h"
#include "../motor/motor.h"
#include "../gray_sensor/gray_sensor.h"
#include "../encoder/encoder.h"
#include "../pid/pid.h"
#include "../xunji/xunji.h"
#include <string.h>

// 全局变量
static Xunji_Data xunji;
static uint8_t track_state = 0;
static uint32_t lost_time = 0;
static float base_speed = 300.0f;      // 直线速度
static float turn_speed = 450.0f;      // 转弯速度（直线的1.5倍）

static int16_t encoder_left = 0;
static int16_t encoder_right = 0;

static tPid *pid_motor_left;
static tPid *pid_motor_right;
static tPid *pid_steering;

static volatile uint8_t pid_flag = 0;
static volatile uint8_t debug_flag = 0;
static volatile uint32_t g_tick = 0;

// 串口接收
#define UART_RX_BUF_SIZE 64
static char uart_rx_buf[UART_RX_BUF_SIZE];
static volatile uint8_t uart_rx_idx = 0;
static volatile uint8_t uart_rx_complete = 0;

typedef enum {
    CMD_NONE = 0,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_ALL_WHITE
} UART_Cmd;

static UART_Cmd last_cmd = CMD_NONE;
static uint8_t is_turning = 0;

// 延时函数
void delay_ms(uint32_t ms)
{
    volatile uint32_t i, j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 3200; j++) {
            __asm("nop");
        }
    }
}

// SysTick 中断（每 1ms 一次）
void SysTick_Handler(void)
{
    g_tick++;
    if (g_tick % 10 == 0) {
        pid_flag = 1;
    }
    if (g_tick % 100 == 0) {
        debug_flag = 1;
    }
    if (track_state != XUNJI_STATE_NORMAL) {
        lost_time++;
    }
}

uint32_t GetTick(void)
{
    return g_tick;
}

// SysTick 初始化
static void SysTick_Init(void)
{
    SysTick->LOAD = (CPUCLK_FREQ / 1000) - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk
                   | SysTick_CTRL_TICKINT_Msk
                   | SysTick_CTRL_ENABLE_Msk;
}

// UART 发送
void UART_SendChar(char c)
{
    DL_UART_transmitDataBlocking(UART_0_INST, c);
}

void UART_SendString(const char *str)
{
    while (*str) {
        UART_SendChar(*str++);
    }
}

// UART 接收中断
void UART0_IRQHandler(void)
{
    if (DL_UART_getPendingInterrupt(UART_0_INST) == DL_UART_IIDX_RX) {
        char c = (char)DL_UART_receiveData(UART_0_INST);
        if (c == '\n' || c == '\r') {
            if (uart_rx_idx > 0) {
                uart_rx_buf[uart_rx_idx] = '\0';
                uart_rx_complete = 1;
            }
        } else if (uart_rx_idx < UART_RX_BUF_SIZE - 1) {
            uart_rx_buf[uart_rx_idx++] = c;
        }
    }
}

// 解析串口指令
UART_Cmd UART_ParseCommand(void)
{
    if (!uart_rx_complete) return CMD_NONE;

    UART_Cmd cmd = CMD_NONE;
    if (strstr(uart_rx_buf, "LEFT") || strstr(uart_rx_buf, "left")) {
        cmd = CMD_LEFT;
    } else if (strstr(uart_rx_buf, "RIGHT") || strstr(uart_rx_buf, "right")) {
        cmd = CMD_RIGHT;
    } else if (strstr(uart_rx_buf, "WHITE") || strstr(uart_rx_buf, "white")) {
        cmd = CMD_ALL_WHITE;
    }

    uart_rx_idx = 0;
    uart_rx_complete = 0;
    return cmd;
}

// 整数转字符串
void UART_SendNumber(int32_t num)
{
    char buf[12];
    int i = 0;
    int is_negative = 0;

    if (num < 0) {
        is_negative = 1;
        num = -num;
    }
    if (num == 0) {
        buf[i++] = '0';
    } else {
        while (num > 0) {
            buf[i++] = '0' + (num % 10);
            num /= 10;
        }
    }
    if (is_negative) {
        buf[i++] = '-';
    }
    for (int j = 0; j < i / 2; j++) {
        char temp = buf[j];
        buf[j] = buf[i - 1 - j];
        buf[i - 1 - j] = temp;
    }
    buf[i] = '\0';
    UART_SendString(buf);
}

// PID输出值
static int16_t output_left = 0;
static int16_t output_right = 0;

// 调试输出
void Debug_PrintStatus(void)
{
    uint8_t black_count = 0;
    for (int i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        if (xunji.channel_values[i] == GRAY_BLACK) {
            black_count++;
        }
    }

    UART_SendString("SEN:");
    for (int i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        UART_SendNumber(xunji.channel_values[i]);
    }
    UART_SendString(" |POS:");
    UART_SendNumber(xunji.line_position);
    UART_SendString(" |DEV:");
    UART_SendNumber(xunji.line_deviation);
    UART_SendString(" |TL:");
    UART_SendNumber((int32_t)pid_motor_left->target_val);
    UART_SendString(" TR:");
    UART_SendNumber((int32_t)pid_motor_right->target_val);
    UART_SendString(" OL:");
    UART_SendNumber(output_left);
    UART_SendString(" OR:");
    UART_SendNumber(output_right);
    UART_SendString(" |CMD:");
    switch (last_cmd) {
        case CMD_LEFT: UART_SendString("LEFT"); break;
        case CMD_RIGHT: UART_SendString("RIGHT"); break;
        case CMD_ALL_WHITE: UART_SendString("WHITE"); break;
        default: UART_SendString("NONE"); break;
    }
    UART_SendString(" |TURN:");
    UART_SendNumber(is_turning);
    UART_SendString(" |ST:");
    UART_SendNumber(track_state);
    UART_SendString("\r\n");
}

// 主函数
int main(void)
{
    // 1. 系统初始化
    SYSCFG_DL_init();
    SysTick_Init();

    // 2. 模块初始化
    Motor_Init();
    Encoder_Init();
    PID_Init();

    // 3. 获取PID实例
    pid_motor_left = PID_GetMotorLeft();
    pid_motor_right = PID_GetMotorRight();
    pid_steering = PID_GetSteering();

    // 4. 初始化循迹数据
    Xunji_Init(&xunji);

    // 5. 等待稳定
    delay_ms(500);

    // 6. 使能串口接收中断
    DL_UART_enableInterrupt(UART_0_INST, DL_UART_IIDX_RX);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);

    // 7. 串口启动信息
    UART_SendString("\r\n=== MSPM0G3507 循迹小车 ===\r\n");
    UART_SendString("Base Speed: ");
    UART_SendNumber((int32_t)base_speed);
    UART_SendString("\r\n");
    UART_SendString("Commands: LEFT, RIGHT, WHITE\r\n");
    UART_SendString("Format: SEN:传感器 |POS:位置 |DEV:偏差 |CMD:指令 |ST:状态\r\n\r\n");

    // 8. 点亮LED表示就绪
    DL_GPIO_clearPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);

    // ============================================================
    // 主循环
    // ============================================================
    while (1) {
        // ---- 10ms 周期：控制 ----
        if (pid_flag) {
            pid_flag = 0;

            // 读取编码器
            encoder_left = Encoder_Left_Read();
            encoder_right = Encoder_Right_Read();

            // 更新循迹数据
            Xunji_Update(&xunji);

            // 状态机逻辑
            if (is_turning) {
                // 正在转弯，检测到黑线就停止
                if (!xunji.all_white) {
                    is_turning = 0;
                    last_cmd = CMD_NONE;
                }
            } else {
                // 未在转弯，检查是否需要转弯
                if (xunji.all_white) {
                    // 全白，根据最后有效偏差判断转弯方向
                    if (xunji.last_deviation < 0) {
                        // 偏左，需要左转
                        last_cmd = CMD_LEFT;
                        is_turning = 1;
                    } else if (xunji.last_deviation > 0) {
                        // 偏右，需要右转
                        last_cmd = CMD_RIGHT;
                        is_turning = 1;
                    }
                } else {
                    // 有黑线，正常循迹
                    last_cmd = CMD_NONE;
                }
            }

            // 根据状态控制电机
            if (is_turning) {
                if (last_cmd == CMD_LEFT) {
                    // 左转：左轮反转，右轮正转（原地左转）
                    output_left = (int16_t)(-turn_speed);
                    output_right = (int16_t)(turn_speed);
                } else if (last_cmd == CMD_RIGHT) {
                    // 右转：左轮正转，右轮反转（原地右转）
                    output_left = (int16_t)(turn_speed);
                    output_right = (int16_t)(-turn_speed);
                }
            } else {
                // 正常循迹
                Xunji_StateMachine(&xunji, pid_steering,
                                  pid_motor_left, pid_motor_right,
                                  base_speed, &lost_time, &track_state);

                // 计算速度PID
                pid_motor_left->actual_val = (float)encoder_left;
                pid_motor_right->actual_val = (float)encoder_right;
                output_left = (int16_t)PID_Realize(pid_motor_left, pid_motor_left->actual_val);
                output_right = (int16_t)PID_Realize(pid_motor_right, pid_motor_right->actual_val);
            }

            // 输出到电机
            Motor_Left_SetSpeed(output_left);
            Motor_Right_SetSpeed(output_right);
        }

        // ---- 100ms 周期：调试输出 ----
        if (debug_flag) {
            debug_flag = 0;
            Debug_PrintStatus();

            // LED 状态指示
            if (track_state == XUNJI_STATE_STOP) {
                DL_GPIO_togglePins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
            } else if (xunji.all_white) {
                if (g_tick % 200 < 100) {
                    DL_GPIO_clearPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
                } else {
                    DL_GPIO_setPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
                }
            } else {
                DL_GPIO_clearPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
            }
        }
    }

    return 0;
}
```

### 电机驱动 (motor/motor.c)

```c
#include "motor.h"

void Motor_Init(void)
{
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, 0, DL_TIMER_CC_1_INDEX);
    DL_TimerG_startCounter(PWM_0_INST);
}

void Motor_Left_Forward(uint16_t speed)
{
    if (speed > MOTOR_PWM_MAX) speed = MOTOR_PWM_MAX;
    DL_GPIO_setPins(GPIO_AIN_PORT, GPIO_AIN_PA8_PIN);     // AIN1 = 1
    DL_GPIO_clearPins(GPIO_AIN_PORT, GPIO_AIN_PA9_PIN);   // AIN2 = 0
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, speed, DL_TIMER_CC_0_INDEX);
}

void Motor_Left_Reverse(uint16_t speed)
{
    if (speed > MOTOR_PWM_MAX) speed = MOTOR_PWM_MAX;
    DL_GPIO_clearPins(GPIO_AIN_PORT, GPIO_AIN_PA8_PIN);   // AIN1 = 0
    DL_GPIO_setPins(GPIO_AIN_PORT, GPIO_AIN_PA9_PIN);     // AIN2 = 1
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, speed, DL_TIMER_CC_0_INDEX);
}

void Motor_Left_Stop(void)
{
    DL_GPIO_clearPins(GPIO_AIN_PORT, GPIO_AIN_PA8_PIN);
    DL_GPIO_clearPins(GPIO_AIN_PORT, GPIO_AIN_PA9_PIN);
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, 0, DL_TIMER_CC_0_INDEX);
}

void Motor_Left_SetSpeed(int16_t speed)
{
    if (speed > 0) {
        Motor_Left_Forward((uint16_t)speed);
    } else if (speed < 0) {
        Motor_Left_Reverse((uint16_t)(-speed));
    } else {
        Motor_Left_Stop();
    }
}

void Motor_Right_Forward(uint16_t speed)
{
    if (speed > MOTOR_PWM_MAX) speed = MOTOR_PWM_MAX;
    DL_GPIO_setPins(GPIO_BIN_PORT, GPIO_BIN_PB0_PIN);     // BIN1 = 1
    DL_GPIO_clearPins(GPIO_BIN_PORT, GPIO_BIN_PB1_PIN);   // BIN2 = 0
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, speed, DL_TIMER_CC_1_INDEX);
}

void Motor_Right_Reverse(uint16_t speed)
{
    if (speed > MOTOR_PWM_MAX) speed = MOTOR_PWM_MAX;
    DL_GPIO_clearPins(GPIO_BIN_PORT, GPIO_BIN_PB0_PIN);   // BIN1 = 0
    DL_GPIO_setPins(GPIO_BIN_PORT, GPIO_BIN_PB1_PIN);     // BIN2 = 1
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, speed, DL_TIMER_CC_1_INDEX);
}

void Motor_Right_Stop(void)
{
    DL_GPIO_clearPins(GPIO_BIN_PORT, GPIO_BIN_PB0_PIN);
    DL_GPIO_clearPins(GPIO_BIN_PORT, GPIO_BIN_PB1_PIN);
    DL_TimerG_setCaptureCompareValue(PWM_0_INST, 0, DL_TIMER_CC_1_INDEX);
}

void Motor_Right_SetSpeed(int16_t speed)
{
    if (speed > 0) {
        Motor_Right_Forward((uint16_t)speed);
    } else if (speed < 0) {
        Motor_Right_Reverse((uint16_t)(-speed));
    } else {
        Motor_Right_Stop();
    }
}

void Motor_Both_Stop(void)
{
    Motor_Left_Stop();
    Motor_Right_Stop();
}

void Motor_Both_SetSpeed(int16_t left_speed, int16_t right_speed)
{
    Motor_Left_SetSpeed(left_speed);
    Motor_Right_SetSpeed(right_speed);
}
```

### 灰度传感器 (gray_sensor/gray_sensor.c)

```c
#include "gray_sensor.h"

// 通道对应的引脚定义表
typedef struct {
    GPIO_Regs *port;
    uint32_t   pin;
} Gray_PinConfig;

// 8 个通道的引脚配置（按通道顺序排列）
static const Gray_PinConfig gray_pins[GRAY_SENSOR_CHANNELS] = {
    { GPIOA, DL_GPIO_PIN_15 },  // 通道 1 = PA15
    { GPIOA, DL_GPIO_PIN_16 },  // 通道 2 = PA16
    { GPIOA, DL_GPIO_PIN_17 },  // 通道 3 = PA17
    { GPIOA, DL_GPIO_PIN_7 },   // 通道 4 = PA7
    { GPIOB, DL_GPIO_PIN_2 },   // 通道 5 = PB2
    { GPIOB, DL_GPIO_PIN_3 },   // 通道 6 = PB3
    { GPIOB, DL_GPIO_PIN_4 },   // 通道 7 = PB4
    { GPIOB, DL_GPIO_PIN_5 },   // 通道 8 = PB5
};

void GraySensor_Read(uint8_t *values)
{
    for (uint8_t i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        if (DL_GPIO_readPins(gray_pins[i].port, gray_pins[i].pin)) {
            values[i] = GRAY_WHITE;  // 高电平 = 白色
        } else {
            values[i] = GRAY_BLACK;  // 低电平 = 黑线
        }
    }
}

uint8_t GraySensor_ReadChannel(uint8_t channel)
{
    if (channel >= GRAY_SENSOR_CHANNELS) return GRAY_WHITE;
    if (DL_GPIO_readPins(gray_pins[channel].port, gray_pins[channel].pin)) {
        return GRAY_WHITE;
    } else {
        return GRAY_BLACK;
    }
}

uint8_t GraySensor_IsAllWhite(void)
{
    for (uint8_t i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        if (DL_GPIO_readPins(gray_pins[i].port, gray_pins[i].pin) == 0) {
            return 0;  // 有黑线
        }
    }
    return 1;  // 全白
}
```

### PID控制器 (pid/pid.c)

```c
#include "pid.h"

static tPid pid_motor_left;
static tPid pid_motor_right;
static tPid pid_steering;

void PID_Init(void)
{
    // 左轮速度PID
    pid_motor_left.target_val = 0.0f;
    pid_motor_left.actual_val = 0.0f;
    pid_motor_left.err = 0.0f;
    pid_motor_left.err_last = 0.0f;
    pid_motor_left.err_sum = 0.0f;
    pid_motor_left.Kp = 2.7f;
    pid_motor_left.Ki = 0.2f;
    pid_motor_left.Kd = 0.0f;
    pid_motor_left.int_max = 60.0f;

    // 右轮速度PID
    pid_motor_right.target_val = 0.0f;
    pid_motor_right.actual_val = 0.0f;
    pid_motor_right.err = 0.0f;
    pid_motor_right.err_last = 0.0f;
    pid_motor_right.err_sum = 0.0f;
    pid_motor_right.Kp = 2.7f;
    pid_motor_right.Ki = 0.2f;
    pid_motor_right.Kd = 0.0f;
    pid_motor_right.int_max = 60.0f;

    // 转向PID
    pid_steering.target_val = 0.0f;
    pid_steering.actual_val = 0.0f;
    pid_steering.err = 0.0f;
    pid_steering.err_last = 0.0f;
    pid_steering.err_sum = 0.0f;
    pid_steering.Kp = 2.6f;
    pid_steering.Ki = 0.0f;
    pid_steering.Kd = 0.9f;
    pid_steering.int_max = 2.0f;
}

float PID_Realize(tPid *pid, float actual_val)
{
    float output;
    pid->actual_val = actual_val;
    pid->err = pid->target_val - pid->actual_val;
    pid->err_sum += pid->err;

    // 积分限幅
    if (pid->err_sum > pid->int_max)  pid->err_sum = pid->int_max;
    if (pid->err_sum < -pid->int_max) pid->err_sum = -pid->int_max;

    // 位置式PID
    output = pid->Kp * pid->err
           + pid->Ki * pid->err_sum
           + pid->Kd * (pid->err - pid->err_last);

    pid->err_last = pid->err;

    // 输出限幅（PWM最大值3200）
    if (output > 3200.0f)  output = 3200.0f;
    if (output < -3200.0f) output = -3200.0f;

    return output;
}

tPid* PID_GetMotorLeft(void)  { return &pid_motor_left; }
tPid* PID_GetMotorRight(void) { return &pid_motor_right; }
tPid* PID_GetSteering(void)   { return &pid_steering; }
```

### 循迹逻辑 (xunji/xunji.c)

```c
#include "xunji.h"
#include "../motor/motor.h"
#include <stdlib.h>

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
    GraySensor_Read(data->channel_values);

    uint8_t black_count = 0;
    uint8_t left_found = 0;
    uint8_t left_edge = 0;
    uint8_t right_edge = 7;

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
        data->line_status = 1;
        data->line_position = (left_edge + right_edge) * 100 / (2 * (GRAY_SENSOR_CHANNELS - 1));
        data->line_deviation = (int8_t)data->line_position - 50;
        data->last_deviation = data->line_deviation;
    } else {
        data->line_status = 0;
        data->line_position = 50;
        data->line_deviation = 0;
        // 不更新 last_deviation，保持最后的值
    }

    data->all_white = GraySensor_IsAllWhite();
}

void Xunji_GuoDu(Xunji_Data *data, tPid *pid_steering,
                 tPid *pid_left, tPid *pid_right, float base_speed)
{
    int8_t deviation = data->line_deviation;
    float steering_adjust = PID_Realize(pid_steering, (float)deviation);

    float speed_factor = 1.0f;
    if (abs(deviation) > 30) {
        speed_factor = 0.6f;
    } else if (abs(deviation) > 15) {
        speed_factor = 0.8f;
    }

    float actual_speed = base_speed * speed_factor;
    float max_steering = base_speed * 0.5f;
    if (steering_adjust > max_steering)  steering_adjust = max_steering;
    if (steering_adjust < -max_steering) steering_adjust = -max_steering;

    pid_left->target_val  = actual_speed - steering_adjust;
    pid_right->target_val = actual_speed + steering_adjust;

    if (pid_left->target_val < 0)  pid_left->target_val = 0;
    if (pid_right->target_val < 0) pid_right->target_val = 0;
    if (pid_left->target_val > 3200)  pid_left->target_val = 3200;
    if (pid_right->target_val > 3200) pid_right->target_val = 3200;
}

void Xunji_StateMachine(Xunji_Data *data, tPid *pid_steering,
                        tPid *pid_left, tPid *pid_right,
                        float base_speed, uint32_t *lost_time,
                        uint8_t *state)
{
    if (data->all_white) {
        switch (*state) {
            case XUNJI_STATE_NORMAL:
                *state = XUNJI_STATE_CHECKING;
                *lost_time = 0;
                break;

            case XUNJI_STATE_CHECKING:
                if (*lost_time > 0) {
                    if (data->last_deviation > 10) {
                        *state = XUNJI_STATE_RIGHT_TURN;
                    } else if (data->last_deviation < -10) {
                        *state = XUNJI_STATE_LEFT_TURN;
                    } else {
                        *state = XUNJI_STATE_RIGHT_TURN;
                    }
                    *lost_time = 0;
                } else {
                    Xunji_GuoDu(data, pid_steering, pid_left, pid_right, base_speed);
                }
                break;

            case XUNJI_STATE_LEFT_TURN:
                pid_left->target_val  = -4.0f;
                pid_right->target_val = 4.0f;
                if (*lost_time > 5000) {
                    *state = XUNJI_STATE_STOP;
                    pid_left->target_val = 0;
                    pid_right->target_val = 0;
                }
                break;

            case XUNJI_STATE_RIGHT_TURN:
                pid_left->target_val  = 4.0f;
                pid_right->target_val = -4.0f;
                if (*lost_time > 5000) {
                    *state = XUNJI_STATE_STOP;
                    pid_left->target_val = 0;
                    pid_right->target_val = 0;
                }
                break;

            case XUNJI_STATE_STOP:
                pid_left->target_val = 0;
                pid_right->target_val = 0;
                break;
        }
    } else {
        if (data->line_status) {
            *state = XUNJI_STATE_NORMAL;
            Xunji_GuoDu(data, pid_steering, pid_left, pid_right, base_speed);
        }
    }
}
```

## 核心逻辑说明

### 直角转弯状态机

```
正常循迹 → 全白 → 根据last_deviation判断方向 → 原地转弯
                                                    ↓
                                          检测到黑线 → 停止转弯，恢复循迹
```

**关键设计**：
1. `last_deviation` 保存丢线前最后一次有效偏差，用于判断转弯方向
2. 转弯时使用 `turn_speed`（比直线速度快1.5倍），确保快速通过直角弯
3. 转弯过程中持续检测传感器，检测到黑线立即停止转弯

### PID控制

- **速度环**：Kp=2.7, Ki=0.2, Kd=0（控制电机转速稳定）
- **转向环**：Kp=2.6, Ki=0, Kd=0.9（控制循迹方向）
- **控制周期**：10ms
- **PWM范围**：0-3200

### 弯道减速

| 偏差范围 | 速度系数 | 说明 |
|----------|----------|------|
| <=15 | 100% | 直线 |
| 15-30 | 80% | 中等弯道 |
| >30 | 60% | 急弯 |

## 参数调优指南

### 速度参数 (empty.c)
```c
static float base_speed = 300.0f;   // 直线速度，范围0-3200
static float turn_speed = 450.0f;   // 转弯速度，建议1.5-2倍base_speed
```

### PID参数 (pid/pid.c)
```c
// 速度环
pid_motor_left.Kp = 2.7f;   // 增大→响应更快，过大→震荡
pid_motor_left.Ki = 0.2f;   // 增大→消除稳态误差，过大→超调
pid_motor_left.Kd = 0.0f;   // 速度环一般不用D项

// 转向环
pid_steering.Kp = 2.6f;     // 增大→转向更积极
pid_steering.Kd = 0.9f;     // 增大→减少超调，抑制震荡
```

## 串口调试

### 连接参数
- 波特率：115200
- 数据位：8
- 停止位：1
- 校验：无

### 输出格式
```
SEN:11100111 |POS:50 |DEV:0 |TL:300 TR:300 |OL:300 OR:300 |CMD:NONE |TURN:0 |ST:0
```

| 字段 | 说明 |
|------|------|
| SEN | 8路传感器值（1=白 0=黑） |
| POS | 线位置（0-100，50=中间） |
| DEV | 偏差（-50~+50） |
| TL/TR | 左/右轮PID目标值 |
| OL/OR | 左/右轮PID输出 |
| CMD | 当前指令（NONE/LEFT/RIGHT） |
| TURN | 是否在转弯（0/1） |
| ST | 状态机状态 |

### 串口指令
- `LEFT\n`：强制左转
- `RIGHT\n`：强制右转
- `WHITE\n`：全白测试

## 常见问题

### Q: 转弯时突然停止
**A**: 检查转弯速度是否足够大，`turn_speed` 建议为 `base_speed` 的 1.5-2 倍。

### Q: 传感器读数反了
**A**: 检查 `gray_sensor.h` 中的定义：
```c
#define GRAY_BLACK  0   // 低电平 = 黑线
#define GRAY_WHITE  1   // 高电平 = 白色
```

### Q: 电机不转
**A**: 检查：
1. TB6612电源（VM=7-12V，VCC=3.3V/5V）
2. PWM信号线是否正确连接
3. 方向控制引脚是否正确

### Q: PID输出太小
**A**: 检查PID输出限幅是否设置正确（应为3200）：
```c
if (output > 3200.0f)  output = 3200.0f;
```

## SysConfig配置要点

使用TI SysConfig工具配置以下外设：

1. **TIMG0**：PWM模式，周期3200，CCP0(PA12)和CCP1(PA13)
2. **TIMG8**：QEI模式，用于左轮编码器
3. **UART0**：115200波特率，PA10(TX)/PA11(RX)
4. **GPIO**：
   - 输出：PA8, PA9, PB0, PB1（电机方向）
   - 输出：PA23（LED）
   - 输入：PA15-PA17, PA7, PB2-PB5（灰度传感器）
   - 输入：PA2, PA14（右轮编码器）

## 从STM32移植注意事项

1. GPIO操作：使用DriverLib的 `DL_GPIO_setPins/clearPins/readPins`
2. 定时器：使用 `DL_TimerG` 系列函数
3. UART：使用 `DL_UART` 系列函数
4. 中断：使用标准CMSIS的 `NVIC_EnableIRQ`
5. SysTick：使用标准CMSIS寄存器操作
