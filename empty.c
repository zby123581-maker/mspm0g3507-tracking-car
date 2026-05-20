/*
 * MSPM0G3507 循迹小车完整程序
 *
 * 模块结构：
 *   motor/       — 电机驱动（TB6612）
 *   gray_sensor/ — 灰度传感器读取（8路GPIO）
 *   encoder/     — 编码器（硬件QEI + 软件计数）
 *   pid/         — PID 控制器
 *   xunji/       — 循迹逻辑（线位置 + 状态机）
 *
 * 功能：
 *   1. 8路灰度传感器循迹
 *   2. 双环PID控制（速度环 + 转向环）
 *   3. 弯道自动减速
 *   4. 直角弯自动转弯（检测到全白后持续转弯直到找到线）
 *   5. 调试串口输出
 */

#include "ti_msp_dl_config.h"
#include "../motor/motor.h"
#include "../gray_sensor/gray_sensor.h"
#include "../encoder/encoder.h"
#include "../pid/pid.h"
#include "../xunji/xunji.h"


// ============================================================
// 全局变量
// ============================================================

static Xunji_Data xunji;              // 循迹数据
static uint8_t track_state = 0;       // 循迹状态机状态
static uint32_t lost_time = 0;        // 丢线计时
static float base_speed = 200.0f;      // 直线速度
static float turn_speed = 350.0f;      // 转弯速度（直线的1.5倍）

// 编码器速度
static int16_t encoder_left = 0;
static int16_t encoder_right = 0;

// PID 实例指针
static tPid *pid_motor_left;
static tPid *pid_motor_right;
static tPid *pid_steering;

// 定时器标志
static volatile uint8_t pid_flag = 0;       // PID计算标志（10ms周期）
static volatile uint8_t debug_flag = 0;     // 调试输出标志（100ms周期）

// 系统tick
static volatile uint32_t g_tick = 0;

// ============================================================
// 串口接收和状态机
// ============================================================

// 串口指令状态机
typedef enum {
    CMD_NONE = 0,       // 无指令
    CMD_LEFT,           // 左转指令
    CMD_RIGHT           // 右转指令
} UART_Cmd;

static UART_Cmd last_cmd = CMD_NONE;           // 最后收到的指令
static uint8_t is_turning = 0;                 // 是否正在转弯


// ============================================================
// 延时函数
// ============================================================

void delay_ms(uint32_t ms)
{
    volatile uint32_t i, j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 3200; j++) {
            __asm("nop");
        }
    }
}


// ============================================================
// SysTick 中断（每 1ms 一次）
// ============================================================

void SysTick_Handler(void)
{
    g_tick++;

    // 10ms 周期：PID计算
    if (g_tick % 10 == 0) {
        pid_flag = 1;
    }

    // 100ms 周期：调试输出
    if (g_tick % 100 == 0) {
        debug_flag = 1;
    }

    // 丢线计时
    if (track_state != XUNJI_STATE_NORMAL) {
        lost_time++;
    }
}

uint32_t GetTick(void)
{
    return g_tick;
}


// ============================================================
// SysTick 初始化（1ms 中断）
// ============================================================

static void SysTick_Init(void)
{
    // 32MHz / 1000 = 32000 次/ms
    SysTick->LOAD = (CPUCLK_FREQ / 1000) - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk
                   | SysTick_CTRL_TICKINT_Msk
                   | SysTick_CTRL_ENABLE_Msk;
}


// ============================================================
// UART 发送函数
// ============================================================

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

// 简单的整数转字符串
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

    // 反转
    for (int j = 0; j < i / 2; j++) {
        char temp = buf[j];
        buf[j] = buf[i - 1 - j];
        buf[i - 1 - j] = temp;
    }

    buf[i] = '\0';
    UART_SendString(buf);
}


// PID输出值（用于调试）
static int16_t output_left = 0;
static int16_t output_right = 0;

// ============================================================
// 调试数据输出
// ============================================================

void Debug_PrintStatus(void)
{
    // 输出传感器值（8位，1=白，0=黑）
    UART_SendString("SEN:");
    for (int i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        UART_SendNumber(xunji.channel_values[i]);
    }

    // 输出位置信息
    UART_SendString(" |POS:");
    UART_SendNumber(xunji.line_position);
    UART_SendString(" |DEV:");
    UART_SendNumber(xunji.line_deviation);

    // 输出PID目标值和输出
    UART_SendString(" |TL:");
    UART_SendNumber((int32_t)pid_motor_left->target_val);
    UART_SendString(" TR:");
    UART_SendNumber((int32_t)pid_motor_right->target_val);
    UART_SendString(" OL:");
    UART_SendNumber(output_left);
    UART_SendString(" OR:");
    UART_SendNumber(output_right);

    // 输出指令状态
    UART_SendString(" |CMD:");
    switch (last_cmd) {
        case CMD_LEFT: UART_SendString("LEFT"); break;
        case CMD_RIGHT: UART_SendString("RIGHT"); break;
        default: UART_SendString("NONE"); break;
    }

    // 输出转弯状态
    UART_SendString(" |TURN:");
    UART_SendNumber(is_turning);

    // 输出状态
    UART_SendString(" |ST:");
    UART_SendNumber(track_state);

    UART_SendString("\r\n");
}


// ============================================================
// 主函数
// ============================================================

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

    // 6. 串口启动信息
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
                // 停止状态：LED闪烁
                DL_GPIO_togglePins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
            } else if (xunji.all_white) {
                // 丢线：LED快闪
                if (g_tick % 200 < 100) {
                    DL_GPIO_clearPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
                } else {
                    DL_GPIO_setPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
                }
            } else {
                // 正常：LED常亮
                DL_GPIO_clearPins(GPIO_LED_PORT, GPIO_LED_PA23_PIN);
            }
        }
    }

    return 0;
}
