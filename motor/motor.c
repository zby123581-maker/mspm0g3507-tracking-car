#include "motor.h"


void Motor_Init(void)
{
    // 先设比较值为 0，再启动计数器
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
    DL_GPIO_clearPins(GPIO_AIN_PORT, GPIO_AIN_PA8_PIN);   // AIN1 = 0
    DL_GPIO_clearPins(GPIO_AIN_PORT, GPIO_AIN_PA9_PIN);   // AIN2 = 0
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

// ============================================================
// 右轮控制
// ============================================================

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
    DL_GPIO_clearPins(GPIO_BIN_PORT, GPIO_BIN_PB0_PIN);   // BIN1 = 0
    DL_GPIO_clearPins(GPIO_BIN_PORT, GPIO_BIN_PB1_PIN);   // BIN2 = 0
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

// ============================================================
// 双轮控制
// ============================================================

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
