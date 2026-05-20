#include "encoder.h"

// ============================================================
// 编码器模块
// 左编码器：PA29(PHA) + PA30(PHB)，硬件 QEI，TIMG8
// 右编码器：PA2(A相) + PA14(B相)，GPIO 中断软件计数
// ============================================================

// ---- 右编码器软件计数变量 ----
static volatile int32_t g_encoder_right_count = 0;   // 累计计数
static volatile int16_t g_encoder_right_delta = 0;   // 本次采样周期内的脉冲数


void Encoder_Init(void)
{
    // 左编码器：TIMG8 QEI 已在 SysConfig 中配置好
    // 只需要启动计数器
    DL_TimerG_startCounter(bianma_INST);

    // 右编码器：配置 PA2 双边沿中断（A相）
    // PA2 在 SysConfig 中已配置为输入
    // 这里手动使能中断
    DL_GPIO_enableInterrupt(GPIOA, DL_GPIO_PIN_2);

    // 右编码器 B 相 = PA14（原来是 PA3，因 LaunchPad 未引出改为 PA14）

    // 使能 GPIOA 中断（在 NVIC 中）
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    NVIC_SetPriority(GPIOA_INT_IRQn, 1);  // 较高优先级
}


// ============================================================
// 左编码器（硬件 QEI）
// ============================================================

int16_t Encoder_Left_Read(void)
{
    // 读取 TIMG8 当前计数值
    int16_t count = (int16_t)DL_TimerG_getTimerCount(bianma_INST);

    // 重置计数器，为下次采样做准备
    DL_TimerG_setTimerCount(bianma_INST, 0);

    // QEI 模式下，正转计数增加，反转计数减少
    // 直接返回脉冲数（有符号）
    return count;
}

void Encoder_Left_Reset(void)
{
    DL_TimerG_setTimerCount(bianma_INST, 0);
}


// ============================================================
// 右编码器（软件计数）
// ============================================================

int16_t Encoder_Right_Read(void)
{
    int16_t delta = g_encoder_right_delta;
    g_encoder_right_delta = 0;  // 读取后清零
    return delta;
}

void Encoder_Right_Reset(void)
{
    g_encoder_right_count = 0;
    g_encoder_right_delta = 0;
}

int32_t Encoder_Right_GetCount(void)
{
    return g_encoder_right_count;
}


// ============================================================
// 右编码器 GPIO 中断服务函数
// PA2 双边沿触发，根据 PA2 和 PA14 判断方向
// ============================================================

void GROUP1_IRQHandler(void)
{
    // 读取中断状态
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIOA, DL_GPIO_PIN_2);

    if (status & DL_GPIO_PIN_2) {
        // 读取 A 相（PA2）和 B 相（PA14）电平
        uint8_t a = DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_2) ? 1 : 0;
        uint8_t b = DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_14) ? 1 : 0;

        // 根据 A、B 相位关系判断方向
        if (a ^ b) {
            // A != B，正转
            g_encoder_right_count++;
            g_encoder_right_delta++;
        } else {
            // A == B，反转
            g_encoder_right_count--;
            g_encoder_right_delta--;
        }

        // 清除中断标志（MSPM0 必须手动清除！）
        DL_GPIO_clearInterruptStatus(GPIOA, DL_GPIO_PIN_2);
    }
}
