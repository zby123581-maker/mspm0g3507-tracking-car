#include "gray_sensor.h"

// ============================================================
// 灰度传感器模块（只读，不管逻辑）
// PA15~PA17 = 通道 1~3（GPIOA），PA7 = 通道 4
// PB2~PB5 = 通道 5~8（GPIOB）
//
// 注意：PA4/PA5/PA6 没有在 LaunchPad 上引出，改用 PA15~PA17
//
// 高电平 = 白色（1），低电平 = 黑色（0）
// ============================================================

// 通道对应的引脚定义表
typedef struct {
    GPIO_Regs *port;
    uint32_t   pin;
} Gray_PinConfig;

// 8 个通道的引脚配置（按通道顺序排列）
static const Gray_PinConfig gray_pins[GRAY_SENSOR_CHANNELS] = {
    { GPIOA, DL_GPIO_PIN_15 },  // 通道 1 = PA15（原PA4，LaunchPad未引出）
    { GPIOA, DL_GPIO_PIN_16 },  // 通道 2 = PA16（原PA5，LaunchPad未引出）
    { GPIOA, DL_GPIO_PIN_17 },  // 通道 3 = PA17（原PA6，LaunchPad未引出）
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
        return GRAY_WHITE;  // 高电平 = 白色
    } else {
        return GRAY_BLACK;  // 低电平 = 黑线
    }
}


uint8_t GraySensor_IsAllWhite(void)
{
    for (uint8_t i = 0; i < GRAY_SENSOR_CHANNELS; i++) {
        if (DL_GPIO_readPins(gray_pins[i].port, gray_pins[i].pin) == 0) {
            return 0;  // 有黑线（低电平），不是全白
        }
    }
    return 1;  // 全白（全高电平）
}
