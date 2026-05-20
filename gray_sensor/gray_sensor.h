#ifndef __GRAY_SENSOR_H
#define __GRAY_SENSOR_H

#include "ti_msp_dl_config.h"

// 灰度传感器通道数
#define GRAY_SENSOR_CHANNELS  8

// 传感器值定义（1=白色，0=黑色）
#define GRAY_BLACK  0   // 低电平 = 黑线
#define GRAY_WHITE  1   // 高电平 = 白色

// 读取 8 个通道的值，存到数组里（0=黑，1=白）
void GraySensor_Read(uint8_t *values);

// 读取并返回全白标志（1=全白，0=有黑线）
uint8_t GraySensor_IsAllWhite(void);

// 读取单个通道
uint8_t GraySensor_ReadChannel(uint8_t channel);

#endif /* __GRAY_SENSOR_H */
