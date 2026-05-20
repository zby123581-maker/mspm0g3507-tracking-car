#ifndef __ENCODER_H
#define __ENCODER_H

#include "ti_msp_dl_config.h"

// 编码器参数
#define ENCODER_PPR         13      // 电机轴每转脉冲数
#define ENCODER_GEAR_RATIO  28      // 减速比
#define ENCODER_PPR_OUTPUT  (ENCODER_PPR * ENCODER_GEAR_RATIO)  // 输出轴 = 364

// 初始化编码器（硬件 QEI + 软件计数中断）
void Encoder_Init(void);

// 读取左编码器计数值（硬件 QEI，TIMG8）
// 返回值：上次读取后的脉冲数（有符号，正=正转，负=反转）
int16_t Encoder_Left_Read(void);

// 读取右编码器计数值（软件计数，GPIO 中断）
// 返回值：上次读取后的脉冲数（有符号，正=正转，负=反转）
int16_t Encoder_Right_Read(void);

// 重置计数器
void Encoder_Left_Reset(void);
void Encoder_Right_Reset(void);

// 获取右编码器累计计数值（调试用）
int32_t Encoder_Right_GetCount(void);

#endif /* __ENCODER_H */
