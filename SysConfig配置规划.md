# MSPM0G3507 循迹小车 SysConfig 配置规划

## 项目概述

基于 MSPM0G3507 的循迹小车，从 STM32F103 项目移植。
- 电机驱动：TB6612
- 灰度传感器：GW Gray 8通道（GPIO 数字模式）
- 编码器：MG513X 霍尔编码器（13PPR，1:28减速比）
- 控制方式：双环 PID 差速驱动

## 已配置（当前工程）

### 电机 PWM（TIMG0 双通道）

| 外设 | 引脚 | 功能 | 代码中的宏 | 状态 |
|------|------|------|-----------|------|
| TIMG0 CCP0 | PA12 | PWMA（左轮速度） | `PWM_0_INST` + `DL_TIMER_CC_0_INDEX` | ✅ 已配 |
| TIMG0 CCP1 | PA13 | PWMB（右轮速度） | `PWM_0_INST` + `DL_TIMER_CC_1_INDEX` | ✅ 已配 |

### 左轮方向控制（GPIO_AIN）

| 外设 | 引脚 | 功能 | 代码中的宏 | 状态 |
|------|------|------|-----------|------|
| GPIO 输出 | PA8 | AIN1（左轮方向1） | `GPIO_AIN_PIN_0_PIN` | ⏳ 需要重新配置 |
| GPIO 输出 | PA9 | AIN2（左轮方向2） | `GPIO_AIN_PIN_2_PIN` | ⏳ 需要重新配置 |

**注意：** PA0/PA1 已分配给 I2C OLED 屏幕，左轮方向改为 PA8/PA9。需要在 SysConfig 中修改引脚。

### 右轮方向控制（GPIO_BIN）

| 外设 | 引脚 | 功能 | 代码中的宏 | 状态 |
|------|------|------|-----------|------|
| GPIO 输出 | PB0 | BIN1（右轮方向1） | `GPIO_BIN_PIN_1_PIN` | ✅ 已配 |
| GPIO 输出 | PB1 | BIN2（右轮方向2） | `GPIO_BIN_PIN_3_PIN` | ✅ 已配 |

### 代码中控制左右轮的区别

| | 左轮 | 右轮 |
|---|---|---|
| PWM 通道 | `DL_TIMER_CC_0_INDEX` | `DL_TIMER_CC_1_INDEX` |
| 方向引脚端口 | `GPIO_AIN_PORT`（GPIOA） | `GPIO_BIN_PORT`（GPIOB） |
| 方向引脚1 | `GPIO_AIN_PIN_0_PIN`（PA8） | `GPIO_BIN_PIN_1_PIN`（PB0） |
| 方向引脚2 | `GPIO_AIN_PIN_2_PIN`（PA9） | `GPIO_BIN_PIN_3_PIN`（PB1） |

**注意：** SysConfig 生成的引脚名称和实际引脚号不完全对应，比如 `PIN_2_PIN` 实际是 PA9，`PIN_3_PIN` 实际是 PB1。这是 SysConfig 按添加顺序命名的，不是引脚号。

**PA0/PA1 说明：** 已分配给 I2C OLED 屏幕（用户有独立库），不在 SysConfig 中配置。

---

## 需要新增的外设（详细步骤）

---

### 第1步：左编码器 — TIMG8 QEI 模式（硬件编码器）

**原因：** MSPM0G3507 只有 TIMG8 支持硬件 QEI（正交编码器接口），给左编码器用。

**引脚：**
| 信号 | 引脚 | 说明 |
|------|------|------|
| PHA（A相） | PA29 | TIMG8 的 CCP0 通道 |
| PHB（B相） | PA30 | TIMG8 的 CCP1 通道 |

**SysConfig 详细操作步骤：**

1. **打开 SysConfig**
   - 在 CCS Theia 左边文件列表，双击 `empty.syscfg` 打开

2. **添加 TIMG8**
   - 在 SysConfig 左侧面板，找到 **"+"** 按钮（Add / 添加）
   - 点击后会弹出一个列表，找到 **"Timer"**（定时器）类别
   - 展开后选择 **"Timer G"**（通用定时器）
   - 在弹出的实例选择中，勾选 **"TIMG8"**
   - 点确认

3. **配置 TIMG8 模式为 QEI**
   - 添加完成后，左侧面板会出现 TIMG8 的配置项
   - 找到 **"Mode"**（模式）下拉框
   - 选择 **"QEI"**（Quadrature Encoder Interface，正交编码器接口）
   - 如果看到 **"QEI Mode"** 子选项，选择 **"2 Input"**（2输入模式，只需要 PHA 和 PHB）

4. **配置 PHA 引脚（A相）**
   - 找到 **"Channel 0"** 或 **"CCP0"** 的引脚配置
   - **"Pin"**（引脚）下拉框里选择 **PA29**
   - 如果看到 **"Input Inversion"**（输入反转），选 **"No Invert"**（不反转）

5. **配置 PHB 引脚（B相）**
   - 找到 **"Channel 1"** 或 **"CCP1"** 的引脚配置
   - **"Pin"**（引脚）下拉框里选择 **PA30**
   - **"Input Inversion"** 选 **"No Invert"**

6. **配置计数范围**
   - 找到 **"Load Value"**（加载值）或 **"Period"**（周期）
   - 填 **65535**（16位定时器最大值）

**配置完成后你会看到：**
- 左侧面板出现 `QEI_0` 或 `PWM_0` 之类的条目（名字可能不同）
- PA29 和 PA30 引脚在引脚图上会变成特殊颜色（表示已被占用）

---

### 第2步：右编码器 — GPIO 输入（软件计数）

**原因：** TIMG8 已被左编码器占用，右编码器用 GPIO 中断软件计数。

**引脚：**
| 信号 | 引脚 | 说明 |
|------|------|------|
| A相 | PA2 | GPIO 输入，需要中断 |
| B相 | PA14 | GPIO 输入，普通读取（PA3 未在 LaunchPad 引出） |

**SysConfig 详细操作步骤：**

1. **添加 GPIO**
   - 点 **"+"** 按钮（Add / 添加）
   - 找到 **"GPIO"** 类别
   - 选择 **"GPIOA"**（因为 PA2 和 PA14 都在 GPIOA 上）

2. **添加 PA2 引脚**
   - 在 GPIO 配置面板中，点 **"Add Pin"**（添加引脚）或类似的按钮
   - **"Pin"**（引脚）选择 **PA2**
   - **"Name"**（名称）填 `ENC_B_A`（右编码器A相，方便识别）
   - **"Direction"**（方向）选 **"Input"**（输入）
   - 如果看到 **"Interrupt"**（中断）选项，勾选 **"Enable"**（使能）
   - **"Interrupt Edge"**（中断边沿）选 **"Both Edges"**（双边沿，上升沿和下降沿都触发）

3. **添加 PA14 引脚**
   - 再点 **"Add Pin"**（添加引脚）
   - **"Pin"** 选择 **PA14**
   - **"Name"** 填 `ENC_B_B`（右编码器B相）
   - **"Direction"** 选 **"Input"**（输入）
   - 中断不用开（只读取电平就行）

**注意：** SysConfig 里配置的中断只是基础配置，具体的中断服务函数需要在代码里写。

---

### 第3步：灰度传感器 — 8 路 GPIO 输入（数字模式）

**原因：** GW Gray 8通道灰度传感器，使用 GPIO 数字输出模式。每个通道输出高电平（白）或低电平（黑）。比 I2C 简单可靠，不受 MSPM0 低功耗设计影响。

**引脚分配：**
| 传感器通道 | 引脚 | 说明 |
|-----------|------|------|
| 通道 1（最左） | **PA15** | GPIO 输入（PA4 未在 LaunchPad 引出） |
| 通道 2 | **PA16** | GPIO 输入（PA5 未在 LaunchPad 引出） |
| 通道 3 | **PA17** | GPIO 输入（PA6 未在 LaunchPad 引出） |
| 通道 4 | **PA7** | GPIO 输入 |
| 通道 5 | **PB2** | GPIO 输入 |
| 通道 6 | **PB3** | GPIO 输入 |
| 通道 7 | **PB4** | GPIO 输入 |
| 通道 8（最右） | **PB5** | GPIO 输入 |

**SysConfig 详细操作步骤：**

**添加 PA15~PA17 + PA7（GPIOA）：**

1. **添加 GPIOA**
   - 点 **"+"** 按钮（Add / 添加）
   - 找到 **"GPIO"** 类别
   - 选择 **"GPIOA"**

2. **添加 PA15**
   - 点 **"Add Pin"**（添加引脚）
   - **"Pin"**（引脚）选择 **PA15**
   - **"Name"**（名称）填 `GRAY_1`（灰度传感器第1通道）
   - **"Direction"**（方向）选 **"Input"**（输入）
   - 中断不用开（只读取电平就行）

3. **添加 PA16**
   - 点 **"Add Pin"**
   - **"Pin"** 选择 **PA16**
   - **"Name"** 填 `GRAY_2`
   - **"Direction"** 选 **"Input"**

4. **添加 PA17**
   - 点 **"Add Pin"**
   - **"Pin"** 选择 **PA17**
   - **"Name"** 填 `GRAY_3`
   - **"Direction"** 选 **"Input"**

5. **添加 PA7**
   - 点 **"Add Pin"**
   - **"Pin"** 选择 **PA7**
   - **"Name"** 填 `GRAY_4`
   - **"Direction"** 选 **"Input"**

**添加 PB2~PB5（GPIOB）：**

6. **添加 GPIOB**
   - 点 **"+"** 按钮（Add / 添加）
   - 找到 **"GPIO"** 类别
   - 选择 **"GPIOB"**

7. **添加 PB2**
   - 点 **"Add Pin"**
   - **"Pin"** 选择 **PB2**
   - **"Name"** 填 `GRAY_5`
   - **"Direction"** 选 **"Input"**

8. **添加 PB3**
   - **"Pin"** 选择 **PB3**
   - **"Name"** 填 `GRAY_6`
   - **"Direction"** 选 **"Input"**

9. **添加 PB4**
   - **"Pin"** 选择 **PB4**
   - **"Name"** 填 `GRAY_7`
   - **"Direction"** 选 **"Input"**

10. **添加 PB5**
    - **"Pin"** 选择 **PB5**
    - **"Name"** 填 `GRAY_8`
    - **"Direction"** 选 **"Input"**

**代码中读取传感器的写法：**

```c
// MSPM0 读取单个通道（高电平=白，低电平=黑）
uint8_t val = DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_15);  // 读 PA15（通道1）

// STM32 对应的写法（移植时替换）
// uint8_t val = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);
```

**传感器输出逻辑：**
- **高电平（1）**= 检测到白色（没有线）
- **低电平（0）**= 检测到黑色（有线）

**为什么用 GPIO 不用 I2C：**
- MSPM0 低功耗设计可能导致 I2C 通信异常
- GPIO 读取最简单可靠，没有通信协议的坑
- 8 个引脚虽然多，但 MSPM0G3507 引脚够用
- 代码移植只需要把 `HAL_GPIO_ReadPin()` 换成 `DL_GPIO_readPins()`

---

### 第4步：UART — 调试串口

**原因：** 用于输出调试信息（传感器数据、PID 参数等），连电脑串口助手查看。

**引脚：**
| 信号 | 引脚 | 说明 |
|------|------|------|
| TX（发送） | PA10 | MSPM0 发数据出去 |
| RX（接收） | PA11 | MSPM0 接收数据 |

**SysConfig 详细操作步骤：**

1. **添加 UART**
   - 点 **"+"** 按钮（Add / 添加）
   - 找到 **"UART"** 类别
   - 选择 **"UART0"**

2. **配置 TX 引脚（发送）**
   - 找到 **"TX Pin"**（发送引脚）
   - 下拉框选择 **PA10**

3. **配置 RX 引脚（接收）**
   - 找到 **"RX Pin"**（接收引脚）
   - 下拉框选择 **PA11**

4. **配置波特率**
   - 找到 **"Baud Rate"**（波特率）
   - 填 **115200**

5. **配置数据格式**
   - **"Data Bits"**（数据位）选 **8**
   - **"Stop Bits"**（停止位）选 **1**
   - **"Parity"**（校验位）选 **"None"**（无校验）

**配置完成后：**
- 代码里会自动生成 `UART_0_INST` 之类的宏定义
- 可以用 `DL_UART_transmitData()` 函数发送数据

---

### 第5步：GPIO — LED 指示灯

**原因：** 用于状态指示（如传感器错误、丢线等），调试用。

**引脚：**
| 信号 | 引脚 | 说明 |
|------|------|------|
| LED | **PA23** | GPIO 输出，**低电平点亮**（板载 LED，active-low） |

**SysConfig 详细操作步骤：**

1. **添加 GPIO**
   - 点 **"+"** 按钮（Add / 添加）
   - 找到 **"GPIO"** 类别
   - 选择 **"GPIOA"**

2. **添加 PA23 引脚**
   - 点 **"Add Pin"**（添加引脚）
   - **"Pin"** 选择 **PA23**
   - **"Name"** 填 `LED`（方便识别）
   - **"Direction"**（方向）选 **"Output"**（输出）
   - 如果看到 **"Initial Value"**（初始值），选 **"Set"**（高电平，LED 默认灭）

**代码中控制 LED：**
```c
// 点亮 LED（拉低）
DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_23);

// 熄灭 LED（拉高）
DL_GPIO_setPins(GPIOA, DL_GPIO_PIN_23);

// 翻转 LED
DL_GPIO_togglePins(GPIOA, DL_GPIO_PIN_23);
```

---

### 第6步：保存

**所有配置完成后：**
1. 按 **Ctrl + S** 保存
2. SysConfig 会自动生成以下文件：
   - `ti_msp_dl_config.h` — 头文件（宏定义、函数声明）
   - `ti_msp_dl_config.c` — 源文件（初始化代码）
3. 这两个文件在 `Debug/` 目录下
4. **不要手动修改这两个文件**，每次保存 SysConfig 会覆盖

---

## SysConfig 界面英文对照表

| 英文 | 中文 | 说明 |
|------|------|------|
| Add / "+" | 添加 | 添加新外设 |
| Timer | 定时器 | 定时器类别 |
| Timer G | 通用定时器 | General Purpose Timer |
| Timer A | 高级定时器 | Advanced Timer（不支持QEI） |
| Mode | 模式 | 外设工作模式 |
| QEI | 正交编码器接口 | Quadrature Encoder Interface |
| PWM | 脉宽调制 | Pulse Width Modulation |
| GPIO | 通用输入输出 | General Purpose I/O |
| Pin | 引脚 | 芯片引脚 |
| Direction | 方向 | Input（输入）/ Output（输出） |
| Interrupt | 中断 | 使能/禁用中断 |
| Both Edges | 双边沿 | 上升沿和下降沿都触发 |
| Rising Edge | 上升沿 | 电平从低变高 |
| Falling Edge | 下降沿 | 电平从高变低 |
| I2C | I2C总线 | 两线串行通信 |
| SCL | 时钟线 | I2C Clock |
| SDA | 数据线 | I2C Data |
| Baud Rate | 波特率 | 串口通信速率 |
| Data Bits | 数据位 | 每帧数据位数 |
| Stop Bits | 停止位 | 每帧停止位数 |
| Parity | 校验位 | 数据校验方式 |
| None | 无 | 不校验 |
| Channel | 通道 | 定时器通道 |
| CCP | 捕获比较 | Capture Compare Pin |
| Period | 周期 | PWM 周期/计数范围 |
| Prescaler | 预分频 | 时钟分频系数 |
| Load Value | 加载值 | 计数器最大值 |
| Clock Source | 时钟源 | 定时器时钟来源 |
| Bus Speed | 总线速率 | I2C 通信速率 |
| Fast Mode | 快速模式 | I2C 400kHz |
| Standard Mode | 标准模式 | I2C 100kHz |
| Enable | 使能 | 开启功能 |
| Disable | 禁用 | 关闭功能 |
| Output | 输出 | GPIO 输出模式 |
| Input | 输入 | GPIO 输入模式 |
| Initial Value | 初始值 | GPIO 上电默认电平 |
| Set | 高电平 | 3.3V（1） |
| Clear | 低电平 | 0V（0） |

---

## 最终引脚分配总览

### GPIOA

| 引脚 | 功能 | 类型 | SysConfig 名称建议 |
|------|------|------|-------------------|
| PA0 | I2C OLED SCL | I2C（用户库） | 不在 SysConfig 配 |
| PA1 | I2C OLED SDA | I2C（用户库） | 不在 SysConfig 配 |
| PA2 | 右编码器 A相 | GPIO 输入（中断） | ENC_B_A |
| PA14 | 右编码器 B相 | GPIO 输入 | ENC_B_B |
| PA7 | 灰度传感器通道4 | GPIO 输入 | GRAY_4 |
| PA15 | 灰度传感器通道1 | GPIO 输入 | GRAY_1 |
| PA16 | 灰度传感器通道2 | GPIO 输入 | GRAY_2 |
| PA17 | 灰度传感器通道3 | GPIO 输入 | GRAY_3 |
| PA8 | AIN1（A电机方向） | GPIO 输出 | GPIO_AIN / PIN_0 |
| PA9 | AIN2（A电机方向） | GPIO 输出 | GPIO_AIN / PIN_2 |
| PA10 | UART0 TX | UART | - |
| PA11 | UART0 RX | UART | - |
| PA12 | PWMA（A电机速度） | TIMG0 CCP0 | - |
| PA13 | PWMB（B电机速度） | TIMG0 CCP1 | - |
| PA23 | LED 指示灯 | GPIO 输出（低电平亮） | LED |
| PA28 | KEY2 按键 | 板载按键 | - |
| PA29 | 左编码器 PHA | TIMG8 CCP0 | - |
| PA30 | 左编码器 PHB | TIMG8 CCP1 | - |
| PA31 | KEY3 按键 | 板载按键 | - |

### GPIOB

| 引脚 | 功能 | 类型 | SysConfig 名称建议 |
|------|------|------|-------------------|
| PB0 | BIN1（B电机方向） | GPIO 输出 | GPIO_BIN / PIN_1 |
| PB1 | BIN2（B电机方向） | GPIO 输出 | GPIO_BIN / PIN_3 |
| PB2 | 灰度传感器通道5 | GPIO 输入 | GRAY_5 |
| PB3 | 灰度传感器通道6 | GPIO 输入 | GRAY_6 |
| PB4 | 灰度传感器通道7 | GPIO 输入 | GRAY_7 |
| PB5 | 灰度传感器通道8 | GPIO 输入 | GRAY_8 |
| PB20 | KEY1 按键 | 板载按键 | - |

---

## 不需要配置的部分

| 模块 | 原因 |
|------|------|
| OLED 显示 | 用户有专门的库和硬件，不走 SysConfig |
| MPU6050 | 原 STM32 项目中未使用，暂不移植 |
| 陀螺仪 PID | 原项目中 pidmpu 未启用，暂不移植 |

---

## 配置顺序建议

1. **先加 GPIO 输入**（灰度传感器）— PA15~PA17 + PA7 + PB2~PB5，共 8 个引脚
2. **再加 GPIO 输入**（右编码器）— PA2、PA3
3. **加 TIMG8 QEI**（左编码器）— 配置 PHA/PHB 引脚
4. **加 UART0**（调试串口）— PA10、PA11
5. **加 GPIO 输出**（LED）— PA22
6. **Ctrl+S 保存**，自动生成配置代码

## 移植优先级

按照从简到难的顺序：

1. **电机驱动**（PWM + GPIO）— 已配好，先让电机转起来
2. **GPIO 灰度传感器** — 最简单，直接读引脚电平
3. **UART 调试** — 方便后续调试输出
4. **编码器（硬件QEI + 软件计数）** — 闭环控制的基础
5. **循迹状态机 + PID** — 最后移植控制逻辑
