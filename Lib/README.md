# FOC_Driver 使用手册

基于 STM32 HAL 库的 FOC（磁场定向控制）电机驱动库，配合 CubeMX 使用。

---

## 目录

1. [CubeMX 配置](#1-cubemx-配置)
2. [库结构总览](#2-库结构总览)
3. [模块详解](#3-模块详解)
   - [3.1 foc_time — 时间戳](#31-foc_time--时间戳)
   - [3.2 foc_pwm — PWM 驱动](#32-foc_pwm--pwm-驱动)
   - [3.3 foc_encoder — 编码器](#33-foc_encoder--编码器)
   - [3.4 foc_current_sense — 电流采样](#34-foc_current_sense--电流采样)
   - [3.5 foc_pid — PID 控制器](#35-foc_pid--pid-控制器)
   - [3.6 foc_lpf — 低通滤波器](#36-foc_lpf--低通滤波器)
   - [3.7 foc_motor — 电机控制器](#37-foc_motor--电机控制器)
4. [初始化流程](#4-初始化流程)
5. [控制模式说明](#5-控制模式说明)
6. [PID 调参指南](#6-pid-调参指南)
7. [常见问题](#7-常见问题)

---

## 1. CubeMX 配置

本库**不进行任何硬件初始化**。所有外设时钟、GPIO、TIM、ADC 的初始化由 CubeMX 生成的代码完成。库仅接收 HAL 句柄指针，通过句柄操作硬件。

### 1.1 时钟配置 (RCC)

| 项目 | 配置 |
|------|------|
| 时钟源 | HSE (外部晶振 8MHz) |
| PLL | ×9 → 72MHz SYSCLK |
| APB2 定时器时钟 | 72MHz（TIM1 在该总线上） |
| APB2 ADC 时钟 | ≤14MHz（建议 PCLK2/6 = 12MHz） |

### 1.2 TIM1 — PWM 输出

| 参数 | 值 | 说明 |
|------|-----|------|
| 模式 | Center-Aligned Mode 1 | 中心对齐 PWM，适合电机控制 |
| Prescaler | 0 | 不分频，TIM1 CLK = 72MHz |
| Counter Period (ARR) | 1439 | 72e6 / (2×1440) = **25000 Hz** |
| CH1/CH2/CH3 | PWM Generation CH1/2/3 | 三路互补或独立输出 |
| 输出极性 | High | — |
| 死区时间 | 0（如用 DRV8313） | DRV8313 内部处理死区 |
| **PA8** | TIM1_CH1 | 复用推挽输出 (AF_PP) |
| **PA9** | TIM1_CH2 | 复用推挽输出 (AF_PP) |
| **PA10** | TIM1_CH3 | 复用推挽输出 (AF_PP) |

> **注意：** 如果使用 DRV8313 等集成驱动芯片，三路 PWM 为独立输入（不做互补输出）。
> 若使用分立 MOSFET 半桥，需在 CubeMX 中使能互补输出和死区配置。

### 1.3 EN 使能引脚 (GPIO)

| 参数 | 值 |
|------|-----|
| 引脚 | **PA11**（可任意选用空闲 GPIO） |
| 模式 | GPIO_Output Push-Pull |
| 初始电平 | Low（默认禁用电机） |
| 标签 | 建议命名为 `EN_MOTOR` |

### 1.4 I2C 引脚 — AS5600 软件 I2C

> **关键：** AS5600 使用软件模拟 I2C，**不需要**在 CubeMX 中启用 I2C 外设！
> 只需将 SCL/SDA 引脚配置为开漏输出即可。

| 引脚 | 模式 | 说明 |
|------|------|------|
| **PB10** (SCL) | GPIO_Output Open-Drain | 初始输出 High |
| **PB11** (SDA) | GPIO_Output Open-Drain | 初始输出 High |

> 外部电路需在 SCL/SDA 上接 **4.7kΩ 上拉电阻到 3.3V**。

### 1.5 ADC1 — 电流采样（可选）

> 仅在使用电流闭环模式时需要配置。电压模式可跳过此节。

| 参数 | 值 |
|------|-----|
| ADC 模式 | Independent mode |
| 触发方式 | Software trigger（软件触发） |
| 数据对齐 | Right alignment（右对齐） |
| 扫描模式 | Enable（多通道需使能） |
| 规则组转换数 | 2（两个通道） |
| **PA0** (IN0) | Analog 模式 — A 相电流 |
| **PA1** (IN1) | Analog 模式 — B 相电流 |

| ADC 通道配置 | 值 |
|-------------|-----|
| Channel 0 | Rank 1, 28.5 Cycles |
| Channel 1 | Rank 2, 28.5 Cycles |

### 1.6 其他建议配置

| 外设 | 建议 | 用途 |
|------|------|------|
| USART2 (PA2/PA3) | 异步, 115200 8N1 | 调试 printf 输出 |
| SYS | Serial Wire (SWD) | 调试器接口 |
| NVIC | 保持默认即可 | 本库不使用中断 |

### 1.7 hal_conf.h 检查项

确保 `stm32f1xx_hal_conf.h` 中以下宏已启用：

```c
#define HAL_MODULE_ENABLED        // 必须
#define HAL_TIM_MODULE_ENABLED    // PWM 驱动需要
#define HAL_ADC_MODULE_ENABLED    // 电流采样需要（电压模式可省略）
#define HAL_GPIO_MODULE_ENABLED   // 必须
#define HAL_UART_MODULE_ENABLED   // 调试 printf 需要（可选）
```

---

## 2. 库结构总览

```
Lib/
├── README.md              ← 本手册
├── foc_driver.h           ← 统一入口（用户只需 include 这一个）
├── foc_math.h / .c        ← 数学：三角函数 + 坐标变换 + SPWM
├── foc_time.h / .c        ← 时间：DWT 微秒计时
├── foc_pid.h / .c         ← 控制：PID 控制器
├── foc_lpf.h / .c         ← 滤波：一阶低通
├── foc_pwm.h / .c         ← 驱动：PWM（TIM 句柄）
├── foc_encoder.h / .c     ← 驱动：AS5600 编码器（软件 I2C）
├── foc_current_sense.h / .c ← 驱动：电流采样（ADC 句柄）
├── foc_motor.h / .c       ← 核心：FOC 电机控制器
└── main_example.c         ← 完整使用示例
```

**依赖关系**（从底向上）：

```
foc_math ───────────────────────────┐
foc_time ──────────────────────┐    │
foc_pid ─── (依赖 foc_time)     │    │
foc_lpf ─── (依赖 foc_time)     │    │
foc_pwm ─── (独立)              │    │
foc_encoder ─── (依赖 time+math)│    │
foc_current_sense ─── (依赖 time)│   │
foc_motor ─── (依赖以上全部) ←────┘    │
foc_driver.h ─── (include 以上全部) ←──┘
```

用户只需 `#include "foc_driver.h"` 即可使用全部功能。

---

## 3. 模块详解

### 3.1 foc_time — 时间戳

利用 Cortex-M3 的 DWT->CYCCNT 提供微秒级计时。72MHz 下约 71 分钟溢出回绕，本库所有依赖它的模块均已通过无符号减法处理溢出。

#### 类型

本模块无公开结构体。

#### API

| 函数 | 说明 |
|------|------|
| `void foc_time_init(void)` | 启用 DWT 周期计数器。**必须在 main() 中 HAL_Init() 之后第一个库函数被调用。** |
| `uint32_t foc_time_micros(void)` | 返回自 init 以来经过的微秒数（uint32，约 71 分钟溢出回绕） |
| `void foc_time_delay_ms(uint32_t ms)` | 阻塞延时（毫秒），封装 HAL_Delay() |
| `void foc_time_delay_us(uint32_t us)` | 阻塞延时（微秒），忙等。仅用于初始化阶段短延时 |

#### 使用示例

```c
foc_time_init();                     // HAL_Init() 之后立即调用

uint32_t t0 = foc_time_micros();
// ... 一些操作 ...
uint32_t elapsed_us = foc_time_micros() - t0;  // 无符号减法自动处理溢出
```

---

### 3.2 foc_pwm — PWM 驱动

**本模块不初始化任何硬件。** CubeMX 必须已配置好 TIM1 + GPIO，并调用过 `MX_TIM1_Init()` 和 `MX_GPIO_Init()`。

#### 类型

```c
typedef struct {
    TIM_HandleTypeDef *htim;          // CubeMX 的 TIM 句柄（&htim1）
    GPIO_TypeDef      *en_port;       // EN 引脚 GPIO 端口（GPIOA）
    uint16_t           en_pin;        // EN 引脚编号（GPIO_PIN_11）
    float              vbus;          // 母线电压（V），如 12.0
    float              voltage_limit; // 输出电压限幅（V），默认 = vbus
    uint16_t           pwm_period;    // ARR 值（从 htim->Init.Period 读取）
    uint8_t            enabled;       // 使能标志（只读）
} FOC_PWM_t;
```

#### API

| 函数 | 说明 |
|------|------|
| `void foc_pwm_init(FOC_PWM_t *pwm, TIM_HandleTypeDef *htim, GPIO_TypeDef *en_port, uint16_t en_pin, float vbus)` | 绑定 CubeMX 生成的 TIM 句柄和 EN 引脚信息。不启动输出。 |
| `void foc_pwm_enable(FOC_PWM_t *pwm)` | 拉高 EN → 启动三路 PWM → 设 50% 占空比（零矢量） |
| `void foc_pwm_disable(FOC_PWM_t *pwm)` | 拉低 EN → 清零 CCR → 停止 PWM |
| `void foc_pwm_set_duty(FOC_PWM_t *pwm, float da, float db, float dc)` | 设置三相占空比 da/db/dc ∈ [0, 1] |
| `void foc_pwm_set_voltage(FOC_PWM_t *pwm, float Ua, float Ub, float Uc)` | 根据相电压设置 PWM（自动归一化到母线电压） |
| `void foc_pwm_set_zero(FOC_PWM_t *pwm)` | 强制输出 50% 占空比（零矢量），电机自由滑行 |

#### 使用示例

```c
FOC_PWM_t g_pwm;

// 传入 CubeMX 生成的 htim1 和 EN 引脚
foc_pwm_init(&g_pwm, &htim1,
             GPIOA, GPIO_PIN_11,  // EN: PA11
             12.0f);              // 12V 母线

foc_pwm_enable(&g_pwm);           // 使能电机输出
foc_pwm_set_duty(&g_pwm, 0.5f, 0.5f, 0.5f);  // 50% 零矢量
foc_pwm_disable(&g_pwm);          // 紧急停止
```

---

### 3.3 foc_encoder — 编码器

使用**软件模拟 I2C** 驱动 AS5600 磁编码器。避开 STM32F1 硬件 I2C 的 BUSY 锁死 bug。

CubeMX 需将 SCL/SDA 引脚配置为 **GPIO_Output_OpenDrain**（不需要使能 I2C 外设）。

#### 类型

```c
typedef struct {
    GPIO_TypeDef *scl_port, *sda_port;  // I2C 引脚（CubeMX 配置为开漏输出）
    uint16_t      scl_pin,  sda_pin;
    uint8_t       i2c_addr;             // AS5600 = 0x36
    uint16_t      raw_max;              // 分辨率 = 4096

    float    angle_raw;       // 当前单圈角度（rad, 0~2π，只读）
    float    angle_total;     // 多圈累积角度（rad，连续不跳变，只读）
    float    velocity;        // 机械角速度（rad/s，只读）
    uint8_t  initialized;     // 初始化成功标志（1=在线）
} FOC_Encoder_t;
```

#### API

| 函数 | 说明 |
|------|------|
| `void foc_encoder_init(FOC_Encoder_t *enc, GPIO_TypeDef *scl_port, uint16_t scl_pin, GPIO_TypeDef *sda_port, uint16_t sda_pin, uint8_t i2c_addr, uint16_t raw_max)` | 初始化编码器。若 AS5600 在线则 `enc.initialized` 置 1。 |
| `void foc_encoder_update(FOC_Encoder_t *enc)` | 读取角度寄存器、溢出检测、速度估算。在高频循环中调用。 |
| `float foc_encoder_get_angle(const FOC_Encoder_t *enc)` | 返回单圈角度（0~2π rad） |
| `float foc_encoder_get_total_angle(const FOC_Encoder_t *enc)` | 返回多圈连续角度（可超过 2π） |
| `float foc_encoder_get_velocity(const FOC_Encoder_t *enc)` | 返回机械角速度（rad/s） |
| `uint8_t foc_encoder_check(FOC_Encoder_t *enc)` | 检测传感器是否在线。返回 1=在线。 |

#### 使用示例

```c
FOC_Encoder_t g_enc;

foc_encoder_init(&g_enc,
                 GPIOB, GPIO_PIN_10,  // SCL: PB10
                 GPIOB, GPIO_PIN_11,  // SDA: PB11
                 0x36,                // AS5600 I2C 地址
                 4096);               // 12 位分辨率

if (!g_enc.initialized) {
    // AS5600 未连接或无响应，检查接线
}

// 主循环中高频调用
foc_encoder_update(&g_enc);
float angle = foc_encoder_get_total_angle(&g_enc);
float speed = foc_encoder_get_velocity(&g_enc);
```

---

### 3.4 foc_current_sense — 电流采样

**本模块不初始化任何硬件。** CubeMX 必须已配置好 ADC1 + GPIO，并调用过 `MX_ADC1_Init()` 和 `MX_GPIO_Init()`。

电流计算：`I = (V_adc - V_offset) / (shunt_ohm * gain)`

#### 类型

```c
typedef struct {
    ADC_HandleTypeDef *hadc;    // CubeMX 的 ADC 句柄（&hadc1）
    uint32_t  ch_a, ch_b;       // ADC 通道号（ADC_CHANNEL_0, ADC_CHANNEL_1）
    float     vref;             // ADC 参考电压（3.3V）
    float     shunt_ohm;        // 采样电阻（如 0.01 = 10mΩ）
    float     gain;             // 运放增益（如 50.0）
    float     offset_a, offset_b; // 零点偏置电压（由校准得到）
    float     Ia, Ib, Ic;       // 三相电流（A，只读）
    uint8_t   initialized;      // 初始化标志
} FOC_CurrentSense_t;
```

#### API

| 函数 | 说明 |
|------|------|
| `void foc_cs_init(FOC_CurrentSense_t *cs, ADC_HandleTypeDef *hadc, uint32_t ch_a, uint32_t ch_b, float vref, float shunt_ohm, float gain)` | 绑定 ADC 句柄和硬件参数。 |
| `void foc_cs_calibrate(FOC_CurrentSense_t *cs, uint32_t samples)` | 零点校准：电机静止、PWM 禁用时调用，采集 N 次取均值。 |
| `void foc_cs_update(FOC_CurrentSense_t *cs)` | 读取两相 ADC 并转换为电流。结果存入 `Ia/Ib/Ic`。 |

#### 使用示例

```c
FOC_CurrentSense_t g_cs;

// 绑定 ADC 句柄和硬件参数
foc_cs_init(&g_cs, &hadc1,
            ADC_CHANNEL_0, ADC_CHANNEL_1,  // PA0, PA1
            3.3f,     // Vref
            0.01f,    // 10mΩ 采样电阻
            50.0f);   // 50× 运放增益

// 电机静止时校准零点
foc_cs_calibrate(&g_cs, 128);  // 128 次平均

// 控制循环中读取电流
foc_cs_update(&g_cs);
printf("Ia=%.3f Ib=%.3f Ic=%.3f\n", g_cs.Ia, g_cs.Ib, g_cs.Ic);
```

---

### 3.5 foc_pid — PID 控制器

带积分限幅（防 windup）、输出限幅和输出变化率限幅的离散 PID。使用梯形积分减少离散化误差。

#### 类型

```c
typedef struct {
    float    Kp, Ki, Kd;         // PID 增益
    float    integral;           // 积分器内部状态
    float    prev_error;         // 上次误差
    float    output_limit;       // 输出绝对值限幅
    float    integral_limit;     // 积分项限幅（防 windup）
    float    output_ramp;        // 输出变化率限幅（单位/s，0=不限）
    float    prev_output;        // 上次输出
    uint32_t last_time_us;       // 上次调用时间戳
} FOC_PID_t;
```

#### API

| 函数 | 说明 |
|------|------|
| `void foc_pid_init(FOC_PID_t *pid, float Kp, float Ki, float Kd, float limit)` | 初始化。limit 同时用于 output_limit 和 integral_limit。 |
| `float foc_pid_update(FOC_PID_t *pid, float error)` | 更新一次 PID。error = 设定值 − 测量值。返回控制输出。 |
| `void foc_pid_reset(FOC_PID_t *pid)` | 清零积分器和历史误差。模式切换时调用。 |
| `void foc_pid_set_gains(FOC_PID_t *pid, float Kp, float Ki, float Kd)` | 运行时修改增益。会同时重置积分项。 |

#### 使用示例

```c
FOC_PID_t pid;
foc_pid_init(&pid, 0.5f, 10.0f, 0.0f, 6.0f);  // Kp=0.5, Ki=10, Kd=0, 输出±6V

// 在控制循环中
float error = target_speed - measured_speed;
float output = foc_pid_update(&pid, error);

// 运行时调参
foc_pid_set_gains(&pid, 1.0f, 20.0f, 0.0f);
```

#### 参数说明

| 参数 | 含义 | 调大效果 | 调小效果 |
|------|------|----------|----------|
| `Kp` | 比例增益 | 响应更快，但可能振荡 | 更稳定，但响应慢 + 有静差 |
| `Ki` | 积分增益 | 消除静差更快，但可能过冲 | 过冲小，但静差消除慢 |
| `Kd` | 微分增益 | 抑制过冲，但放大噪声 | 对噪声不敏感，通常设 0 |
| `output_limit` | 输出幅度上限 | — | — |
| `output_ramp` | 输出变化率上限 | — | — |

---

### 3.6 foc_lpf — 低通滤波器

一阶低通：`y = α·x + (1-α)·y_prev`，其中 `α = dt/(Tf+dt)`。

#### 类型

```c
typedef struct {
    float    Tf;         // 时间常数（秒）
    float    y;          // 上次输出
    uint32_t last_us;    // 上次调用时间戳
} FOC_LPF_t;
```

#### API

| 函数 | 说明 |
|------|------|
| `void foc_lpf_init(FOC_LPF_t *lpf, float Tf)` | 初始化，Tf 为时间常数（秒）。Tf 越小响应越快、滤波越弱。 |
| `float foc_lpf_update(FOC_LPF_t *lpf, float x)` | 输入新采样值，返回滤波结果。 |
| `void foc_lpf_reset(FOC_LPF_t *lpf, float val)` | 重置，将历史输出设为 val。 |

#### 使用示例

```c
FOC_LPF_t lpf;
foc_lpf_init(&lpf, 0.01f);       // 10ms 时间常数，截止频率≈16Hz

float raw_speed = get_speed();
float filt_speed = foc_lpf_update(&lpf, raw_speed);
```

---

### 3.7 foc_motor — 电机控制器

整合所有子模块，实现完整的 FOC 闭环控制。

#### 控制模式枚举

```c
typedef enum {
    FOC_MODE_TORQUE        = 0,  // 力矩控制
    FOC_MODE_VELOCITY      = 1,  // 速度闭环
    FOC_MODE_POSITION      = 2,  // 位置闭环（串级）
    FOC_MODE_OPENLOOP_VEL  = 3,  // 开环速度（无传感器）
} FOC_Mode_t;

typedef enum {
    FOC_TORQUE_VOLTAGE = 0,  // 电压模式（无需电流采样）
    FOC_TORQUE_CURRENT = 1,  // 电流模式（需电流采样硬件）
} FOC_TorqueMode_t;
```

#### 类型

```c
typedef struct {
    FOC_PWM_t          *pwm;       // PWM 驱动指针
    FOC_Encoder_t      *encoder;   // 编码器指针
    FOC_CurrentSense_t *cs;        // 电流采样指针（NULL=电压模式）

    uint8_t  pole_pairs;           // 电机极对数
    float    Vbus;                 // 母线电压（从 pwm 复制）
    FOC_Mode_t mode;               // 当前控制模式
    float    target;               // 设定值

    int8_t   sensor_dir;           // 传感器方向（+1/-1，由 foc_init_foc 确定）
    float    sensor_offset;        // 传感器零偏（rad）
    uint8_t  calibrated;           // 是否已完成对齐

    // 只读状态（外部监控用）
    float    theta_e;              // 电气角（rad）
    float    shaft_angle;          // 机械角（rad）
    float    shaft_velocity;       // 机械角速度（rad/s）
    float    Uq, Ud;               // d/q 轴输出电压（V）
    float    Id_meas, Iq_meas;     // d/q 轴测量电流（A）
} FOC_Motor_t;
```

#### API

| 函数 | 说明 |
|------|------|
| `void foc_motor_init(FOC_Motor_t *m, uint8_t pole_pairs, FOC_PWM_t *pwm, FOC_Encoder_t *encoder, FOC_CurrentSense_t *cs)` | 初始化电机控制器对象。cs 传 NULL 退化为电压模式。 |
| `int foc_init_foc(FOC_Motor_t *m)` | **传感器对齐**（上电后必须调用一次，约 1.5 秒）。返回 0=成功。 |
| `void foc_loop(FOC_Motor_t *m)` | **主控制循环**。在 while(1) 中以最高频率调用。 |
| `void foc_set_mode(FOC_Motor_t *m, FOC_Mode_t mode)` | 切换控制模式。会清零目标和历史。 |
| `void foc_set_target(FOC_Motor_t *m, float target)` | 设置目标值（单位取决于模式）。 |
| `void foc_set_pid_vel(FOC_Motor_t *m, float Kp, float Ki, float Kd)` | 设置速度环 PID。 |
| `void foc_set_pid_pos(FOC_Motor_t *m, float Kp, float Ki, float Kd)` | 设置位置环 PID。 |
| `void foc_set_pid_iq(FOC_Motor_t *m, float Kp, float Ki, float Kd)` | 设置电流环 PID（同时作用于 Id 和 Iq 环）。 |
| `void foc_stop(FOC_Motor_t *m)` | 紧急停止（禁用 PWM）。需重新 foc_init_foc() 才能恢复。 |

#### 使用示例

基本用法：

```c
FOC_Motor_t g_motor;

// 初始化（cs 传 NULL = 电压模式）
foc_motor_init(&g_motor, 7, &g_pwm, &g_enc, NULL);

// 传感器对齐
foc_init_foc(&g_motor);

// 设置速度和目标
foc_set_mode(&g_motor, FOC_MODE_VELOCITY);
foc_set_target(&g_motor, 10.0f);  // 10 rad/s ≈ 95.5 RPM

// 主循环
while (1) {
    foc_loop(&g_motor);
}
```

带电流闭环的用法：

```c
// cs 非 NULL → 自动进入电流闭环模式
foc_motor_init(&g_motor, 7, &g_pwm, &g_enc, &g_cs);

foc_init_foc(&g_motor);

// 电流环模式下调参
foc_set_pid_iq(&g_motor, 1.0f, 20.0f, 0.0f);  // 电流环 PI
foc_set_pid_vel(&g_motor, 0.3f, 30.0f, 0.0f);  // 速度环 PI

foc_set_mode(&g_motor, FOC_MODE_VELOCITY);
foc_set_target(&g_motor, 10.0f);

while (1) {
    foc_loop(&g_motor);
}
```

---

## 4. 初始化流程

完整的初始化顺序（**顺序不可颠倒**）：

```c
int main(void)
{
    // ═══════════ 第 0 步：HAL + 时钟（CubeMX 生成） ═══════════
    HAL_Init();
    SystemClock_Config();   // 72MHz

    // ═══════════ 第 1 步：外设初始化（CubeMX 生成） ═══════════
    MX_GPIO_Init();         // 所有 GPIO
    MX_TIM1_Init();         // TIM1 PWM
    MX_ADC1_Init();         // ADC1（电流采样，可选）
    MX_USART2_UART_Init();  // 调试串口（可选）

    // ═══════════ 第 2 步：FOC 时间基准 ═══════════
    foc_time_init();        // 必须最先调用

    // ═══════════ 第 3 步：硬件驱动初始化 ═══════════
    // 3a. PWM
    foc_pwm_init(&g_pwm, &htim1, GPIOA, GPIO_PIN_11, 12.0f);

    // 3b. 编码器
    foc_encoder_init(&g_enc,
                     GPIOB, GPIO_PIN_10,   // SCL
                     GPIOB, GPIO_PIN_11,   // SDA
                     0x36, 4096);          // AS5600
    if (!g_enc.initialized) { /* 错误处理 */ }

    // 3c. 电流采样（可选）
    foc_cs_init(&g_cs, &hadc1,
                ADC_CHANNEL_0, ADC_CHANNEL_1,
                3.3f, 0.01f, 50.0f);
    foc_cs_calibrate(&g_cs, 200);  // 电机静止时校准

    // ═══════════ 第 4 步：FOC 电机初始化 ═══════════
    foc_motor_init(&g_motor,
                   7,           // 极对数
                   &g_pwm,
                   &g_enc,
                   &g_cs);      // NULL = 电压模式

    // ═══════════ 第 5 步：传感器对齐 ═══════════
    if (foc_init_foc(&g_motor) != 0) { /* 错误处理 */ }

    // ═══════════ 第 6 步：设置模式 + 目标 ═══════════
    foc_set_mode(&g_motor, FOC_MODE_VELOCITY);
    foc_set_target(&g_motor, 10.0f);

    // ═══════════ 第 7 步：主循环 ═══════════
    while (1) {
        foc_loop(&g_motor);
    }
}
```

---

## 5. 控制模式说明

### 5.1 电压模式 vs 电流模式

| 特性 | 电压模式 | 电流模式 |
|------|----------|----------|
| 所需硬件 | 仅 PWM + 编码器 | 额外需要 ADC + 运放 + 采样电阻 |
| 控制对象 | 直接输出电压 | 电压 → 电流 PID → 电压 |
| 精度 | 一般 | 高（有电流内环） |
| 调试难度 | 简单 | 中等 |
| 适用场景 | 快速验证、轻载、恒速 | 需要力矩控制、变负载 |

**建议**：先用电压模式把电机转起来，确认相序/编码器方向正确后，再接上电流采样升级到电流模式。

### 5.2 各模式 target 含义

| 模式 | target 单位 | 电压模式含义 | 电流模式含义 |
|------|-------------|-------------|-------------|
| `FOC_MODE_TORQUE` | V / A | 直接 Uq 电压 | Iq 目标电流 |
| `FOC_MODE_VELOCITY` | rad/s | 目标机械角速度 | 目标机械角速度 |
| `FOC_MODE_POSITION` | rad | 目标机械角度 | 目标机械角度 |
| `FOC_MODE_OPENLOOP_VEL` | rad/s | 目标机械角速度 | — |

### 5.3 常用换算

```
RPM = rad/s × (60 / 2π) = rad/s × 9.55
rad/s = RPM × (2π / 60) = RPM × 0.1047

例如：
  10 rad/s ≈ 95.5 RPM
  100 RPM ≈ 10.47 rad/s
  半圈 = π rad ≈ 3.1416 rad
```

### 5.4 开环速度模式

`FOC_MODE_OPENLOOP_VEL` 完全不依赖编码器，电气角按 `θe += target * pole_pairs * dt` 强制自增。

- **用途**：验证功率级硬件（MOSFET 是否正常、PWM 通道对应是否正确）
- **注意**：不保证平顺和效率，电机可能抖动。确认功率级正常后切换回闭环模式。

---

## 6. PID 调参指南

### 6.1 调参顺序

```
第 1 步：电流环（仅电流模式需要）
   先调 Kp → 让 Iq 跟踪阶跃
   再加 Ki → 消除 Iq 静差
   Kd 通常为 0

第 2 步：速度环
   先调 Kp → 让速度响应快
   再加 Ki → 消除速度静差
   设 output_ramp → 限制加速度

第 3 步：位置环（仅位置模式需要）
   纯 P 通常足够
   Kp 决定"刚度"
   output_limit 限制最大速度
```

### 6.2 默认值参考

`foc_motor_init()` 设置的默认值（12V 母线）：

| PID | Kp | Ki | Kd | 限幅 | 说明 |
|-----|-----|-----|-----|------|------|
| 电流环 (Iq/Id) | 0.5 | 10.0 | 0 | 6.0V | 保守值，适合大多数电机 |
| 速度环 | 0.2 | 20.0 | 0 | 6.0V + ramp 1000V/s | Ki 大以消除静差 |
| 位置环 | 20.0 | 0 | 0 | 20 rad/s | 纯 P，输出限幅 = 最大跟踪速度 |

### 6.3 常见调参场景

**电机速度上不去（追不上 target）：**
→ 增大速度环 Kp 和 output_limit

**电机在目标附近来回振荡：**
→ 减小速度环 Kp，或增大低通 Tf（如 0.02）

**电机启动过冲：**
→ 设速度环 output_ramp（如 500 V/s），限制加速度

**位置模式抖动：**
→ 减小位置环 Kp，增大速度低通 Tf

**电流噪声大导致电机啸叫：**
→ 减小电流环 Kp，检查采样电阻和运放的模拟噪声

---

## 7. 常见问题

### Q1: `foc_encoder_init()` 后 `initialized == 0`

**原因：** AS5600 未连接或软件 I2C 通信失败。

**排查：**
1. 万用表测 SCL/SDA 引脚电压 —— 应为 3.3V（上拉正常）
2. CubeMX 确认 PB10/PB11 配置为 **GPIO_Output Open-Drain**
3. 确认外部 4.7kΩ 上拉电阻已焊接
4. AS5600 供电正常（3.3V 或 5V，VDD 和 GND）

### Q2: 电机不转，有高频啸叫

**原因：** 可能是编码器方向错误（sensor_dir）。

**排查：**
1. 查看 `foc_init_foc()` 的 printf 输出，确认方向检测结果
2. 尝试手动设 `g_motor.sensor_dir = -1` 看是否改善
3. 若仍不转，任意交换两根电机相线，重新对齐

### Q3: 电机抖动剧烈

**可能原因：**
1. 极对数 `pole_pairs` 设错 —— 重新确认电机规格
2. 速度环 Kp 过大 → 降低到 0.1 试
3. 编码器噪声大 → 增大速度低通 Tf

### Q4: PWM 频率是多少？能改吗？

默认 25kHz（ARR=1439 @ 72MHz 中心对齐）。如需修改：
1. 在 CubeMX 中修改 TIM1 的 Counter Period
2. 公式：`PWM_Freq = TIM_CLK / (2 × (ARR+1))`
3. 例如：ARR=719 → 50kHz，ARR=3599 → 10kHz

### Q5: 如何判断 PWM 是否正常工作？

用示波器观察任意一相的 PWM 输出波形：
- 正常：占空比按正弦规律变化，50% 为中心线
- 异常：波形削顶 → 目标电压过高，超出线性调制范围

### Q6: 移植到其他 STM32 芯片

1. 在 CubeMX 中重新分配引脚
2. 修改 TIM/ADC 句柄名称（如 F4 系列可能用 TIM8）
3. 确认 `SystemCoreClock` 值正确（HAL 自动维护）
4. `foc_driver.h` 中引用的 HAL 头文件路径可能需要调整（F1→F4 等）

> 对于 STM32F4/G4 等有硬件 FPU 的芯片，可以考虑将 foc_sin()/foc_cos() 替换为 `arm_sin_f32()` / `arm_cos_f32()`（CMSIS-DSP 库）以获得更高精度。

### Q7: printf 调试输出怎么配置？

在 main.c 中添加 `_write()` 重定向：

```c
#ifdef __GNUC__
int _write(int fd, char *ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 10);
    return len;
}
#endif
```

同时确保 CubeMX 已启用 USART2 (PA2/PA3, 115200 8N1)。
