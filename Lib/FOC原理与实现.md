# FOC 电机驱动库 — 原理与实现

> 适用平台：STM32F103C8T6 + DRV8313 + AS5600
> 控制模式：电压模式 FOC（无电流采样）

---

## 目录

1. [FOC 是什么](#1-foc-是什么)
2. [数学基础](#2-数学基础)
3. [坐标变换](#3-坐标变换)
4. [SPWM 调制](#4-spwm-调制)
5. [控制环路](#5-控制环路)
6. [传感器校准](#6-传感器校准)
7. [编码器驱动](#7-编码器驱动)
8. [模块架构](#8-模块架构)
9. [PID 调参指南](#9-pid-调参指南)
10. [常见问题](#10-常见问题)

---

## 1. FOC 是什么

### 1.1 直观理解

普通直流有刷电机：电流通过电刷自然换向，磁场始终与转子垂直 → 天生高效率。

无刷电机（BLDC）：没有电刷，需要电子换向。**FOC（Field Oriented Control，磁场定向控制）的本质就是用软件模拟电刷的行为**——始终让定子磁场领先转子磁场 90°，产生最大转矩。

### 1.2 为什么要 FOC

最简单的 BLDC 控制是六步换向（方波驱动），每次只给两相通电：

```
六步换向：转矩有脉动，低转速不平稳
FOC：     转矩平滑，低转速丝滑，适合云台
```

云台需要：
- 低速平稳（拍摄时不能抖）
- 位置保持（锁定目标角度）
- 速度响应快（跟踪目标）

这些需求六步换向做不到，FOC 可以。

### 1.3 电压模式 vs 电流模式

| | 电压模式 | 电流模式 |
|---|---|---|
| 硬件需求 | 无电流采样 | 需要采样电阻 + 运放 |
| 控制对象 | 直接输出 q 轴电压 | 闭环控制 q 轴电流 |
| 转矩精度 | 中等 | 高 |
| 适用场景 | 云台、风机 | 伺服、机器人 |
| 本库实现 | ✅ 当前模式 | 已移除 |

电压模式下，我们假设 Uq ∝ Iq ∝ 转矩。这个近似在低速小负载下完全成立。

---

## 2. 数学基础

### 2.1 为什么不用标准 math.h

STM32F1 没有硬件 FPU，`sinf()`/`cosf()` 是软件实现，每次调用约 200 个 CPU 周期。FOC 循环每 50µs 跑一次，如果每步调 `sinf()`，CPU 时间全耗在三角函数上。

### 2.2 256 点查表

```c
// 预生成 256 个 sin 值，覆盖 [0, 2π)
static const float sin_table[256] = {
    0.000000f, 0.024541f, 0.049068f, ...  // 共 256 个
};
```

查表过程：

```c
float foc_sin(float angle) {
    angle = foc_normalize_angle(angle);
    uint32_t idx = (uint32_t)(angle * (256.0f / FOC_2PI)) & 0xFF;
    return sin_table[idx];
}

float foc_cos(float angle) {
    return foc_sin(angle + FOC_PI_2);  // cos(x) = sin(x + π/2)
}
```

**精度**：256 点最大误差约 0.006，对应角度误差约 0.35°，对 FOC 控制足够。

**性能**：查表只需 1 次整数乘法和数组访问，比 `sinf()` 快约 50 倍。

### 2.3 角度归一化

```c
float foc_normalize_angle(float angle) {
    while (angle >  FOC_2PI) angle -= FOC_2PI;
    while (angle <  0.0f)    angle += FOC_2PI;
    return angle;
}
```

不用 `fmodf()` 的原因同上——避免引入重型浮点库。

---

## 3. 坐标变换

FOC 的核心是三个坐标变换。理解它们的关系就理解了整个 FOC。

### 3.1 三种坐标系

```
三相静止 (abc)        两相静止 (αβ)          两相旋转 (dq)
    a                       β                      q
    |                      /                       |
    |                     /                        |
    |________ b           /_________ α             |________ d
    \                    /
     \                  /
      c

  Clarke 变换 →          Park 变换 →
  (abc → αβ)            (αβ → dq)
```

- **abc 坐标系**：三相电流/电压，互相差 120°
- **αβ 坐标系**：两相正交，静止不动，α 轴与 a 相重合
- **dq 坐标系**：两相正交，随转子一起旋转，d 轴与转子磁场对齐

**dq 坐标系的美妙之处**：在 dq 系中，"产生转矩的电流"（Iq）和"改变磁场强度的电流"（Id）是独立的两个数。控制 BLDC 变成了控制两个直流分量——跟控制直流有刷电机一样简单。

### 3.2 Clarke 变换（abc → αβ）

```c
void foc_clarke(float Ia, float Ib, float *alpha, float *beta) {
    *alpha = Ia;
    *beta  = (Ia + 2.0f * Ib) * FOC_1_SQRT3;  // 1/√3 ≈ 0.577
}
```

Iα 直接等于 Ia，Iβ 通过 Ia、Ib 合成。Ic 不需要测——在三相星形连接中，Ia + Ib + Ic = 0。

### 3.3 Park 变换（αβ → dq）

```c
void foc_park(float alpha, float beta, float theta_e,
              float *Id, float *Iq) {
    float s = foc_sin(theta_e);
    float c = foc_cos(theta_e);
    *Id =  alpha * c + beta * s;
    *Iq = -alpha * s + beta * c;
}
```

这是把静止的 αβ 投影到旋转的 dq 上。**θe = 转子电气角**，是 Park 变换的"旋转密码"——θe 错了，整个 FOC 就错了。

### 3.4 逆 Park 变换（dq → αβ）

```c
void foc_inv_park(float Ud, float Uq, float theta_e,
                  float *Ualpha, float *Ubeta) {
    float s = foc_sin(theta_e);
    float c = foc_cos(theta_e);
    *Ualpha = Ud * c - Uq * s;
    *Ubeta  = Ud * s + Uq * c;
}
```

这是 Park 的逆运算。控制器算出想要的 Ud、Uq，通过逆 Park 转回 αβ 电压，再送给 PWM 模块。

### 3.5 为什么 dq 分开控制

```
Ud → 控制转子磁场强度
      正常运行时 Ud = 0，保持磁场不变
      弱磁时 Ud < 0，削弱磁场换取更高转速

Uq → 控制转矩
      Uq > 0：正向转矩（电机加速/正转）
      Uq < 0：反向转矩（电机减速/反转）
```

**FOC 的核心思想：让 Id=0，只用 Iq 控制转矩。** 这样定子磁场始终领先转子 90°，跟直流电机电刷的几何关系一模一样。

---

## 4. SPWM 调制

### 4.1 从 αβ 电压到三相占空比

逆 Park 输出的是 αβ 电压（伏特），需要转换成 PWM 模块的三相占空比（0~100%）：

```c
void foc_sinpwm(float Ualpha, float Ubeta, float Vbus,
                float *da, float *db, float *dc) {
    float mod = 1.0f / Vbus;

    // 三相投影
    float Ua = Ualpha;
    float Ub = -0.5f * Ualpha + FOC_SQRT3_2 * Ubeta;
    float Uc = -0.5f * Ualpha - FOC_SQRT3_2 * Ubeta;

    // 归一化到占空比，50% 为零点
    *da = 0.5f + mod * Ua;
    *db = 0.5f + mod * Ub;
    *dc = 0.5f + mod * Uc;
}
```

### 4.2 占空比的含义

```
da = 50% + Ua / Vbus

Ua = 0V   → da = 50%  (中点)
Ua = +6V  → da = 100% (全高)
Ua = -6V  → da = 0%   (全低)
```

50% 占空比代表"零电压"——三相都是 50% 时，电机绕组两端没有电压差，电机不受力。

### 4.3 电压限制

SPWM 母线利用率 = 50%，即最大线性相电压 = Vbus / 2。

| Vbus | 最大相电压 | 说明 |
|------|----------|------|
| 12V | 6V | 当前平台 |
| 24V | 12V | 预留 |

超过限制后波形削顶，PWM 上限幅保护：

```c
if (*da < 0.0f) *da = 0.0f;
if (*da > 1.0f) *da = 1.0f;
```

### 4.4 PWM 硬件配置

```
TIM1 (高级定时器)
├── 中心对齐模式 (Center-Aligned Mode 1)
├── PSC = 0, ARR = 1439
├── PWM 频率 = 72MHz / (2 × 1440) = 25kHz
├── CH1 → Phase A, CH2 → Phase B, CH3 → Phase C
└── 互补输出 + 死区（通过 DRV8313 内置）
```

25kHz 是人耳听觉范围以上，电机不会有啸叫声。

---

## 5. 控制环路

### 5.1 串级结构

```
位置模式（云台常用）：
  target_angle → [位置PID] → vel_target → [速度PID] → Uq → [SPWM] → 电机
                                                          ↑
                                                    theta_e (电气角)
                                                          ↑
                                               [编码器] → shaft_angle

速度模式：
  target_vel  → [速度PID] → Uq → [SPWM] → 电机

力矩模式（电压）：
  target_Uq   → Uq → [SPWM] → 电机
```

### 5.2 位置模式（串级）

```c
static void _position_loop(FOC_Motor_t *m) {
    // 外层：位置环
    float pos_err = m->target - m->shaft_angle;
    float vel_target = foc_pid_update(&m->pid_pos, pos_err);

    // 内层：速度环
    float vel_filt = foc_lpf_update(&m->lpf_vel, m->shaft_velocity);
    float vel_err = vel_target - vel_filt;
    m->Uq = foc_pid_update(&m->pid_vel, vel_err);

    // 输出
    _set_phase_voltage(m, 0.0f, m->Uq);  // Ud=0, Uq=速度环输出
}
```

**为什么串级**：直接把角度误差送给电压（单环位置控制）性能很差。内层的速度环起到阻尼作用，像减震器一样吸收超调。

### 5.3 速度模式

```c
static void _velocity_loop(FOC_Motor_t *m) {
    float vel_filt = foc_lpf_update(&m->lpf_vel, m->shaft_velocity);
    float vel_err = m->target - vel_filt;
    m->Uq = foc_pid_update(&m->pid_vel, vel_err);
    _set_phase_voltage(m, 0.0f, m->Uq);
}
```

速度反馈经过低通滤波（Tf=20ms），滤除编码器量化噪声。

### 5.4 力矩模式（电压）

```c
static void _torque_loop(FOC_Motor_t *m) {
    float Uq = m->target;                    // target 就是 Uq
    float lim = m->pwm->voltage_limit * 0.9f; // 留 10% 余量
    if (Uq >  lim) Uq =  lim;
    if (Uq < -lim) Uq = -lim;
    _set_phase_voltage(m, 0.0f, Uq);
}
```

最简模式——直接把目标值当 q 轴电压输出。适合开环测试和简单力矩控制。

### 5.5 开环模式

```c
static void _openloop_velocity_loop(FOC_Motor_t *m) {
    // theta_e 人为自增，完全不看编码器
    m->theta_e = foc_normalize_angle(
        m->theta_e + m->pole_pairs * m->target * dt);
    _set_phase_voltage(m, 0.0f, Vbus * 0.5f);
}
```

**用途**：首次上电时验证功率级（PWM + DRV8313 + 电机绕组）是否正常，不需要编码器。如果开环能转但闭环不转 → 编码器或校准有问题。

### 5.6 主循环

```c
void foc_loop(FOC_Motor_t *m) {
    if (!m->calibrated) return;

    // 读取传感器，更新 shaft_angle / shaft_velocity / theta_e
    if (m->mode != FOC_MODE_OPENLOOP_VEL) {
        _update_sensor(m);
    }

    // 执行对应控制环
    switch (m->mode) {
        case FOC_MODE_TORQUE:          _torque_loop(m);          break;
        case FOC_MODE_VELOCITY:        _velocity_loop(m);        break;
        case FOC_MODE_POSITION:        _position_loop(m);        break;
        case FOC_MODE_OPENLOOP_VEL:    _openloop_velocity_loop(m); break;
    }
}
```

`foc_loop()` 需要以最快频率周期性调用（在 `while(1)` 中无延迟循环），内部各模块自行管理时序。

---

## 6. 传感器校准

### 6.1 为什么需要校准

编码器给出的是**机械角**（转子相对于某个物理零点的位置），但 FOC 需要的是**电气角**（转子磁场相对于 A 相绕组的位置）。校准的目的就是建立"机械角 → 电气角"的映射关系。

### 6.2 校准流程

```
Step 1: 对齐（700ms）
  给 A 相施加正向电压（θe=0, Ud=Ualign, Uq=0）
  → 转子被拉到与 A 相对齐的位置

Step 2: 记录零偏
  angle_0 = 当前编码器读数
  sensor_offset = angle_0
  → 定义这个位置为"电气角 0"

Step 3: 方向检测（300ms）
  施加 q 轴电压（θe=0, Ud=0, Uq=Ualign）
  → 磁场在 +β 方向，领先转子 90°，产生最大正向转矩
  → 转子朝正向旋转

Step 4: 判断传感器方向
  delta = angle_1 - angle_0
  if delta > 0 → sensor_dir = +1 (CCW)
  else        → sensor_dir = -1 (CW)

Step 5: 撤电压，重置 PID
  PWM 回 50%，清空积分器和滤波器
```

### 6.3 电气角换算

校准后的电气角计算：

```c
// shaft_angle = 校正后的机械角
m->shaft_angle = sensor_dir * (total_angle - sensor_offset);

// theta_e = 电气角 = 机械角 × 极对数
m->theta_e = pole_pairs * shaft_angle;
```

**极对数**：一对磁极（一个 N + 一个 S）= 电气上 360°。7 对极的电机，机械转一圈，电气转了 7 圈。所以电气角变化比机械角快 7 倍。

### 6.4 校准失败的表现

| 现象 | 原因 |
|------|------|
| 电机不转 | sensor_dir 错误，电气角方向反了 |
| 电机发热但不转/低速抖 | sensor_offset 偏差大，磁场方向不对 |
| 正转正常反转发热 | sensor_dir 正确但 offset 有小偏差 |

---

## 7. 编码器驱动

### 7.1 AS5600 简介

- 12 位磁编码器（4096 steps/rev）
- I2C 接口（7 位地址 0x36）
- 角度寄存器：0x0E（高 4 位）+ 0x0F（低 8 位）
- 单圈 0~4095，过零自动回绕

### 7.2 软件 I2C

为什么不用 STM32F1 硬件 I2C？F1 系列的硬件 I2C 有一个著名的 **BUSY 锁死 bug**——从机拉低 SDA 后，硬件 I2C 的 BUSY 标志永远无法清除，外设彻底卡死。软件 I2C 虽然慢，但绝对可靠。

```c
// ~50kHz I2C，在 72MHz 下每半周期约 72 个循环
static void _i2c_delay(void) {
    for (volatile uint32_t i = 0; i < 72; i++) {}
}
```

### 7.3 多圈累计

AS5600 只能输出单圈角度（0~360°），多圈旋转需要软件累计：

```c
#define AS5600_OVERFLOW_THRESH  3072  // 3/4 × 4096

int32_t diff = raw - raw_prev;
if (diff >  3072) full_rotations--;  // 正向过零（4095→0）
if (diff < -3072) full_rotations++;  // 反向过零（0→4095）

total_angle = full_rotations * 2π + angle_raw;
```

阈值 3072 是关键：正常角度变化不会超过半圈，超过半圈一定是发生了过零跳变。

### 7.4 速度估算

**问题**：12 位分辨率在高速采样下噪声大。如果每 0.3ms（FOC 循环频率）差分一次，速度分辨率约 5 rad/s——对于要求平稳的低速云台来说，这个台阶太大了。

**方案**：固定间隔累积法。不每帧算速度，而是累积 2ms 的角度差再算一次：

```c
vel_accum_angle += (new_total - angle_total);

if (vel_dt > 0.002f) {   // 每 2ms 算一次
    velocity = vel_accum_angle / vel_dt;
    vel_accum_angle = 0.0f;
}
```

2ms 窗口下分辨率提升到 ~0.8 rad/s，代价是速度信号有 2ms 滞后——对机械时间常数（>50ms）可忽略。

---

## 8. 模块架构

### 8.1 文件结构

```
Lib/
├── foc_driver.h           ← 统一入口（用户只需 include 这一个）
├── foc_math.h / .c        ← 数学：三角函数查表 + 坐标变换 + SPWM
├── foc_time.h / .c        ← 时间：DWT 微秒计时器
├── foc_pid.h / .c         ← 控制：PID 控制器
├── foc_lpf.h / .c         ← 滤波：一阶低通滤波器
├── foc_pwm.h / .c         ← 驱动：PWM 输出（TIM1）
├── foc_encoder.h / .c     ← 驱动：AS5600 编码器（软件 I2C）
├── foc_motor.h / .c       ← 核心：FOC 电机控制器（整合以上所有模块）
└── FOC原理与实现.md        ← 本文档
```

### 8.2 依赖关系

```
                    foc_driver.h (聚合)
                         |
        ┌────────────────┼────────────────┐
        |                |                |
    foc_math         foc_time         foc_pwm
    (无依赖)       (HAL 依赖)      (HAL TIM)
        |                |                |
        |           ┌────┴────┐           |
        |        foc_pid   foc_lpf        |
        |           |         |           |
        └───────────┼─────────┼───────────┘
                    |         |
               foc_encoder   |
                    |         |
                    └────┬────┘
                         |
                    foc_motor (整合)
```

### 8.3 各模块职责

| 模块 | 职责 | 公开 API |
|------|------|---------|
| `foc_math` | 三角函数、Clarke/Park/InvPark、SPWM | `foc_sin`, `foc_cos`, `foc_clarke`, `foc_park`, `foc_inv_park`, `foc_sinpwm`, `foc_normalize_angle` |
| `foc_time` | 微秒级时间戳 | `foc_time_init`, `foc_time_micros`, `foc_time_delay_ms` |
| `foc_pid` | 离散 PID 控制器 | `foc_pid_init`, `foc_pid_update`, `foc_pid_reset`, `foc_pid_set_gains` |
| `foc_lpf` | 一阶低通滤波器 | `foc_lpf_init`, `foc_lpf_update`, `foc_lpf_reset` |
| `foc_pwm` | PWM 输出驱动 | `foc_pwm_init`, `foc_pwm_enable`, `foc_pwm_set_duty`, `foc_pwm_set_voltage`, `foc_pwm_set_zero`, `foc_pwm_disable` |
| `foc_encoder` | AS5600 编码器 | `foc_encoder_init`, `foc_encoder_update`, `foc_encoder_get_angle`, `foc_encoder_get_total_angle`, `foc_encoder_get_velocity`, `foc_encoder_check` |
| `foc_motor` | 电机控制器 | `foc_motor_init`, `foc_init_foc`, `foc_loop`, `foc_set_mode`, `foc_set_target`, `foc_set_pid_*`, `foc_stop` |

### 8.4 设计原则

1. **硬件初始化归 CubeMX**：TIM、GPIO、ADC、时钟树的 `MX_*_Init()` 由 CubeMX 生成，本库只接收 HAL 句柄
2. **模块自治**：每个 `.c` 文件独立负责自己的状态和时序
3. **API 稳定**：移植到其他 MCU 时，只需重写 `foc_pwm`、`foc_encoder`、`foc_time` 三个硬件相关模块，算法模块（`foc_math`、`foc_pid`、`foc_lpf`、`foc_motor`）零改动

---

## 9. PID 调参指南

### 9.1 PID 参数含义

```
output = Kp × error                   ← 比例：当前误差的即时响应
       + Ki × ∫error dt              ← 积分：累计误差的修正（消静差）
       + Kd × d(error)/dt            ← 微分：误差变化率的阻尼（防超调）
```

### 9.2 调参顺序

**正确的顺序：内环 → 外环。** 永远先调速度环，速度环稳了再加位置环。

#### 速度环调参

```
1. Ki=0, Kd=0, 只调 Kp
   从小往大加，直到电机开始稳定转动
   太小：电机无力，转不动
   太大：电机振动/啸叫

2. 找到临界 Kp 后，设 Kp = 临界值 × 0.6

3. 加 Ki（消除稳态误差）
   从小（0.05）开始，观察速度能否跟上目标
   太大：低频振荡，来回摆

4. Kd 一般不需要（速度环本身惯性够大）
   如果速度过冲太多可以加一点（0.001~0.005）
```

#### 位置环调参

```
1. 速度环稳定后，加位置环

2. Kd=0, Ki=0, 只调 Kp
   给 0.1 rad 的阶跃，看位置响应
   Kp 太小：响应慢
   Kp 太大：超调振荡

3. 位置环一般不加 Ki（云台不需要绝对零静差）
   如果必须消静差，Ki 要很小（< Kp/10）
```

### 9.3 当前默认参数

```c
// 速度环：Kp=0.3, Ki=0.1, Kd=0, 输出上限=10V
foc_set_pid_vel(&motor, 0.3f, 0.1f, 0.0f);

// 位置环：Kp=35.0, Ki=2.0, Kd=0, 输出上限=20 rad/s
foc_set_pid_pos(&motor, 35.0f, 2.0f, 0.0f);
```

这些值针对 2804 云台电机 + 12V 供电，不同电机可能需要调整。

### 9.4 调参观察

通过串口输出（100ms 间隔）观察：

```
打印格式: foc:shaft_angle,angle_raw,rotations,velocity,Uq

shaft_angle:  位置响应曲线
velocity:     速度是否平滑
Uq:           控制量，正常应在 ±3V 以内
```

---

## 10. 常见问题

### Q1: 电机不转

```
1. 确认校准通过（串口应输出 "motor ready"）
2. 确认模式设置正确（foc_set_mode + foc_set_target）
3. 确认 PWM 已使能（EN 引脚高电平）
4. 用开环模式先验证功率级是否正常
```

### Q2: 电机发热但不转

```
→ 电气角不对，磁场方向与转子不匹配
   1. 检查 calibration 输出，sensor_offset 和 sensor_dir 是否合理
   2. 可能是校准失败后 sensor_dir 取了错误值
```

### Q3: 电机振动/啸叫

```
→ PID 增益太高
   1. 降低 Kp（速度环先降，位置环次之）
   2. 检查速度反馈是否波动大（编码器安装松动？）
   3. 检查 PWM 频率是否在听觉范围内（应 >20kHz）
```

### Q4: 位置保持时来回摆

```
→ 速度环积分 windup 或位置环比例太大
   1. 限制位置环输出（integral_limit）
   2. 检查速度环 Ki 是否太大
   3. 给位置环加一点 Kd（0.5~2.0）
```

### Q5: 编码器读数不动或乱跳

```
→ I2C 通信问题
   1. 检查 SDA/SCL 上拉电阻（4.7kΩ 到 3.3V）
   2. 检查磁铁与 AS5600 间距（应在 0.5~2mm）
   3. 确认 AS5600 初始化通过（"AS5600 OK"）
```

### Q6: 开环能转，闭环不行

```
→ 编码器或校准问题
   1. 开环不依赖编码器，闭环依赖
   2. 检查校准过程中的串口输出
   3. 手动转电机，看串口打印的角度是否连续变化
```

---

## 附录 A: 关键常量

| 常量 | 值 | 含义 |
|------|-----|------|
| `FOC_PI` | 3.14159 | π |
| `FOC_2PI` | 6.28318 | 2π |
| `FOC_PI_2` | 1.57080 | π/2 |
| `FOC_SQRT3` | 1.73205 | √3 |
| `FOC_SQRT3_2` | 0.86603 | √3/2 |
| `FOC_1_SQRT3` | 0.57735 | 1/√3 |

## 附录 B: 模式速查表

| 模式 | 枚举值 | target 含义 | 单位 |
|------|--------|------------|------|
| 力矩（电压） | `FOC_MODE_TORQUE` | Uq 电压 | V |
| 速度 | `FOC_MODE_VELOCITY` | 机械角速度 | rad/s |
| 位置 | `FOC_MODE_POSITION` | 机械角度 | rad |
| 开环速度 | `FOC_MODE_OPENLOOP_VEL` | 机械角速度 | rad/s |


---

## 附录 C: 移植到 MSPM0G3507 优化指南

MSPM0G3507 和 STM32F103 关键差异：

| | STM32F103C8T6 | MSPM0G3507 |
|---|---|---|
| 内核 | Cortex-M3 @ 72MHz | Cortex-M0+ @ 80MHz |
| FPU | 无 | 无 |
| DWT | ✅ 有 | ❌ M0+ 没有 |
| 硬件 I2C | ❌ 有 BUSY 锁死 bug | ✅ 可靠 |
| 三角函数 | 软件（LUT 或 libm） | **硬件 CORDIC** |
| 定点加速 | 无 | **MATHACL**（除法/乘法/SQRT） |
| 高级定时器 | TIM1 | TIMA0（死区更灵活） |
| 比较器 | 无 | 3 个（可做硬件过流保护） |

---

### C.1 移植模块分类

| 模块 | 类别 | 改动量 | 策略 |
|------|------|--------|------|
| `foc_math.h/c` | **零改动** | 0 行 | 纯算法，直接复用（可选 CORDIC 升级） |
| `foc_pid.h/c` | **零改动** | 0 行 | 纯算法，等 foc_time 移植后自动可用（可选 IQmath 升级） |
| `foc_lpf.h/c` | **零改动** | 0 行 | 纯算法，等 foc_time 移植后自动可用 |
| `foc_motor.h/c` | **小幅改** | 删死代码 | 去掉电流模式路径 |
| `foc_driver.h` | **小幅改** | 更新 include | 移除 foc_current_sense |
| `foc_time.h/c` | **完全重写** | DWT → TIMG6 | 实现全换，API 不变 |
| `foc_pwm.h/c` | **完全重写** | TIM1 → TIMA0 | HAL → DriverLib |
| `foc_encoder.h/c` | **重写** | 软件 I2C → 硬件 I2C | GPIO 宏 + 延时 → DriverLib I2C API |

---

### C.2 优化 1：硬件 I2C 替代软件 I2C（优先级最高）

当前 STM32 软件 I2C 每次读 AS5600 约 200µs，是 FOC 循环的最大瓶颈。

MSPM0 硬件 I2C 没有 F1 的 BUSY bug，直接上 **400kHz 或 1MHz**：

```
原来：软件 I2C，每次角度读取 ~200µs
现在：硬件 I2C @ 400kHz，~50µs → 快了 4 倍
      硬件 I2C @ 1MHz，  ~25µs → 快了 8 倍
```

SysConfig 里配 I2C0，选 Fast Mode (400kHz) 或 Fast Plus (1MHz)。AS5600 支持到 1MHz。

`foc_encoder.c` 改动：

- 删掉所有 `_sw_i2c_*` 函数
- `_as5600_read_reg` → 用 `DL_I2C_transferBlocking()` 或 `DL_I2C_startControllerTransfer()`

```c
// 替换示例：用 MSPM0 DriverLib 硬件 I2C 读 AS5600
static int32_t _as5600_read_reg(const FOC_Encoder_t *enc,
                                 uint8_t reg, uint8_t *buf, uint8_t len) {
    DL_I2C_ControllerTransmitBlocking(
        enc->i2c_inst, enc->i2c_addr << 1, &reg, 1);
    DL_I2C_ControllerReceiveBlocking(
        enc->i2c_inst, enc->i2c_addr << 1, buf, len);
    return 0;
}
```

---

### C.3 优化 2：MATHACL CORDIC 替代 256 点 LUT

MSPM0G3507 内置 **MATHACL**（Math Accelerator），包含 CORDIC 协处理器，在硬件里并行算 sin + cos：

| | 256 点 LUT（STM32） | CORDIC（MSPM0） |
|---|---|---|
| Flash 占用 | 1024 字节 | 0 |
| 精度 | ~0.006 | ~2×10⁻⁹ (q1.31) |
| sin+cos 耗时 | 2 次查表，~10 cycles | 1 次硬件操作，~24 cycles |
| 额外收益 | 无 | sin + cos 同时出结果 |

**Park 和 InvPark 各需要一次 sin + cos**。原来调两次查表 → 现在一次 CORDIC 同时出两个结果。整个 FOC 循环省 4 次函数调用。

```c
// MSPM0 CORDIC 实现（q1.31 定点格式）
// 输入角度：0~2π 映射到 0~0xFFFFFFFF
void foc_sincos(float angle, float *s, float *c) {
    int32_t angle_q31 = (int32_t)(angle * (2147483648.0f / FOC_PI));
    DL_MATHACL_startSinCosFixedPoint(MATHACL, angle_q31);
    while (DL_MATHACL_isBusy(MATHACL));
    int32_t sin_q31 = DL_MATHACL_getSinResult(MATHACL);
    int32_t cos_q31 = DL_MATHACL_getCosResult(MATHACL);
    *s = (float)sin_q31 / 2147483648.0f;
    *c = (float)cos_q31 / 2147483648.0f;
}

// 改写 Park 变换，一次 CORDIC 同时拿 sin+cos
void foc_park(float alpha, float beta, float theta_e,
              float *Id, float *Iq) {
    float s, c;
    foc_sincos(theta_e, &s, &c);
    *Id =  alpha * c + beta * s;
    *Iq = -alpha * s + beta * c;
}

// 改写 InvPark，同样一次 CORDIC
void foc_inv_park(float Ud, float Uq, float theta_e,
                  float *Ualpha, float *Ubeta) {
    float s, c;
    foc_sincos(theta_e, &s, &c);
    *Ualpha = Ud * c - Uq * s;
    *Ubeta  = Ud * s + Uq * c;
}
```

**CORDIC 也是轮询等待（busy-wait），一次约 24 个时钟周期 @ 80MHz ≈ 0.3µs，在 25kHz FOC 循环频率下完全可忽略。**

---

### C.4 优化 3：IQmath 定点化（可选，CPU 占用大幅降低）

M0+ 没有 FPU，所有 `float` 运算是软件模拟的。`_iq` 是 TI IQmath 库的 32 位定点类型（Q24 格式），运算走 **MATHACL 硬件乘法器 + 硬件除法器**，比软件浮点快 5~10 倍。

```c
// 浮点版（软件模拟，每行 ~50-100 cycles）：
float error = target - feedback;
float P = Kp * error;
integral += Ki * error * dt;
float output = P + integral;

// IQmath 版（硬件加速，每行 ~5-10 cycles）：
_iq error = _IQsub(target, feedback);
_iq P = _IQmpy(Kp, error);
integral = _IQadd(integral, _IQmpy(_IQmpy(Ki, error), dt));
_iq output = _IQadd(P, integral);
```

**建议策略：先 float 跑通，再逐步切 IQmath。**

移植顺序（按收益排序）：

1. `foc_math` → IQmath（**最大收益**，Clarke/Park/SPWM 全是乘加，但最复杂）
2. `foc_pid` → IQmath（收益中等，就几个乘加）
3. `foc_lpf` → IQmath（收益小，就一次乘加）
4. `foc_motor` → 接口保持 float 或全切 IQ

MSPM0-SDK 自带 IQmath 库（`ti/iqmath/`），直接 `#include "IQmathLib.h"`。

**IQmath 格式选择**：

| 格式 | 范围 | 精度 | 适用场景 |
|------|------|------|---------|
| Q24 (GLOBAL_Q=24) | ±128 | 6×10⁻⁸ | 角度（±2π~6.28）、三角函数 |
| Q20 (GLOBAL_Q=20) | ±2048 | 9.5×10⁻⁷ | 速度（±100 rad/s）、PID 输出 |
| Q16 (GLOBAL_Q=16) | ±32768 | 1.5×10⁻⁵ | 电压（±12V）、大范围量 |

建议用 **Q24**（TI 默认），范围和精度都适合 FOC。

---

### C.5 优化 4：TIMG6 替代 DWT（必须改）

M0+ 没有 DWT，`foc_time_micros()` 需要换实现。用 **TIMG6**（32-bit 通用定时器）：

```
SysConfig 配置：
  - TIMG6, 80MHz 时钟源
  - 预分频 80 → 1MHz 计数 → 1 count = 1µs
  - 32-bit 计数器，溢出周期 = 2^32 / 1MHz ≈ 71 分钟（足够用）
```

```c
// foc_time.c — MSPM0 实现
#include "ti_msp_dl_config.h"  // SysConfig 生成

void foc_time_init(void) {
    // TIMG6 已在 SysConfig 中初始化
}

uint32_t foc_time_micros(void) {
    return DL_TimerG_getCounterValue(TIMG6);  // 1 count = 1µs
}

void foc_time_delay_ms(uint32_t ms) {
    // 简单忙等（校准流程用，不需要高精度）
    uint32_t start = foc_time_micros();
    while ((foc_time_micros() - start) < ms * 1000UL) {}
}
```

**`foc_time.h` API 不变，只改 `foc_time.c` 实现。**

---

### C.6 优化 5：TIMA0 互补 PWM + 硬件死区

TIMA0 直接输出 6 路互补 PWM，**死区插入是硬件自动的**：

```
SysConfig 配置 TIMA0：
  - 中心对齐模式 (Up-Down)
  - 频率 25kHz：80MHz / 2 / 1600 = 25kHz（ARR = 1600-1 = 1599）
  - 死区时间：~300ns（从 TIMA0 Dead Band 选项卡配置）
  - CH0/CH0N → AT8313 INHA/INLA
  - CH1/CH1N → AT8313 INHB/INLB
  - CH2/CH2N → AT8313 INHC/INLC
```

`foc_pwm.c` 改动对照：

| STM32 HAL | MSPM0 DriverLib |
|---|---|
| `HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1)` | `DL_TimerA_startCounter(TIMA0)` （一次性启动全部通道） |
| `__HAL_TIM_SET_COMPARE(&htim1, CH1, val)` | `DL_TimerA_setCaptureCompareValue(TIMA0, val, DL_TIMER_CC_0)` |
| `HAL_GPIO_WritePin(port, pin, SET)` | `DL_GPIO_setPins(port, pin)` |
| `HAL_GPIO_WritePin(port, pin, RESET)` | `DL_GPIO_clearPins(port, pin)` |

**占空比计算逻辑完全不变**——`foc_sinpwm()` 算出的 `da/db/dc` 仍然是 0~1 的浮点数，乘以 ARR 后写入比较寄存器。

---

### C.7 优化 6：硬件比较器过流保护（零代码，纯硬件）

MSPM0G3507 有 3 个高速比较器（**32ns 响应**）。虽然 Rev B 不做电流采样，但可以用比较器做**硬件过流保护**：

```
原理：
  AT8313 COMPP 引脚（电流和输出）
  → 电阻分压后接 MSPM0 比较器输入
  → 比较器输出路由到 TIMA0 FLT（Fault）引脚
  → 过流时硬件自动关断 PWM，一个 CPU 周期都不需要
```

这在 SysConfig 里全搞定，不需要写一行代码：
1. 配置 COMP0，阈值 ~1.5A（根据分压电阻算）
2. COMP0 输出路由到 TIMA0 Fault 输入
3. TIMA0 Fault 配置为 Cycle-by-Cycle 或 One-Shot 模式

---

### C.8 移植优先级总结

| 优先级 | 模块 | 工作 | 收益 |
|--------|------|------|------|
| **P0 必须** | `foc_time` | DWT → TIMG6 | 不改成不了 |
| **P0 必须** | `foc_pwm` | TIM1 → TIMA0 | 不改成不了 |
| **P1 强烈建议** | `foc_encoder` | 软件 I2C → 硬件 I2C | 速度 4-8x，CPU 占用大降 |
| **P2 推荐** | `foc_math` sin/cos | LUT → MATHACL CORDIC | 精度提升，省 1KB Flash |
| **P3 可选** | `foc_math` + `foc_pid` | float → IQmath | 速度 5-10x，改动量大 |
| **P4 锦上添花** | 比较器过流保护 | SysConfig 配置 | 硬件安全网 |

---

### C.9 开发环境搭建

| 工具 | 用途 |
|------|------|
| **CCS Theia** | IDE（免费无限制，支持 Windows/Linux/Mac） |
| **SysConfig 1.21+** | Pin Mux + 时钟树 + 外设配置，生成 `ti_msp_dl_config.c/h` |
| **MSPM0-SDK 2.09+** | DriverLib + IQmath + 例程 |
| **XDS110** | 调试/编程（LP-MSPM0G3507 LaunchPad 自带，可掰开独立用） |
| **TI Arm-Clang** | 编译器（CCS 内嵌） |

### C.10 从 Keil/MDK 迁移注意事项

| STM32 习惯 | MSPM0 对应 |
|---|---|
| HAL API（`HAL_*`） | DriverLib API（`DL_*`） |
| `MX_*_Init()` 在 main.c | `SYSCFG_DL_init()` 在 `ti_msp_dl_config.c`（SysConfig 生成） |
| `TIM_HandleTypeDef` 句柄 | 无句柄，直接操作外设寄存器 |
| `SystemCoreClock` 全局变量 | `DL_SYSCTL_getClockFreq()` 或 SysConfig 自动定义 |
| CubeMX 生成 `main.c` 框架 | SysConfig 生成初始化代码，main.c 自己写 |
| `printf` 重定向 `_write()` | TI Clang 用 `fputc()` / `CIO` 或直接操作 UART |
| `__disable_irq()` / `__enable_irq()` | CMSIS 通用，不变 |

---

### C.11 移植后的主循环示例

```c
#include "ti_msp_dl_config.h"  // SysConfig 生成
#include "foc_driver.h"

static FOC_PWM_t     g_pwm;
static FOC_Encoder_t g_encoder;
static FOC_Motor_t   g_motor;

int main(void) {
    SYSCFG_DL_init();  // SysConfig 生成的初始化（时钟/PinMux/外设）

    // 统一入口
    foc_time_init();

    // PWM：绑定 TIMA0
    foc_pwm_init(&g_pwm, TIMA0, GPIOA, DL_GPIO_PIN_11, 12.0f);

    // 编码器：硬件 I2C0
    foc_encoder_init(&g_encoder, I2C0, 0x36, 4096);

    // 电机控制器
    foc_motor_init(&g_motor, 7, &g_pwm, &g_encoder, NULL);
    foc_init_foc(&g_motor);

    // 进入速度模式
    foc_set_mode(&g_motor, FOC_MODE_VELOCITY);
    foc_set_target(&g_motor, 10.0f);

    while (1) {
        foc_loop(&g_motor);  // 核心——以最快频率调用
    }
}
```

**核心要点**：`foc_loop()` 是无阻塞的高速函数，必须放在 `while(1)` 中无延迟不断调用。所有时序（PID 积分、LPF 滤波、速度估算）都靠 `foc_time_micros()` 内部管理。
