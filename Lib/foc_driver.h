/**
 * ============================================================
 *  foc_driver.h — STM32 FOC 电机驱动库（统一入口）
 * ============================================================
 *
 * 这是整个 FOC 驱动库的唯一对外暴露头文件。
 * 用户只需 #include "foc_driver.h" 即可使用全部功能。
 *
 * 子模块（按依赖顺序排列）：
 *   1. foc_math.h          — 数学常量、三角函数、坐标变换、SPWM
 *   2. foc_time.h          — DWT 微秒计时器
 *   3. foc_pid.h           — PID 控制器
 *   4. foc_lpf.h           — 低通滤波器
 *   5. foc_pwm.h           — PWM 驱动（配合 CubeMX TIM 句柄）
 *   6. foc_encoder.h       — AS5600 编码器（软件 I2C）
 *   7. foc_current_sense.h — 电流采样（配合 CubeMX ADC 句柄）
 *   8. foc_motor.h         — FOC 电机控制器（整合所有模块）
 *
 * 设计原则：
 *   - 所有硬件初始化由 CubeMX 完成，本库只接收 HAL 句柄
 *   - 正常的 .h 声明 + .c 实现结构，不是 header-only
 *   - 所有公开 API 使用 foc_ 前缀，类型名使用 FOC_ 前缀
 *   - AS5600 使用软件模拟 I2C（避开 STM32F1 硬件 I2C BUSY 锁死 bug）
 *
 * 依赖：
 *   - STM32F1 HAL 库（stm32f1xx_hal.h）
 *   - CubeMX 生成的初始化代码
 *   - stdint.h, stddef.h, math.h
 *
 * 使用方法：
 *   1. 在 CubeMX 中配置好 TIM1(PWM)、ADC1(电流)、GPIO(EN引脚、I2C引脚)
 *   2. 生成代码，将 Lib/ 目录下所有 .h 和 .c 文件添加到工程
 *   3. 在 main.c 中 #include "foc_driver.h"
 *   4. 按 main_example.c 中的顺序调用初始化函数
 *
 * 硬件平台：STM32F103C8T6 (72MHz)
 * 电机驱动：DRV8313
 * 编码器：  AS5600 (12位磁编码器)
 * ============================================================
 */

#ifndef FOC_DRIVER_H
#define FOC_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 模块 1: 数学常量与坐标变换（无依赖）---- */
#include "foc_math.h"

/* ---- 模块 2: 微秒计时器（依赖 stm32f1xx_hal.h）---- */
#include "foc_time.h"

/* ---- 模块 3: PID 控制器（依赖 foc_time.h）---- */
#include "foc_pid.h"

/* ---- 模块 4: 低通滤波器（依赖 foc_time.h）---- */
#include "foc_lpf.h"

/* ---- 模块 5: PWM 驱动（依赖 stm32f1xx_hal_tim.h）---- */
#include "foc_pwm.h"

/* ---- 模块 6: 编码器（依赖 stm32f1xx_hal.h, foc_time.h, foc_math.h）---- */
#include "foc_encoder.h"

/* ---- 模块 7: 电流采样（依赖 stm32f1xx_hal_adc.h, foc_time.h）---- */
#include "foc_current_sense.h"

/* ---- 模块 8: FOC 电机控制器（依赖以上全部）---- */
#include "foc_motor.h"

#ifdef __cplusplus
}
#endif

#endif /* FOC_DRIVER_H */
