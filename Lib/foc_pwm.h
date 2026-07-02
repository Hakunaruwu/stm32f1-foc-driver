/**
 * ============================================================
 *  foc_pwm.h — PWM 驱动（配合 CubeMX 生成的 TIM 句柄）
 * ============================================================
 *
 * 设计原则：
 *   - 本模块**不进行任何硬件初始化**，TIM/GPIO/时钟配置全部由 CubeMX 完成。
 *   - 仅接收 CubeMX 生成的 TIM 句柄指针和 EN 引脚信息。
 *   - 通过 foc_pwm_init() 绑定句柄，通过 foc_pwm_enable() 启动输出。
 *
 * CubeMX 配置要求：
 *   - TIM1: Center-Aligned Mode1, PSC=0, ARR=1439, CH1/2/3 PWM1 输出
 *   - EN 引脚: 任意 GPIO Output PP，初始 Low
 *
 * 依赖：stm32f1xx_hal.h, stm32f1xx_hal_tim.h, <stdint.h>
 * ============================================================
 */

#ifndef FOC_PWM_H
#define FOC_PWM_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PWM 驱动结构体
 *
 * 所有硬件句柄由 CubeMX 初始化后传入，本模块不持有外设所有权。
 */
typedef struct {
    TIM_HandleTypeDef *htim;        /**< CubeMX 生成的 TIM 句柄指针 */
    GPIO_TypeDef      *en_port;     /**< EN 使能引脚所在 GPIO 端口 */
    uint16_t           en_pin;      /**< EN 使能引脚编号 */
    float              vbus;        /**< 母线电压（V）*/
    float              voltage_limit; /**< 输出电压限幅（V），默认 = vbus */
    uint16_t           pwm_period;  /**< PWM 周期（ARR 值），用于占空比计算 */
    uint8_t            enabled;     /**< 使能标志 */
} FOC_PWM_t;

/**
 * @brief 初始化 PWM 驱动（绑定句柄，不启动输出）
 *
 * @param pwm     PWM 驱动对象指针
 * @param htim    CubeMX 生成的 TIM 句柄指针（如 &htim1）
 * @param en_port EN 引脚所在 GPIO 端口（如 GPIOA）
 * @param en_pin  EN 引脚编号（如 GPIO_PIN_11）
 * @param vbus    母线电压（V），如 12.0f
 *
 * @note CubeMX 必须已完成 TIM/GPIO 初始化。
 *       本函数仅存储句柄和参数，不修改任何寄存器。
 */
void foc_pwm_init(FOC_PWM_t *pwm,
                  TIM_HandleTypeDef *htim,
                  GPIO_TypeDef *en_port, uint16_t en_pin,
                  float vbus);

/**
 * @brief 使能电机输出
 *
 * 依次执行：
 *   1. 拉高 EN 引脚
 *   2. 调用 HAL_TIM_PWM_Start() 启动三路 PWM 通道
 *   3. 将 CCR 设置为 50% 占空比（零矢量）
 *
 * @param pwm PWM 驱动对象指针
 */
void foc_pwm_enable(FOC_PWM_t *pwm);

/**
 * @brief 禁用电机输出
 *
 * 依次执行：
 *   1. 拉低 EN 引脚
 *   2. 清零三路 CCR 寄存器
 *   3. 调用 HAL_TIM_PWM_Stop() 停止 PWM
 *
 * @param pwm PWM 驱动对象指针
 */
void foc_pwm_disable(FOC_PWM_t *pwm);

/**
 * @brief 设置三路占空比
 *
 * @param pwm PWM 驱动对象指针
 * @param da  A 相占空比 [0, 1]
 * @param db  B 相占空比 [0, 1]
 * @param dc  C 相占空比 [0, 1]
 *
 * @note 这是底层接口，直接写入 CCR 寄存器。
 *       上层 FOC 更常用 foc_pwm_set_voltage()。
 */
void foc_pwm_set_duty(FOC_PWM_t *pwm, float da, float db, float dc);

/**
 * @brief 根据三相电压设置 PWM（自动归一化到母线电压）
 *
 * @param pwm PWM 驱动对象指针
 * @param Ua  A 相电压（V，相对中心点）
 * @param Ub  B 相电压（V，相对中心点）
 * @param Uc  C 相电压（V，相对中心点）
 *
 * @note 内部自动限幅到 voltage_limit，然后映射到 [0, 1] 占空比。
 */
void foc_pwm_set_voltage(FOC_PWM_t *pwm,
                         float Ua, float Ub, float Uc);

/**
 * @brief 强制三路输出回到 50% 占空比（零矢量状态）
 *
 * 这不是完全关断 PWM，而是让三相电压回到中心点。
 * 常用于对齐过程结束后撤掉激励。
 *
 * @param pwm PWM 驱动对象指针
 */
void foc_pwm_set_zero(FOC_PWM_t *pwm);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PWM_H */
