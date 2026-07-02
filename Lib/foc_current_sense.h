/**
 * ============================================================
 *  foc_current_sense.h — 两相内联电流采样（配合 CubeMX ADC）
 * ============================================================
 *
 * 设计原则：
 *   - 本模块**不进行任何硬件初始化**，ADC/GPIO/时钟配置全部由 CubeMX 完成。
 *   - 仅接收 CubeMX 生成的 ADC 句柄指针和通道号。
 *   - 通过阻塞轮询方式读取 ADC，简单直接。
 *
 * 电流计算公式：
 *   I = (Vadc - Voffset) / (shunt_ohm * gain)
 *
 * 其中：
 *   Vadc = ADC_raw * (vref / 4096)    — for 12-bit ADC
 *   Voffset                          — 零点偏置电压（由校准确定）
 *
 * CubeMX 配置要求：
 *   - ADC1: 独立模式，软件触发，12bit 右对齐
 *   - 通道: IN0=A相电流(PA0)，IN1=B相电流(PA1)
 *   - GPIO: PA0/PA1 为 Analog 模式
 *
 * 依赖：stm32f1xx_hal.h, stm32f1xx_hal_adc.h, foc_time.h, <stdint.h>
 * ============================================================
 */

#ifndef FOC_CURRENT_SENSE_H
#define FOC_CURRENT_SENSE_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_adc.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 电流采样结构体
 */
typedef struct {
    ADC_HandleTypeDef *hadc;    /**< CubeMX 生成的 ADC 句柄指针 */
    uint32_t           ch_a;    /**< A 相 ADC 通道号（如 ADC_CHANNEL_0）*/
    uint32_t           ch_b;    /**< B 相 ADC 通道号（如 ADC_CHANNEL_1）*/

    float    vref;              /**< ADC 参考电压（V），通常 3.3V */
    float    shunt_ohm;         /**< 采样电阻值（Ω），如 0.01 */
    float    gain;              /**< 运放增益倍数，如 50.0 */

    float    offset_a;          /**< A 相零点电压偏置（V）*/
    float    offset_b;          /**< B 相零点电压偏置（V）*/

    float    Ia;                /**< A 相电流（A）*/
    float    Ib;                /**< B 相电流（A）*/
    float    Ic;                /**< C 相电流（A，由 Ic = -Ia - Ib 重建）*/

    uint8_t  initialized;       /**< 初始化成功标志 */
} FOC_CurrentSense_t;

/**
 * @brief 初始化电流采样模块
 *
 * @param cs         电流采样对象指针
 * @param hadc       CubeMX 生成的 ADC 句柄指针（如 &hadc1）
 * @param ch_a       A 相 ADC 通道号（如 ADC_CHANNEL_0）
 * @param ch_b       B 相 ADC 通道号（如 ADC_CHANNEL_1）
 * @param vref       ADC 参考电压（V），通常 3.3V
 * @param shunt_ohm  采样电阻值（Ω），如 0.01f (10mΩ)
 * @param gain       运放增益倍数，如 50.0f
 *
 * @note CubeMX 必须已完成 ADC/GPIO 初始化。
 *       默认 offset 设为 vref/2（假设运放中点偏置）。
 *       调用 foc_cs_calibrate() 可获取更精确的零点偏置。
 */
void foc_cs_init(FOC_CurrentSense_t *cs,
                 ADC_HandleTypeDef *hadc,
                 uint32_t ch_a, uint32_t ch_b,
                 float vref, float shunt_ohm, float gain);

/**
 * @brief 零点校准
 *
 * 电机不通电时调用，采集多次 ADC 读数取均值作为零点偏置电压。
 * 建议在 PWM 禁用状态下调用，确保电机无电流。
 *
 * @param cs      电流采样对象指针
 * @param samples 校准采样次数（建议 128~256）
 *
 * @note 若跳过校准，Ia/Ib 会带有明显直流偏置。
 */
void foc_cs_calibrate(FOC_CurrentSense_t *cs, uint32_t samples);

/**
 * @brief 读取三相电流
 *
 * 通过阻塞轮询依次采样 A、B 两相 ADC 值，转换为电流。
 * C 相由 Ic = -Ia - Ib 自动计算。
 * 结果存入 cs->Ia, cs->Ib, cs->Ic。
 *
 * @param cs 电流采样对象指针
 */
void foc_cs_update(FOC_CurrentSense_t *cs);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CURRENT_SENSE_H */
