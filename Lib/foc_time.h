/**
 * ============================================================
 *  foc_time.h — 基于 DWT 的微秒级时间戳
 * ============================================================
 *
 * 使用 Cortex-M3 的 DWT->CYCCNT 提供微秒级计时，
 * 精度远高于 HAL_GetTick()（1ms 分辨率）。
 *
 * 依赖：<stdint.h>, stm32f1xx_hal.h（仅用于 SystemCoreClock）
 *
 * 使用前必须在 main() 中 HAL_Init() 之后立即调用 foc_time_init()。
 *
 * 注意：72MHz 下约 71 分钟后 micros() 计数器溢出回绕，
 *       本库所有依赖 foc_time_micros() 的模块都已处理回绕情况。
 * ============================================================
 */

#ifndef FOC_TIME_H
#define FOC_TIME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 启用 DWT 周期计数器
 *
 * 必须在 main() 中 HAL_Init() 之后、使用任何计时功能之前调用。
 * 若芯片或调试环境关闭了 DWT，此函数将无效。
 */
void foc_time_init(void);

/**
 * @brief 返回自 foc_time_init() 以来经过的微秒数
 * @return 微秒计数值（约 71 分钟后溢出回绕到 0）
 */
uint32_t foc_time_micros(void);

/**
 * @brief 阻塞延时（毫秒），基于 HAL_Delay
 * @param ms 延时毫秒数
 */
void foc_time_delay_ms(uint32_t ms);

/**
 * @brief 阻塞延时（微秒），基于 DWT 忙等
 * @param us 延时微秒数
 *
 * @note 此函数会阻塞 CPU，仅在初始化/校准等短时操作中使用。
 *       不要在控制循环中调用长时间延时。
 */
void foc_time_delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* FOC_TIME_H */
