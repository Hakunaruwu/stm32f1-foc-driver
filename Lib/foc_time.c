/**
 * ============================================================
 *  foc_time.c — DWT 微秒计时器实现
 * ============================================================
 *
 * 依赖：foc_time.h, stm32f1xx_hal.h
 *
 * STM32F103 @ 72MHz:
 *   1 个 DWT tick = 1/72 µs
 *   微秒 = CYCCNT / 72
 * ============================================================
 */

#include "foc_time.h"
#include "stm32f1xx_hal.h"

void foc_time_init(void)
{
    /*
     * Cortex-M3 的 DWT->CYCCNT 可提供比 SysTick 更细的时间分辨率，
     * 整个控制库都依赖它做微秒级 dt 计算。
     */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t foc_time_micros(void)
{
    /* 72MHz: 1 tick = 1/72 µs, 除以 72 得到微秒 */
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

void foc_time_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

void foc_time_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);

    /*
     * 忙等延时简单直接，但会阻塞控制循环。
     * 这里只建议在对齐、校准这类短时初始化阶段使用。
     */
    while ((DWT->CYCCNT - start) < ticks) {
        /* busy wait */
    }
}
