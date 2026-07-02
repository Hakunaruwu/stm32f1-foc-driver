/**
 * ============================================================
 *  foc_current_sense.c — 两相电流采样实现（CubeMX 句柄模式）
 * ============================================================
 *
 * 依赖：foc_current_sense.h, foc_time.h
 *
 * 设计要点：
 *   - 不调用 __HAL_RCC_*_CLK_ENABLE()，时钟由 CubeMX 管理。
 *   - 不调用 HAL_GPIO_Init() 配置 ADC 引脚，由 CubeMX 管理。
 *   - 不调用 HAL_ADC_Init() / HAL_ADCEx_Calibration_Start()，
 *     由 CubeMX 管理。
 *   - 使用阻塞轮询方式读取 ADC（HAL_ADC_Start + PollForConversion）。
 *     优点是简单可靠，缺点是采样相位与 PWM 不同步。
 * ============================================================
 */

#include "foc_current_sense.h"
#include "foc_time.h"

/* ========================================================================
 *  内部辅助函数
 * ======================================================================== */

/**
 * @brief 读取单通道 ADC 原始值（阻塞轮询）
 *
 * @param hadc    ADC 句柄指针
 * @param channel ADC 通道号
 * @return ADC 原始值（12bit: 0~4095）
 */
static uint32_t _adc_read_channel(ADC_HandleTypeDef *hadc, uint32_t channel)
{
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel      = channel;
    ch.Rank         = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_28CYCLES_5;
    HAL_ADC_ConfigChannel(hadc, &ch);

    HAL_ADC_Start(hadc);
    HAL_ADC_PollForConversion(hadc, 2);
    uint32_t val = HAL_ADC_GetValue(hadc);
    HAL_ADC_Stop(hadc);
    return val;
}

/**
 * @brief 将 ADC 原始值转换为电流（A）
 *
 * I = (Vadc - Voffset) / (shunt * gain)
 * Vadc = raw * (vref / 4096)
 *
 * @param vref       ADC 参考电压（V）
 * @param shunt_ohm  采样电阻（Ω）
 * @param gain       运放增益
 * @param raw        ADC 原始值
 * @param offset_v   零点偏置电压（V）
 * @return 电流值（A）
 */
static float _adc_to_current(float vref, float shunt_ohm, float gain,
                              uint32_t raw, float offset_v)
{
    float v = (float)raw * (vref / 4096.0f);
    return (v - offset_v) / (shunt_ohm * gain);
}

/* ========================================================================
 *  公开接口
 * ======================================================================== */

void foc_cs_init(FOC_CurrentSense_t *cs,
                 ADC_HandleTypeDef *hadc,
                 uint32_t ch_a, uint32_t ch_b,
                 float vref, float shunt_ohm, float gain)
{
    cs->hadc      = hadc;
    cs->ch_a      = ch_a;
    cs->ch_b      = ch_b;
    cs->vref      = vref;
    cs->shunt_ohm = shunt_ohm;
    cs->gain      = gain;

    /* 默认零点偏置为 Vref/2（假设运放将 0A 映射到中点电压） */
    cs->offset_a  = vref / 2.0f;
    cs->offset_b  = vref / 2.0f;

    cs->Ia         = 0.0f;
    cs->Ib         = 0.0f;
    cs->Ic         = 0.0f;
    cs->initialized = 0;

    /*
     * 验证 ADC 句柄是否有效（Instance 非空即认为 CubeMX 已初始化）
     * 不做硬件初始化，只做软件级校验。
     */
    if (hadc != NULL && hadc->Instance != NULL) {
        cs->initialized = 1;
    }
}

void foc_cs_calibrate(FOC_CurrentSense_t *cs, uint32_t samples)
{
    if (!cs->initialized || samples == 0) return;

    /*
     * 采多个点求均值，降低 ADC 噪声和运放零漂瞬时抖动的影响。
     * 电机静止、PWM 未使能时调用。
     */
    uint32_t sum_a = 0, sum_b = 0;
    for (uint32_t i = 0; i < samples; i++) {
        sum_a += _adc_read_channel(cs->hadc, cs->ch_a);
        sum_b += _adc_read_channel(cs->hadc, cs->ch_b);
        foc_time_delay_us(100);
    }

    cs->offset_a = (float)(sum_a / samples) * (cs->vref / 4096.0f);
    cs->offset_b = (float)(sum_b / samples) * (cs->vref / 4096.0f);
}

void foc_cs_update(FOC_CurrentSense_t *cs)
{
    if (!cs->initialized) return;

    /*
     * 当前版本使用阻塞轮询 ADC。
     * 优点是实现简单、调试直观；
     * 缺点是采样相位与 PWM 不同步，可能引入少量测量噪声。
     * 后续可升级为注入组同步采样以获得更高精度。
     */
    uint32_t raw_a = _adc_read_channel(cs->hadc, cs->ch_a);
    uint32_t raw_b = _adc_read_channel(cs->hadc, cs->ch_b);

    cs->Ia = _adc_to_current(cs->vref, cs->shunt_ohm, cs->gain,
                              raw_a, cs->offset_a);
    cs->Ib = _adc_to_current(cs->vref, cs->shunt_ohm, cs->gain,
                              raw_b, cs->offset_b);

    /* 第三相由基尔霍夫电流定律重建 */
    cs->Ic = -cs->Ia - cs->Ib;
}
