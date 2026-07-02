/**
 * ============================================================
 *  foc_pwm.c — PWM 驱动实现（CubeMX 句柄模式）
 * ============================================================
 *
 * 依赖：foc_pwm.h
 *
 * 设计要点：
 *   - 不调用 __HAL_RCC_*_CLK_ENABLE()，时钟由 CubeMX 管理。
 *   - 不调用 HAL_GPIO_Init() 配置 PWM/EN 引脚，由 CubeMX 管理。
 *   - 不调用 HAL_TIM_PWM_Init() / HAL_TIM_Base_Init()，由 CubeMX 管理。
 *   - 仅通过 HAL_TIM_PWM_Start/Stop 控制启停。
 *   - 直接写 TIMx->CCRx 寄存器设占空比（避免 HAL 层开销）。
 * ============================================================
 */

#include "foc_pwm.h"

void foc_pwm_init(FOC_PWM_t *pwm,
                  TIM_HandleTypeDef *htim,
                  GPIO_TypeDef *en_port, uint16_t en_pin,
                  float vbus)
{
    pwm->htim          = htim;
    pwm->en_port       = en_port;
    pwm->en_pin        = en_pin;
    pwm->vbus          = vbus;
    pwm->voltage_limit = vbus;       /* 默认不限幅电压 */
    pwm->pwm_period    = htim->Init.Period;  /* 从 CubeMX 配置中获取 ARR */
    pwm->enabled       = 0;

    /* 确保初始状态为低电平（CubeMX 应已经配置初始 Low） */
    HAL_GPIO_WritePin(en_port, en_pin, GPIO_PIN_RESET);
}

void foc_pwm_enable(FOC_PWM_t *pwm)
{
    if (pwm->enabled) return;

    /* 拉高 EN 引脚，使能 DRV8313 */
    HAL_GPIO_WritePin(pwm->en_port, pwm->en_pin, GPIO_PIN_SET);

    /* 启动三路 PWM 通道 */
    HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_3);

    /* 设置 50% 占空比（零矢量），避免上电瞬间异常脉冲 */
    uint32_t half_arr = pwm->pwm_period / 2;
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_1, half_arr);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_2, half_arr);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_3, half_arr);

    pwm->enabled = 1;
}

void foc_pwm_disable(FOC_PWM_t *pwm)
{
    if (!pwm->enabled) return;

    /* 先关 EN，再停 PWM，确保电机安全断电 */
    HAL_GPIO_WritePin(pwm->en_port, pwm->en_pin, GPIO_PIN_RESET);

    /* 清零比较寄存器，避免下次使能时残留旧占空比 */
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_3, 0);

    HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_3);

    pwm->enabled = 0;
}

void foc_pwm_set_duty(FOC_PWM_t *pwm, float da, float db, float dc)
{
    /* 占空比限幅到 [0, 1] */
    if (da < 0.0f) da = 0.0f; else if (da > 1.0f) da = 1.0f;
    if (db < 0.0f) db = 0.0f; else if (db > 1.0f) db = 1.0f;
    if (dc < 0.0f) dc = 0.0f; else if (dc > 1.0f) dc = 1.0f;

    uint32_t arr = pwm->pwm_period;

    /* 直接写 CCR 寄存器，比 HAL_TIM_PWM_SetCompare 少一次函数调用 */
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_1, (uint32_t)(da * (float)arr));
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_2, (uint32_t)(db * (float)arr));
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_3, (uint32_t)(dc * (float)arr));
}

void foc_pwm_set_voltage(FOC_PWM_t *pwm,
                         float Ua, float Ub, float Uc)
{
    float vbus = pwm->vbus;
    if (vbus < 0.1f) return;

    /* 电压限幅 */
    float lim = pwm->voltage_limit;
    if (Ua >  lim) Ua =  lim; if (Ua < -lim) Ua = -lim;
    if (Ub >  lim) Ub =  lim; if (Ub < -lim) Ub = -lim;
    if (Uc >  lim) Uc =  lim; if (Uc < -lim) Uc = -lim;

    /* 相对中心点的相电压 → 占空比 */
    float inv = 1.0f / vbus;
    foc_pwm_set_duty(pwm, 0.5f + Ua * inv,
                          0.5f + Ub * inv,
                          0.5f + Uc * inv);
}

void foc_pwm_set_zero(FOC_PWM_t *pwm)
{
    uint32_t half_arr = pwm->pwm_period / 2;
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_1, half_arr);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_2, half_arr);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_3, half_arr);
}
