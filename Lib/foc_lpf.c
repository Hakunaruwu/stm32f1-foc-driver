/**
 * ============================================================
 *  foc_lpf.c — 一阶低通滤波器实现
 * ============================================================
 *
 * 依赖：foc_lpf.h, foc_time.h
 * ============================================================
 */

#include "foc_lpf.h"
#include "foc_time.h"

void foc_lpf_init(FOC_LPF_t *lpf, float Tf)
{
    lpf->Tf      = Tf;
    lpf->y       = 0.0f;
    lpf->last_us = 0;
}

float foc_lpf_update(FOC_LPF_t *lpf, float x)
{
    uint32_t now = foc_time_micros();
    float dt = (float)(now - lpf->last_us) * 1e-6f;
    lpf->last_us = now;

    /* 第一次调用或时间间隔异常时直接初始化 */
    if (dt <= 0.0f || dt > 1.0f) {
        lpf->y = x;
        return lpf->y;
    }

    /* 离散化后的标准一阶低通系数 */
    float alpha = dt / (lpf->Tf + dt);
    lpf->y = alpha * x + (1.0f - alpha) * lpf->y;
    return lpf->y;
}

void foc_lpf_reset(FOC_LPF_t *lpf, float val)
{
    lpf->y       = val;
    lpf->last_us = foc_time_micros();
}
