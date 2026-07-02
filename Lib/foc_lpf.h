/**
 * ============================================================
 *  foc_lpf.h — 一阶低通滤波器
 * ============================================================
 *
 * 离散化公式：y = alpha * x + (1 - alpha) * y_prev
 * 其中 alpha = dt / (Tf + dt)，Tf 为时间常数（秒）
 *
 * Tf 越小 -> 响应越快，滤波越弱
 * Tf 越大 -> 响应越慢，滤波越强
 *
 * 依赖：<stdint.h>, foc_time.h
 * ============================================================
 */

#ifndef FOC_LPF_H
#define FOC_LPF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 一阶低通滤波器结构体
 */
typedef struct {
    float    Tf;         /**< 时间常数（秒），越小响应越快、滤波越弱 */
    float    y;          /**< 上次滤波输出值 */
    uint32_t last_us;    /**< 上次调用时间戳（微秒）*/
} FOC_LPF_t;

/**
 * @brief 初始化一阶低通滤波器
 * @param lpf 滤波器指针
 * @param Tf  时间常数（秒），典型值 0.005~0.1
 */
void foc_lpf_init(FOC_LPF_t *lpf, float Tf);

/**
 * @brief 输入新采样值，返回滤波结果
 * @param lpf 滤波器指针
 * @param x   新采样值
 * @return 滤波后的值
 *
 * @note 依赖 foc_time_micros() 自动计算 dt。
 *       首次调用直接返回 x（无滤波历史）。
 */
float foc_lpf_update(FOC_LPF_t *lpf, float x);

/**
 * @brief 重置滤波器状态
 * @param lpf 滤波器指针
 * @param val 初始输出值
 *
 * 常用于模式切换或重新对齐后清除历史。
 */
void foc_lpf_reset(FOC_LPF_t *lpf, float val);

#ifdef __cplusplus
}
#endif

#endif /* FOC_LPF_H */
