/**
 * ============================================================
 *  foc_pid.c — 离散 PID 控制器实现
 * ============================================================
 *
 * 依赖：foc_pid.h, foc_time.h
 * ============================================================
 */

#include "foc_pid.h"
#include "foc_time.h"

/* 内联辅助：浮点限幅 */
static float _clamp(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void foc_pid_init(FOC_PID_t *pid, float Kp, float Ki, float Kd, float limit)
{
    pid->Kp             = Kp;
    pid->Ki             = Ki;
    pid->Kd             = Kd;
    pid->integral       = 0.0f;
    pid->prev_error     = 0.0f;
    pid->output_limit   = limit;
    pid->integral_limit = limit;
    pid->output_ramp    = 0.0f;   /* 默认不限速率，适合先把环路调通 */
    pid->prev_output    = 0.0f;
    pid->last_time_us   = 0;
}

float foc_pid_update(FOC_PID_t *pid, float error)
{
    uint32_t now = foc_time_micros();
    float dt = (float)(now - pid->last_time_us) * 1e-6f;
    pid->last_time_us = now;

    /*
     * 首次调用或时间间隔异常：
     * 直接返回 0，避免 dt 异常导致积分/微分项暴冲。
     */
    if (dt <= 0.0f || dt > 1.0f) {
        pid->prev_error = error;
        return 0.0f;
    }

    /* 比例项 */
    float P = pid->Kp * error;

    /* 积分项（梯形积分，比矩形积分更平滑）*/
    pid->integral += pid->Ki * 0.5f * (error + pid->prev_error) * dt;
    pid->integral  = _clamp(pid->integral,
                            -pid->integral_limit, pid->integral_limit);

    /* 微分项（基于误差差分）。
     * 当前实现简单直接，后续若噪声较大可换成"对测量微分 + 低通"。 */
    float D = pid->Kd * (error - pid->prev_error) / dt;

    pid->prev_error = error;

    float output = P + pid->integral + D;
    output = _clamp(output, -pid->output_limit, pid->output_limit);

    /*
     * 输出变化率限幅：
     * 常用于速度环，避免给电机一个过于陡峭的电压/电流阶跃。
     */
    if (pid->output_ramp > 0.0f) {
        float max_delta = pid->output_ramp * dt;
        float delta = output - pid->prev_output;
        if (delta >  max_delta) delta =  max_delta;
        if (delta < -max_delta) delta = -max_delta;
        output = pid->prev_output + delta;
    }

    pid->prev_output = output;
    return output;
}

void foc_pid_reset(FOC_PID_t *pid)
{
    pid->integral     = 0.0f;
    pid->prev_error   = 0.0f;
    pid->prev_output  = 0.0f;
    pid->last_time_us = foc_time_micros();
}

void foc_pid_set_gains(FOC_PID_t *pid, float Kp, float Ki, float Kd)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    /* 修改增益后重置积分，防止增益突变导致输出跳变 */
    foc_pid_reset(pid);
}
