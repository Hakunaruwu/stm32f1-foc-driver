/**
 * ============================================================
 *  foc_pid.h — 带积分限幅和输出限幅的离散 PID 控制器
 * ============================================================
 *
 * 特性：
 *   - 梯形积分（平滑积分项）
 *   - 积分限幅（防 windup）
 *   - 输出限幅
 *   - 输出变化率限幅（output_ramp）
 *   - 自动计算 dt（依赖 foc_time_micros()）
 *
 * 依赖：<stdint.h>, foc_time.h（运行时通过 foc_time_micros() 获取时间）
 * ============================================================
 */

#ifndef FOC_PID_H
#define FOC_PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PID 控制器结构体
 *
 * 所有增益和限幅值均为浮点数，单位取决于使用场景：
 *   - 电流环: Kp 无量纲, Ki/V 为 V/(A·s), 输出为 V
 *   - 速度环: Kp 为 V/(rad/s), Ki 为 V/(rad), 输出为 V
 *   - 位置环: Kp 为 (rad/s)/rad, 输出为 rad/s
 */
typedef struct {
    float    Kp;              /**< 比例增益 */
    float    Ki;              /**< 积分增益，单位与 dt 相关 */
    float    Kd;              /**< 微分增益 */
    float    integral;        /**< 已积分的内部状态 */
    float    prev_error;      /**< 上次误差，用于梯形积分/差分微分 */
    float    output_limit;    /**< 输出绝对值限幅 */
    float    integral_limit;  /**< 积分绝对值限幅（防 windup）*/
    float    output_ramp;     /**< 输出变化率限幅 V/s（0 = 不限）*/
    float    prev_output;     /**< 上次输出（用于 ramp 限幅）*/
    uint32_t last_time_us;    /**< 上次调用时间戳（微秒）*/
} FOC_PID_t;

/**
 * @brief 初始化 PID 控制器
 * @param pid   控制器指针
 * @param Kp    比例增益
 * @param Ki    积分增益
 * @param Kd    微分增益（通常 0.0f）
 * @param limit 输出限幅绝对值（同时用于 integral_limit）
 */
void foc_pid_init(FOC_PID_t *pid, float Kp, float Ki, float Kd, float limit);

/**
 * @brief 更新 PID 控制器，计算控制量
 * @param pid   控制器指针
 * @param error 当前误差（设定值 - 测量值）
 * @return 控制量输出
 *
 * @note 此函数内部调用 foc_time_micros() 自动计算 dt。
 *       首次调用或时间间隔异常时返回 0。
 */
float foc_pid_update(FOC_PID_t *pid, float error);

/**
 * @brief 重置 PID 状态（清零积分和历史误差）
 * @param pid 控制器指针
 *
 * 常用于模式切换或控制目标突变后，避免历史状态干扰新目标。
 */
void foc_pid_reset(FOC_PID_t *pid);

/**
 * @brief 运行时修改 PID 增益
 * @param pid 控制器指针
 * @param Kp  新的比例增益
 * @param Ki  新的积分增益
 * @param Kd  新的微分增益
 *
 * 修改增益后会同时重置积分项，防止增益突变导致输出跳变。
 */
void foc_pid_set_gains(FOC_PID_t *pid, float Kp, float Ki, float Kd);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PID_H */
