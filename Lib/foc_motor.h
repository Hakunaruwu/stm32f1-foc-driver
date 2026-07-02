/**
 * ============================================================
 *  foc_motor.h — FOC 电机控制器主模块
 * ============================================================
 *
 * 整合 PWM 驱动、编码器、电流采样、PID 控制器和低通滤波器，
 * 实现完整的 FOC（磁场定向控制）闭环控制。
 *
 * 支持 4 种控制模式：
 *   - FOC_MODE_TORQUE:       力矩控制（开环电压或闭环电流）
 *   - FOC_MODE_VELOCITY:     速度控制
 *   - FOC_MODE_POSITION:     位置控制
 *   - FOC_MODE_OPENLOOP_VEL: 开环速度（不用传感器，验证功率级用）
 *
 * 使用流程：
 *   1. 创建 FOC_Motor_t 对象
 *   2. 调用 foc_motor_init() 绑定硬件句柄和电机参数
 *   3. 调用 foc_init_foc() 进行传感器对齐（约 1.5 秒）
 *   4. 调用 foc_set_mode() 设置控制模式
 *   5. 调用 foc_set_target() 设置目标值
 *   6. 在主循环中高频调用 foc_loop()
 *
 * 依赖：foc_pwm.h, foc_encoder.h, foc_current_sense.h, foc_pid.h,
 *       foc_lpf.h, foc_math.h, foc_time.h
 * ============================================================
 */

#ifndef FOC_MOTOR_H
#define FOC_MOTOR_H

#include <stdint.h>
#include "foc_pid.h"
#include "foc_lpf.h"
#include "foc_encoder.h"
#include "foc_pwm.h"
#include "foc_current_sense.h"

#ifdef __cplusplus
extern "C" {
#endif

/* -----------------------------------------------------------------------
 *  控制模式枚举
 * ----------------------------------------------------------------------- */

/** @brief FOC 控制模式 */
typedef enum {
    FOC_MODE_TORQUE        = 0,  /**< 力矩控制：target = Uq 电压（V）或 Iq 电流（A）*/
    FOC_MODE_VELOCITY      = 1,  /**< 速度控制：target = 目标转速（rad/s）*/
    FOC_MODE_POSITION      = 2,  /**< 位置控制：target = 目标角度（rad）*/
    FOC_MODE_OPENLOOP_VEL  = 3,  /**< 开环速度：theta_e 强制自增，不用传感器 */
} FOC_Mode_t;

/** @brief 力矩控制子模式 */
typedef enum {
    FOC_TORQUE_VOLTAGE = 0,  /**< 电压模式（无需电流采样，target 为 Uq 电压 V）*/
    FOC_TORQUE_CURRENT = 1,  /**< 电流闭环模式（需要电流采样，target 为 Iq 电流 A）*/
} FOC_TorqueMode_t;

/* -----------------------------------------------------------------------
 *  电机控制器结构体
 * ----------------------------------------------------------------------- */

/**
 * @brief FOC 电机控制器结构体
 *
 * 整合所有子模块，维护完整的电机控制状态。
 */
typedef struct {
    /* 硬件句柄（指向各子模块，由用户创建和管理生命周期） */
    FOC_PWM_t          *pwm;       /**< PWM 驱动对象指针 */
    FOC_Encoder_t      *encoder;   /**< 编码器对象指针 */
    FOC_CurrentSense_t *cs;        /**< 电流采样对象指针（可为 NULL，退化为电压模式）*/

    /* 电机参数 */
    uint8_t  pole_pairs;           /**< 极对数，如 7（280KV 电机）*/
    float    Vbus;                 /**< 母线电压（V，从 pwm 对象复制）*/

    /* 控制模式 */
    FOC_Mode_t       mode;         /**< 当前控制模式 */
    FOC_TorqueMode_t torque_mode;  /**< 力矩控制子模式 */
    float            target;       /**< 设定值：单位由 mode 决定 */

    /* 传感器标定结果（由 foc_init_foc() 填写） */
    float    sensor_offset;        /**< 编码器机械零偏（rad）*/
    int8_t   sensor_dir;           /**< 传感器方向：+1 或 -1 */
    uint8_t  calibrated;           /**< 对齐完成标志（0=未对齐，1=已完成）*/

    /* PID 控制器 */
    FOC_PID_t pid_Iq;              /**< q 轴电流环 PID */
    FOC_PID_t pid_Id;              /**< d 轴电流环 PID（目标始终为 0）*/
    FOC_PID_t pid_vel;             /**< 速度环 PID */
    FOC_PID_t pid_pos;             /**< 位置环 PID */
    FOC_LPF_t lpf_vel;             /**< 速度低通滤波器 */

    /* 内部运行状态 */
    float    theta_e;              /**< 当前电气角（rad）*/
    float    shaft_angle;          /**< 机械轴角度（rad，经 sensor_dir 修正）*/
    float    shaft_velocity;       /**< 机械角速度（rad/s）*/
    float    Uq;                   /**< 当前 q 轴命令或等效目标（V）*/
    float    Ud;                   /**< 当前 d 轴输出电压（V）*/
    float    Id_meas;              /**< 测量 d 轴电流（A）*/
    float    Iq_meas;              /**< 测量 q 轴电流（A）*/
} FOC_Motor_t;

/* -----------------------------------------------------------------------
 *  公开 API
 * ----------------------------------------------------------------------- */

/**
 * @brief 初始化电机控制器（不启动 PWM，不做对齐）
 *
 * @param m          电机控制器对象指针
 * @param pole_pairs 电机极对数（如 7 对应 14 极电机）
 * @param pwm        PWM 驱动对象指针（必须已通过 foc_pwm_init() 初始化）
 * @param encoder    编码器对象指针（必须已通过 foc_encoder_init() 初始化）
 * @param cs         电流采样对象指针（传 NULL 则退化为电压模式）
 *
 * @note Vbus 从 pwm->vbus 自动获取，无需单独传入。
 */
void foc_motor_init(FOC_Motor_t *m,
                    uint8_t         pole_pairs,
                    FOC_PWM_t      *pwm,
                    FOC_Encoder_t  *encoder,
                    FOC_CurrentSense_t *cs);

/**
 * @brief 传感器对齐（上电后必须调用一次，约 1.5 秒）
 *
 * 检验流程：
 *   1. 施加 d 轴电压将转子拉到已知电气位置
 *   2. 记录该位置作为零偏
 *   3. 施加 +90° 电气角电压，验证编码器方向
 *   4. 撤掉激励，重置所有 PID 状态
 *
 * 完成后 motor.calibrated 置 1，foc_loop() 可正常运行。
 *
 * @param m  电机控制器对象指针
 * @return 0 = 成功，-1 = 失败（编码器未连接等）
 *
 * @note 对齐期间电机会轻微转动（约几度），属正常现象。
 *       对齐前需保证 foc_pwm_init() 和 foc_encoder_init() 已完成。
 */
int foc_init_foc(FOC_Motor_t *m);

/**
 * @brief FOC 主控制循环
 *
 * 在 while(1) 或定时器中断中以最快频率调用（建议 ≥2kHz）。
 * 这是整个库的实时入口，所有模式都会从这里分派。
 *
 * @param m 电机控制器对象指针
 */
void foc_loop(FOC_Motor_t *m);

/**
 * @brief 设置控制模式
 * @param m    电机控制器对象指针
 * @param mode 目标模式（FOC_MODE_TORQUE / VELOCITY / POSITION / OPENLOOP_VEL）
 *
 * @note 切换模式时会自动清零目标和环路历史。
 */
void foc_set_mode(FOC_Motor_t *m, FOC_Mode_t mode);

/**
 * @brief 设置控制目标值
 * @param m      电机控制器对象指针
 * @param target 目标值（单位取决于当前模式）
 *
 * 各模式的 target 含义：
 *   - TORQUE (电压模式):     Uq 电压（V）
 *   - TORQUE (电流模式):     Iq 电流（A）
 *   - VELOCITY:              机械角速度（rad/s）
 *   - POSITION:              目标角度（rad）
 *   - OPENLOOP_VEL:          机械角速度（rad/s）
 */
void foc_set_target(FOC_Motor_t *m, float target);

/**
 * @brief 设置速度环 PID 参数
 * @param m  电机控制器对象指针
 * @param Kp 比例增益
 * @param Ki 积分增益
 * @param Kd 微分增益（通常为 0）
 */
void foc_set_pid_vel(FOC_Motor_t *m, float Kp, float Ki, float Kd);

/**
 * @brief 设置位置环 PID 参数
 * @param m  电机控制器对象指针
 * @param Kp 比例增益
 * @param Ki 积分增益（通常为 0，位置环常用纯 P）
 * @param Kd 微分增益（通常为 0）
 */
void foc_set_pid_pos(FOC_Motor_t *m, float Kp, float Ki, float Kd);

/**
 * @brief 设置电流环 PID 参数（同时设置 Id 和 Iq 环）
 * @param m  电机控制器对象指针
 * @param Kp 比例增益
 * @param Ki 积分增益
 * @param Kd 微分增益（通常为 0）
 */
void foc_set_pid_iq(FOC_Motor_t *m, float Kp, float Ki, float Kd);

/**
 * @brief 紧急停止（禁用 PWM 输出，清校准标志）
 * @param m 电机控制器对象指针
 *
 * @note 调用后需重新执行 foc_init_foc() 才能恢复运行。
 */
void foc_stop(FOC_Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MOTOR_H */
