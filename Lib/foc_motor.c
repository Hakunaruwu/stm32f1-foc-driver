/**
 * ============================================================
 *  foc_motor.c — FOC 电机控制器实现
 * ============================================================
 *
 * 依赖：foc_motor.h, foc_math.h, foc_time.h, <stdio.h>, <stddef.h>
 *
 * 控制链路（嵌套结构）：
 *
 *   位置模式: pos_PID → vel_target → vel_PID → Uq → (可选) Iq_PID → SPWM
 *   速度模式:              vel_PID → Uq → (可选) Iq_PID → SPWM
 *   力矩模式:                        Uq → (可选) Iq_PID → SPWM
 *   开环模式:                        固定 Uq + 自增 theta_e → SPWM
 *
 * 调试输出通过标准 printf()，用户需在 main.c 中实现 _write() 重定向。
 * ============================================================
 */

#include "foc_motor.h"
#include "foc_math.h"
#include "foc_time.h"
#include <stdio.h>
#include <stddef.h>

/* ========================================================================
 *  内部辅助函数
 * ======================================================================== */

/**
 * @brief 读取编码器，更新 shaft_angle / shaft_velocity / theta_e
 */
static void _update_sensor(FOC_Motor_t *m)
{
    foc_encoder_update(m->encoder);

    /* shaft_angle 用累积总角度（多圈连续，不跨零跳变）*/
    float total = foc_encoder_get_total_angle(m->encoder);
    m->shaft_angle = (float)m->sensor_dir * (total - m->sensor_offset);

    /* 角速度方向修正 */
    float raw_vel = foc_encoder_get_velocity(m->encoder);
    m->shaft_velocity = (float)m->sensor_dir * raw_vel;

    /*
     * 电气角：
     * 对同一机械角，极对数越多，电气角变化越快。
     * FOC 所有坐标变换都基于电气角而不是机械角。
     * θe = pole_pairs * θm
     */
    m->theta_e = foc_normalize_angle(
        (float)m->pole_pairs * m->shaft_angle);
}

/**
 * @brief 设置 FOC 输出电压到 PWM
 *
 * 控制链最后一级：
 *   d/q 轴电压 → 逆Park变换 → α/β 电压 → SPWM → 三相占空比 → PWM 输出
 *
 * @param m  电机控制器对象
 * @param Ud d 轴电压（V）
 * @param Uq q 轴电压（V）
 */
static void _set_phase_voltage(FOC_Motor_t *m, float Ud, float Uq)
{
    float Ualpha, Ubeta;
    foc_inv_park(Ud, Uq, m->theta_e, &Ualpha, &Ubeta);

    float da, db, dc;
    foc_sinpwm(Ualpha, Ubeta, m->Vbus, &da, &db, &dc);
    foc_pwm_set_duty(m->pwm, da, db, dc);

    m->Ud = Ud;
    m->Uq = Uq;
}

/**
 * @brief 力矩控制循环
 *
 * - 电压模式: target 直接作为 Uq 电压输出
 * - 电流模式: target 作为 Iq 参考，经电流 PID 闭环后输出
 */
static void _torque_loop(FOC_Motor_t *m)
{
    if (m->torque_mode == FOC_TORQUE_CURRENT && m->cs != NULL) {
        /*
         * 电流闭环：
         * target 并不直接下发给 PWM，而是先作为 Iq 参考
         * 参与双电流环（Id 目标始终为 0）。
         */
        foc_cs_update(m->cs);

        float Ialpha, Ibeta;
        foc_clarke(m->cs->Ia, m->cs->Ib, &Ialpha, &Ibeta);
        foc_park(Ialpha, Ibeta, m->theta_e, &m->Id_meas, &m->Iq_meas);

        float Uq = foc_pid_update(&m->pid_Iq, m->target - m->Iq_meas);
        float Ud = foc_pid_update(&m->pid_Id, 0.0f - m->Id_meas);
        _set_phase_voltage(m, Ud, Uq);
    } else {
        /*
         * 电压模式：
         * 这是当前项目最稳定的模式，target 直接被当作 q 轴电压。
         */
        float Uq = m->target;
        /* 限幅到电压上限的 90%，留余量 */
        float lim = m->pwm->voltage_limit * 0.9f;
        if (Uq >  lim) Uq =  lim;
        if (Uq < -lim) Uq = -lim;
        _set_phase_voltage(m, 0.0f, Uq);
    }
}

/**
 * @brief 速度控制循环
 *
 * 速度 PID → Iq_target (存入 m->Uq 复用) → 力矩环
 */
static void _velocity_loop(FOC_Motor_t *m)
{
    /* 速度低通滤波 */
    float vel_filt = foc_lpf_update(&m->lpf_vel, m->shaft_velocity);

    /*
     * 速度环输出先写入 m->Uq。
     * 在电压模式下，它就是最终 q 轴电压；
     * 在电流模式下，它被复用为 Iq 目标。
     */
    float vel_err = m->target - vel_filt;
    m->Uq = foc_pid_update(&m->pid_vel, vel_err);

    if (m->torque_mode == FOC_TORQUE_CURRENT && m->cs != NULL) {
        /* 电流闭环：速度 PID 输出作为 Iq 目标 */
        foc_cs_update(m->cs);
        float Ialpha, Ibeta;
        foc_clarke(m->cs->Ia, m->cs->Ib, &Ialpha, &Ibeta);
        foc_park(Ialpha, Ibeta, m->theta_e, &m->Id_meas, &m->Iq_meas);

        float Uq = foc_pid_update(&m->pid_Iq, m->Uq - m->Iq_meas);
        float Ud = foc_pid_update(&m->pid_Id, 0.0f - m->Id_meas);
        _set_phase_voltage(m, Ud, Uq);
    } else {
        /* 电压模式：速度 PID 输出直接作为 Uq */
        _set_phase_voltage(m, 0.0f, m->Uq);
    }
}

/**
 * @brief 位置控制循环（串级结构）
 *
 * 位置 PID → 速度目标 → 速度 PID → Uq → 力矩环
 */
static void _position_loop(FOC_Motor_t *m)
{
    /*
     * 位置环是串级结构：
     * 位置误差 → 速度目标 → 速度环 → 力矩环
     */
    float pos_err = m->target - m->shaft_angle;

    /* 位置 PID 输出速度目标 */
    float vel_target = foc_pid_update(&m->pid_pos, pos_err);

    /* 速度低通 */
    float vel_filt = foc_lpf_update(&m->lpf_vel, m->shaft_velocity);

    /* 速度 PID */
    float vel_err = vel_target - vel_filt;
    m->Uq = foc_pid_update(&m->pid_vel, vel_err);

    if (m->torque_mode == FOC_TORQUE_CURRENT && m->cs != NULL) {
        foc_cs_update(m->cs);
        float Ialpha, Ibeta;
        foc_clarke(m->cs->Ia, m->cs->Ib, &Ialpha, &Ibeta);
        foc_park(Ialpha, Ibeta, m->theta_e, &m->Id_meas, &m->Iq_meas);

        float Uq = foc_pid_update(&m->pid_Iq, m->Uq - m->Iq_meas);
        float Ud = foc_pid_update(&m->pid_Id, 0.0f - m->Id_meas);
        _set_phase_voltage(m, Ud, Uq);
    } else {
        _set_phase_voltage(m, 0.0f, m->Uq);
    }
}

/**
 * @brief 开环速度模式
 *
 * theta_e 按 target(rad/s) * pole_pairs 强制自增，完全不依赖传感器。
 * Uq 固定为 Vbus * 0.5（可根据需要调整）。
 * 此模式只验证功率级与相序，不保证平顺和效率。
 */
static void _openloop_velocity_loop(FOC_Motor_t *m)
{
    static uint32_t last_us = 0;
    uint32_t now_us = foc_time_micros();

    if (last_us == 0) {
        last_us = now_us;
        return;
    }

    float dt = (float)(now_us - last_us) * 1e-6f;
    last_us  = now_us;

    /* 限制 dt，防止第一次调用或长时间暂停后 theta_e 大跳 */
    if (dt > 0.05f) dt = 0.05f;

    /*
     * theta_e 自增：电气角速度 = 机械角速度 * 极对数
     * ωe = ωm * pole_pairs
     */
    m->theta_e = foc_normalize_angle(
        m->theta_e + (float)m->pole_pairs * m->target * dt);

    /* 开环模式只验证功率级与相序，不保证平顺和效率。 */
    /* 固定 Uq = 50% Vbus（约 6V @ 12V 母线） */
    float Uq = m->Vbus * 0.50f;
    if (m->target < 0.0f) Uq = -Uq;

    _set_phase_voltage(m, 0.0f, Uq);
}

/* ========================================================================
 *  公开 API
 * ======================================================================== */

void foc_motor_init(FOC_Motor_t *m,
                    uint8_t         pole_pairs,
                    FOC_PWM_t      *pwm,
                    FOC_Encoder_t  *encoder,
                    FOC_CurrentSense_t *cs)
{
    /*
     * 这里只做"对象级初始化"，不对电机上电。
     * 真正带电对齐发生在 foc_init_foc() 里。
     */
    m->pwm       = pwm;
    m->encoder   = encoder;
    m->cs        = cs;
    m->pole_pairs = pole_pairs;
    m->Vbus       = pwm->vbus;  /* 从 PWM 驱动获取母线电压 */

    m->mode         = FOC_MODE_VELOCITY;
    m->torque_mode  = (cs != NULL) ? FOC_TORQUE_CURRENT : FOC_TORQUE_VOLTAGE;
    m->target       = 0.0f;
    m->sensor_offset = 0.0f;
    m->sensor_dir   = 1;
    m->calibrated   = 0;
    m->theta_e      = 0.0f;
    m->shaft_angle  = 0.0f;
    m->shaft_velocity = 0.0f;
    m->Uq = 0.0f;
    m->Ud = 0.0f;
    m->Id_meas = 0.0f;
    m->Iq_meas = 0.0f;

    /*
     * 默认 PID 参数以"先转起来、再细调"为目标，整体偏保守。
     * 不同电机和供电电压下需要自行调整。
     */
    float vbus_half = m->Vbus * 0.5f;
    foc_pid_init(&m->pid_Iq,  0.5f,  10.0f, 0.0f, vbus_half);
    foc_pid_init(&m->pid_Id,  0.5f,  10.0f, 0.0f, vbus_half);
    foc_pid_init(&m->pid_vel, 0.2f,  20.0f, 0.0f, vbus_half);
    foc_pid_init(&m->pid_pos, 20.0f, 0.0f,  0.0f, 20.0f);    /* 位置环纯P */

    /* 速度环输出变化率限幅 */
    m->pid_vel.output_ramp    = 1000.0f;   /* V/s */
    m->pid_pos.output_limit   = 20.0f;     /* rad/s */

    foc_lpf_init(&m->lpf_vel, 0.01f);   /* 10ms 时间常数 */
}

int foc_init_foc(FOC_Motor_t *m)
{
    printf("FOC: aligning sensor...\r\n");

    /*
     * Step 1: 施加 d 轴电压，将转子拉到一个已知电气位置。
     * 这就是上电前"抖两下"的根本原因。
     *
     * 电气角固定为 0，施加正向 d 轴电压。
     * 转子会旋转到 d 轴与定子磁场对齐的位置。
     */
    float Ualign = m->Vbus * 0.3f;
    if (Ualign > 3.0f) Ualign = 3.0f;   /* 限制对齐电压，防止过热 */

    /* 强制 theta_e = 0，施加 d 轴电压 */
    float Ualpha, Ubeta;
    foc_inv_park(Ualign, 0.0f, 0.0f, &Ualpha, &Ubeta);
    float da, db, dc;
    foc_sinpwm(Ualpha, Ubeta, m->Vbus, &da, &db, &dc);

    foc_pwm_enable(m->pwm);
    foc_pwm_set_duty(m->pwm, da, db, dc);

    /* 等待转子稳定（大电机/大惯量可适当延长）*/
    foc_time_delay_ms(700);

    /*
     * Step 2: 记录此时机械角，作为后续电气角换算的零偏。
     * 这是整个传感器对齐最关键的一步。
     */
    foc_encoder_update(m->encoder);
    float angle_0 = foc_encoder_get_total_angle(m->encoder);
    m->sensor_offset = angle_0;

    /*
     * Step 3: 施加 q 轴电压（θe=0，纯 Uq），验证编码器方向。
     *
     * 转子已对齐到 d 轴（θe=0），此时施加 θe=0 的纯 Uq
     * 会在 +β 方向产生磁场（领先 d 轴 90°），形成最大正向转矩。
     * 转子会朝 +q 方向旋转一小段：
     *   若编码器读数增加 → sensor_dir = +1 (CCW 为正方向)
     *   若编码器读数减少 → sensor_dir = -1 (CW 为正方向)
     */
    foc_inv_park(0.0f, Ualign, 0.0f, &Ualpha, &Ubeta);
    foc_sinpwm(Ualpha, Ubeta, m->Vbus, &da, &db, &dc);
    foc_pwm_set_duty(m->pwm, da, db, dc);
    foc_time_delay_ms(300);

    foc_encoder_update(m->encoder);
    float angle_1 = foc_encoder_get_total_angle(m->encoder);

    /* 判断方向：施加正向电气角后，编码器角度应增加 */
    float delta = angle_1 - angle_0;

    if (delta > 0.0f) {
        m->sensor_dir = 1;
        printf("FOC: sensor dir = CCW\r\n");
    } else {
        m->sensor_dir = -1;
        printf("FOC: sensor dir = CW (reversed)\r\n");
    }

    printf("FOC: offset = %.4f rad\r\n", (double)m->sensor_offset);

    /*
     * Step 4: 撤掉对齐电压，让控制环从零状态重新接管。
     */
    foc_pwm_set_zero(m->pwm);
    foc_time_delay_ms(100);

    /* 重置所有 PID 积分 */
    foc_pid_reset(&m->pid_Iq);
    foc_pid_reset(&m->pid_Id);
    foc_pid_reset(&m->pid_vel);
    foc_pid_reset(&m->pid_pos);
    foc_lpf_reset(&m->lpf_vel, 0.0f);

    m->calibrated = 1;
    printf("FOC: motor ready.\r\n");
    return 0;
}

void foc_loop(FOC_Motor_t *m)
{
    if (!m->calibrated) return;

    /*
     * 除开环模式外，所有闭环模式都要先拿到最新的机械角与电气角。
     * 开环模式不依赖传感器，theta_e 由控制函数自己维护。
     */
    if (m->mode != FOC_MODE_OPENLOOP_VEL) {
        _update_sensor(m);
    }

    /* 执行对应控制环 */
    switch (m->mode) {
        case FOC_MODE_TORQUE:
            _torque_loop(m);
            break;
        case FOC_MODE_VELOCITY:
            _velocity_loop(m);
            break;
        case FOC_MODE_POSITION:
            _position_loop(m);
            break;
        case FOC_MODE_OPENLOOP_VEL:
            _openloop_velocity_loop(m);
            break;
        default:
            break;
    }
}

void foc_set_mode(FOC_Motor_t *m, FOC_Mode_t mode)
{
    /*
     * 模式切换会清目标和环路历史，
     * 避免把上一模式的积分状态带进来。
     */
    m->mode   = mode;
    m->target = 0.0f;
    foc_pid_reset(&m->pid_vel);
    foc_pid_reset(&m->pid_pos);
    foc_pid_reset(&m->pid_Iq);
    foc_pid_reset(&m->pid_Id);
    foc_lpf_reset(&m->lpf_vel, m->shaft_velocity);
}

void foc_set_target(FOC_Motor_t *m, float target)
{
    m->target = target;
}

void foc_set_pid_vel(FOC_Motor_t *m, float Kp, float Ki, float Kd)
{
    foc_pid_set_gains(&m->pid_vel, Kp, Ki, Kd);
}

void foc_set_pid_pos(FOC_Motor_t *m, float Kp, float Ki, float Kd)
{
    foc_pid_set_gains(&m->pid_pos, Kp, Ki, Kd);
}

void foc_set_pid_iq(FOC_Motor_t *m, float Kp, float Ki, float Kd)
{
    foc_pid_set_gains(&m->pid_Iq, Kp, Ki, Kd);
    foc_pid_set_gains(&m->pid_Id, Kp, Ki, Kd);
}

void foc_stop(FOC_Motor_t *m)
{
    m->target = 0.0f;
    foc_pwm_disable(m->pwm);
    /* 这里直接把 calibrated 清零，强制后续重新做对齐。 */
    m->calibrated = 0;
}
