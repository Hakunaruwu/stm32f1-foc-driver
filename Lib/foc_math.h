/**
 * ============================================================
 *  foc_math.h — FOC 核心数学运算
 * ============================================================
 *
 * 提供：数学常量、正弦/余弦查表、Clarke/Park/逆Park 变换、
 *       SPWM（正弦 PWM）
 *
 * 依赖：无（纯数学，不依赖任何 HAL 头文件）
 * ============================================================
 */

#ifndef FOC_MATH_H
#define FOC_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

/* -----------------------------------------------------------------------
 *  数学常量
 * ----------------------------------------------------------------------- */

/** @brief 圆周率 π */
#define FOC_PI       3.14159265358979f
/** @brief 2π */
#define FOC_2PI      6.28318530717959f
/** @brief π/2 */
#define FOC_PI_2     1.57079632679490f
/** @brief sqrt(3) */
#define FOC_SQRT3    1.73205080757f
/** @brief 1/sqrt(3) */
#define FOC_1_SQRT3  0.57735026919f
/** @brief sqrt(3)/2 */
#define FOC_SQRT3_2  0.86602540378f

/* -----------------------------------------------------------------------
 *  角度归一化与三角函数
 * ----------------------------------------------------------------------- */

/**
 * @brief 将角度归一化到 [0, 2π) 范围
 * @param angle 输入角度（弧度，可为任意值）
 * @return 归一化后的角度（弧度）
 */
float foc_normalize_angle(float angle);

/**
 * @brief 快速正弦（256 点查表，无需 libm）
 * @param angle 输入角度（弧度）
 * @return sin(angle)
 *
 * @note 精度约 0.006（最大误差），适用于 FOC 控制。
 *       若需要更高精度可后续换插值或 CORDIC。
 */
float foc_sin(float angle);

/**
 * @brief 快速余弦（通过 sin(x + π/2) 实现）
 * @param angle 输入角度（弧度）
 * @return cos(angle)
 */
float foc_cos(float angle);

/* -----------------------------------------------------------------------
 *  坐标变换
 * ----------------------------------------------------------------------- */

/**
 * @brief Clarke 变换（两相输入，第三相由 Ic = -Ia - Ib 重建）
 *
 * 将两相定子电流 Ia、Ib 变换到静止 α-β 坐标系。
 *
 * @param Ia    A 相电流（A）
 * @param Ib    B 相电流（A）
 * @param[out] alpha  输出：α 轴分量
 * @param[out] beta   输出：β 轴分量
 */
void foc_clarke(float Ia, float Ib, float *alpha, float *beta);

/**
 * @brief Park 变换（α-β → d-q 旋转坐标系）
 *
 * @param alpha   α 轴分量
 * @param beta    β 轴分量
 * @param theta_e 电气角（弧度）
 * @param[out] Id 输出：d 轴电流
 * @param[out] Iq 输出：q 轴电流
 */
void foc_park(float alpha, float beta, float theta_e,
              float *Id, float *Iq);

/**
 * @brief 逆 Park 变换（d-q → α-β）
 *
 * 将 d-q 轴电压变换回静止 α-β 坐标系，用于 PWM 输出。
 *
 * @param Ud     d 轴电压（V）
 * @param Uq     q 轴电压（V）
 * @param theta_e 电气角（弧度）
 * @param[out] Ualpha 输出：α 轴电压
 * @param[out] Ubeta  输出：β 轴电压
 */
void foc_inv_park(float Ud, float Uq, float theta_e,
                  float *Ualpha, float *Ubeta);

/* -----------------------------------------------------------------------
 *  PWM 调制
 * ----------------------------------------------------------------------- */

/**
 * @brief 正弦 PWM
 *
 * 直接把 α-β 电压投影到三相正弦占空比，母线电压利用率约 50%。
 *
 * @param Ualpha  α 轴电压（V）
 * @param Ubeta   β 轴电压（V）
 * @param Vbus    母线电压（V）
 * @param[out] da 输出：A 相占空比 [0, 1]
 * @param[out] db 输出：B 相占空比 [0, 1]
 * @param[out] dc 输出：C 相占空比 [0, 1]
 */
void foc_sinpwm(float Ualpha, float Ubeta, float Vbus,
                float *da, float *db, float *dc);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */
