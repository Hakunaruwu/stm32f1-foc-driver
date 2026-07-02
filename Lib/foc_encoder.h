/**
 * ============================================================
 *  foc_encoder.h — AS5600 12位磁编码器驱动（软件 I2C）
 * ============================================================
 *
 * 使用软件模拟 I2C 而非硬件 I2C，以避开 STM32F1 硬件 I2C
 * 外设的 BUSY 锁死 bug。
 *
 * CubeMX 配置要求：
 *   - SCL 引脚: GPIO_Output_OpenDrain（上拉电阻外接 4.7kΩ 到 3.3V）
 *   - SDA 引脚: GPIO_Output_OpenDrain（上拉电阻外接 4.7kΩ 到 3.3V）
 *   - 初始电平: 均为 High
 *
 * 依赖：stm32f1xx_hal.h, foc_time.h, foc_math.h, <stdint.h>
 * ============================================================
 */

#ifndef FOC_ENCODER_H
#define FOC_ENCODER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief AS5600 编码器驱动结构体
 */
typedef struct {
    /* 软件 I2C 引脚配置（由 CubeMX GPIO 初始化） */
    GPIO_TypeDef *scl_port;     /**< SCL 时钟线 GPIO 端口 */
    uint16_t      scl_pin;      /**< SCL 时钟线引脚编号 */
    GPIO_TypeDef *sda_port;     /**< SDA 数据线 GPIO 端口 */
    uint16_t      sda_pin;      /**< SDA 数据线引脚编号 */

    /* I2C 设备参数 */
    uint8_t       i2c_addr;     /**< AS5600 7位 I2C 地址（通常 0x36）*/
    uint16_t      raw_max;      /**< 编码器分辨率（AS5600 = 4096）*/

    /* 角度跟踪（处理跨零溢出，支持多圈累积）*/
    float         angle_raw;        /**< 当前原始角度（rad，0~2π，单圈）*/
    float         angle_total;      /**< 累积总角度（rad，多圈连续）*/
    float         angle_prev;       /**< 上次 angle_raw（用于溢出检测）*/
    int32_t       full_rotations;   /**< 完整圈数（可为负）*/
    uint16_t      raw_prev;         /**< 上次 ADC 原始值 */

    /* 速度估计（固定间隔法，消除高速循环下的量化噪声）*/
    float         velocity;         /**< 机械角速度（rad/s）*/
    float         vel_accum_angle;  /**< 速度估算用累积角度差（rad）*/
    uint32_t      vel_last_us;      /**< 上次速度估算更新时间（µs）*/
    uint32_t      time_prev_us;     /**< 上次原始角度更新时间（µs）*/

    /* 状态 */
    uint8_t       initialized;      /**< 初始化成功标志 */
} FOC_Encoder_t;

/**
 * @brief 初始化 AS5600 编码器
 *
 * @param enc       编码器对象指针
 * @param scl_port  SCL 时钟线 GPIO 端口（如 GPIOB）
 * @param scl_pin   SCL 时钟线引脚编号（如 GPIO_PIN_10）
 * @param sda_port  SDA 数据线 GPIO 端口（如 GPIOB）
 * @param sda_pin   SDA 数据线引脚编号（如 GPIO_PIN_11）
 * @param i2c_addr  AS5600 的 7 位 I2C 地址（通常 0x36）
 * @param raw_max   编码器分辨率（AS5600 = 4096）
 *
 * @note CubeMX 必须已将 SCL/SDA 引脚配置为 GPIO_Output_OpenDrain，
 *       初始输出 High。本函数不修改 GPIO 配置。
 *       初始化成功后 encoder.initialized 置 1。
 */
void foc_encoder_init(FOC_Encoder_t *enc,
                      GPIO_TypeDef *scl_port, uint16_t scl_pin,
                      GPIO_TypeDef *sda_port, uint16_t sda_pin,
                      uint8_t i2c_addr, uint16_t raw_max);

/**
 * @brief 更新编码器角度和速度
 *
 * 通过软件 I2C 读取 AS5600 角度寄存器，进行溢出检测、
 * 多圈累积和速度估计。
 *
 * @param enc 编码器对象指针
 *
 * @note 建议在主控制循环中高频调用（≥1kHz），
 *       避免速度估算分辨率过低。
 */
void foc_encoder_update(FOC_Encoder_t *enc);

/**
 * @brief 获取当前机械角度（单圈 0~2π rad）
 * @param enc 编码器对象指针
 * @return 机械角度（rad）
 */
float foc_encoder_get_angle(const FOC_Encoder_t *enc);

/**
 * @brief 获取累积总角度（多圈连续，可超过 2π）
 * @param enc 编码器对象指针
 * @return 累积总角度（rad）
 */
float foc_encoder_get_total_angle(const FOC_Encoder_t *enc);

/**
 * @brief 获取机械角速度
 * @param enc 编码器对象指针
 * @return 角速度（rad/s）
 */
float foc_encoder_get_velocity(const FOC_Encoder_t *enc);

/**
 * @brief 检测 AS5600 是否在线
 * @param enc 编码器对象指针
 * @return 1 = 在线（通信成功），0 = 失败
 */
uint8_t foc_encoder_check(FOC_Encoder_t *enc);

#ifdef __cplusplus
}
#endif

#endif /* FOC_ENCODER_H */
