/**
 * ============================================================
 *  foc_encoder.c — AS5600 软件 I2C 编码器驱动实现
 * ============================================================
 *
 * 依赖：foc_encoder.h, foc_time.h, foc_math.h
 *
 * 软件 I2C 说明：
 *   - 约 50kHz I2C 时钟（~10µs 半周期 @ 72MHz）
 *   - 使用 HAL_GPIO_WritePin/ReadPin 操作引脚
 *   - CubeMX 已将 SCL/SDA 配置为 GPIO_Output_OpenDrain
 *   - 需外接 4.7kΩ 上拉电阻到 3.3V
 *
 * AS5600 寄存器：
 *   - 0x0E (ANGLE_H): 角度高字节 [11:8]
 *   - 0x0F (ANGLE_L): 角度低字节 [7:0]
 *   - 12 位分辨率，0~4095 对应 0~360°
 * ============================================================
 */

#include "foc_encoder.h"
#include "foc_time.h"
#include "foc_math.h"

/* ========================================================================
 *  软件 I2C 引脚操作宏（使用结构体中存储的引脚信息）
 * ======================================================================== */

#define ENC_SCL_HIGH(enc)  HAL_GPIO_WritePin((enc)->scl_port, (enc)->scl_pin, GPIO_PIN_SET)
#define ENC_SCL_LOW(enc)   HAL_GPIO_WritePin((enc)->scl_port, (enc)->scl_pin, GPIO_PIN_RESET)
#define ENC_SDA_HIGH(enc)  HAL_GPIO_WritePin((enc)->sda_port, (enc)->sda_pin, GPIO_PIN_SET)
#define ENC_SDA_LOW(enc)   HAL_GPIO_WritePin((enc)->sda_port, (enc)->sda_pin, GPIO_PIN_RESET)
#define ENC_SDA_READ(enc)  HAL_GPIO_ReadPin((enc)->sda_port, (enc)->sda_pin)

/* ========================================================================
 *  软件 I2C 时序函数
 *
 *  约 10µs 延迟 @ 72MHz -> ~50kHz I2C
 *  使用 volatile 循环保证不被编译器优化掉。
 * ======================================================================== */

static void _i2c_delay(void)
{
    /* ~10µs @ 72MHz，约 50kHz I2C，更抗噪声 */
    for (volatile uint32_t i = 0; i < 72; i++) {}
}

static void _sw_i2c_start(const FOC_Encoder_t *enc)
{
    ENC_SDA_HIGH(enc); _i2c_delay();
    ENC_SCL_HIGH(enc); _i2c_delay();
    ENC_SDA_LOW(enc);  _i2c_delay();
    ENC_SCL_LOW(enc);  _i2c_delay();
}

static void _sw_i2c_stop(const FOC_Encoder_t *enc)
{
    ENC_SDA_LOW(enc);  _i2c_delay();
    ENC_SCL_HIGH(enc); _i2c_delay();
    ENC_SDA_HIGH(enc); _i2c_delay();
}

/**
 * @brief 写一个字节到 I2C 总线
 * @param enc  编码器对象（用于获取引脚信息）
 * @param byte 要写入的字节
 * @return 0 = ACK（成功），1 = NACK（失败）
 */
static uint8_t _sw_i2c_write_byte(const FOC_Encoder_t *enc, uint8_t byte)
{
    for (int i = 7; i >= 0; i--) {
        if (byte & (1 << i))
            ENC_SDA_HIGH(enc);
        else
            ENC_SDA_LOW(enc);
        _i2c_delay();
        ENC_SCL_HIGH(enc); _i2c_delay();
        ENC_SCL_LOW(enc);  _i2c_delay();
    }
    /* 读 ACK */
    ENC_SDA_HIGH(enc); _i2c_delay();
    ENC_SCL_HIGH(enc); _i2c_delay();
    uint8_t ack = ENC_SDA_READ(enc);
    ENC_SCL_LOW(enc);  _i2c_delay();
    return ack;   /* 0 = ACK */
}

/**
 * @brief 从 I2C 总线读一个字节
 * @param enc      编码器对象
 * @param send_ack 1 = 发送 ACK（还有后续字节），0 = 发送 NACK（最后一个字节）
 * @return 读取的字节
 */
static uint8_t _sw_i2c_read_byte(const FOC_Encoder_t *enc, uint8_t send_ack)
{
    uint8_t byte = 0;
    ENC_SDA_HIGH(enc);  /* 释放 SDA，让从机驱动 */
    for (int i = 7; i >= 0; i--) {
        _i2c_delay();
        ENC_SCL_HIGH(enc); _i2c_delay();
        if (ENC_SDA_READ(enc)) byte |= (1 << i);
        ENC_SCL_LOW(enc);
    }
    /* 发送 ACK/NACK */
    if (send_ack)
        ENC_SDA_LOW(enc);
    else
        ENC_SDA_HIGH(enc);
    _i2c_delay();
    ENC_SCL_HIGH(enc); _i2c_delay();
    ENC_SCL_LOW(enc);  _i2c_delay();
    ENC_SDA_HIGH(enc);  /* 释放 SDA */
    return byte;
}

/* ========================================================================
 *  AS5600 寄存器读取
 * ======================================================================== */

/**
 * @brief 读取 AS5600 指定寄存器的数据
 * @param enc 编码器对象
 * @param reg 寄存器地址
 * @param buf 数据缓冲区
 * @param len 读取长度（字节数）
 * @return HAL_OK 或 HAL_ERROR
 *
 * I2C 读时序：
 *   START → 设备地址(W) → 寄存器地址 → ReSTART → 设备地址(R) → 数据... → STOP
 */
static HAL_StatusTypeDef _as5600_read_reg(const FOC_Encoder_t *enc,
                                          uint8_t reg, uint8_t *buf, uint8_t len)
{
    /* 写寄存器地址 */
    _sw_i2c_start(enc);
    if (_sw_i2c_write_byte(enc, (enc->i2c_addr << 1) | 0x00) != 0) {
        _sw_i2c_stop(enc);
        return HAL_ERROR;
    }
    if (_sw_i2c_write_byte(enc, reg) != 0) {
        _sw_i2c_stop(enc);
        return HAL_ERROR;
    }

    /* 重复 START，切换为读 */
    _sw_i2c_start(enc);
    if (_sw_i2c_write_byte(enc, (enc->i2c_addr << 1) | 0x01) != 0) {
        _sw_i2c_stop(enc);
        return HAL_ERROR;
    }

    /* 读数据，最后一个字节发 NACK */
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = _sw_i2c_read_byte(enc, (i < (len - 1)) ? 1 : 0);
    }

    _sw_i2c_stop(enc);
    return HAL_OK;
}

/* ========================================================================
 *  溢出检测阈值
 *
 *  AS5600 单圈 0~4095，当跨过 0 点时 raw 会跳变。
 *  用 3/4 阈值区分"正常转过 0 点"和"小范围抖动"。
 * ======================================================================== */
#define AS5600_OVERFLOW_THRESH  ((uint32_t)(4096UL * 3UL / 4UL))  /* 3072 */

/* ========================================================================
 *  公开接口
 * ======================================================================== */

void foc_encoder_init(FOC_Encoder_t *enc,
                      GPIO_TypeDef *scl_port, uint16_t scl_pin,
                      GPIO_TypeDef *sda_port, uint16_t sda_pin,
                      uint8_t i2c_addr, uint16_t raw_max)
{
    /* 存储引脚配置（CubeMX 已完成 GPIO 和时钟初始化）*/
    enc->scl_port = scl_port;
    enc->scl_pin  = scl_pin;
    enc->sda_port = sda_port;
    enc->sda_pin  = sda_pin;
    enc->i2c_addr = i2c_addr;
    enc->raw_max  = raw_max;

    /* 初始化角度状态 */
    enc->angle_raw      = 0.0f;
    enc->angle_total    = 0.0f;
    enc->angle_prev     = 0.0f;
    enc->full_rotations = 0;
    enc->raw_prev       = 0;
    enc->velocity       = 0.0f;
    /* 【速度估算】固定间隔法：累积角度差，每 5ms 算一次速度 */
    enc->vel_accum_angle = 0.0f;
    enc->vel_last_us     = 0;
    enc->time_prev_us   = 0;
    enc->initialized    = 0;

    /* 确保初始电平正确（CubeMX 通常已配置为 High） */
    ENC_SCL_HIGH(enc);
    ENC_SDA_HIGH(enc);
    _i2c_delay();

    /* 读取一次初始角度，建立多圈累计与速度估算的参考起点 */
    uint8_t buf[2];
    if (_as5600_read_reg(enc, 0x0E, buf, 2) != HAL_OK) {
        /* I2C 通信失败，AS5600 可能未连接 */
        return;
    }

    uint16_t raw = (((uint16_t)buf[0] & 0x0FU) << 8) | buf[1];
    enc->raw_prev     = raw;
    enc->angle_raw    = (float)raw * (FOC_2PI / (float)enc->raw_max);
    enc->angle_prev   = enc->angle_raw;
    enc->angle_total  = enc->angle_raw;
    enc->time_prev_us = foc_time_micros();
    enc->vel_last_us  = enc->time_prev_us;  /* 速度估算的起始时间戳 */
    enc->initialized  = 1;
}

void foc_encoder_update(FOC_Encoder_t *enc)
{
    if (!enc->initialized) return;

    /* 读取 AS5600 角度寄存器（2 字节） */
    uint8_t buf[2];
    if (_as5600_read_reg(enc, 0x0E, buf, 2) != HAL_OK) {
        /* 通信失败，保持上次值不变 */
        return;
    }

    uint16_t raw = (((uint16_t)buf[0] & 0x0FU) << 8) | buf[1];

    /*
     * 溢出检测：
     * AS5600 单圈只有 0~raw_max-1，当跨过 0 点时 raw 会突然大跳。
     * 这里用阈值判断是"正常转过 0 点"还是"只是小范围抖动"。
     *
     * 例如：raw_max=4096, 阈值=3072
     *   若 raw 从 4000 跳到 100  -> diff=-3900, < -3072 -> full_rotations++
     *   若 raw 从 100  跳到 4000 -> diff=+3900, > +3072 -> full_rotations--
     */
    int32_t diff = (int32_t)raw - (int32_t)enc->raw_prev;
    if (diff >  (int32_t)AS5600_OVERFLOW_THRESH) enc->full_rotations--;
    if (diff < -(int32_t)AS5600_OVERFLOW_THRESH) enc->full_rotations++;

    enc->raw_prev  = raw;
    enc->angle_raw = (float)raw * (FOC_2PI / (float)enc->raw_max);

    /*
     * total angle 始终保持连续，供位置环和机械角速度计算使用。
     * 这是整个编码器模块最关键的值。
     */
    float new_total = (float)enc->full_rotations * FOC_2PI + enc->angle_raw;

    /*
     * ============================================================
     *  速度估算（固定间隔法）
     *
     *  问题：AS5600 只有 12 位（4096 steps/rev），若在每个 FOC 循环
     *       （dt≈0.3ms）内差分，速度分辨率约 5 rad/s 一个台阶，
     *       进入 PID 后会引起小幅持续抖动。
     *
     *  解法：不每帧都算速度，改为累积角度差，每 2ms 统一算一次。
     *       2ms @ 10 rad/s → 角度差 ≈ 13 counts → 分辨率 ≈ 0.8 rad/s。
     *
     *       虽然速度更新会滞后 2ms，但对机械时间常数（通常 >50ms）
     *       来说完全可接受。
     * ============================================================
     */
    enc->vel_accum_angle += (new_total - enc->angle_total);

    uint32_t now = foc_time_micros();
    float vel_dt = (float)(now - enc->vel_last_us) * 1e-6f;

    /* 每 2ms 出一次速度，平衡分辨率与滞后 */
    if (vel_dt > 0.002f) {
        if (vel_dt > 0.0f && vel_dt < 1.0f) {
            enc->velocity = enc->vel_accum_angle / vel_dt;
        }
        enc->vel_accum_angle = 0.0f;
        enc->vel_last_us     = now;
    }

    enc->angle_total  = new_total;
    enc->time_prev_us = now;
}

float foc_encoder_get_angle(const FOC_Encoder_t *enc)
{
    return enc->angle_raw;
}

float foc_encoder_get_total_angle(const FOC_Encoder_t *enc)
{
    return enc->angle_total;
}

float foc_encoder_get_velocity(const FOC_Encoder_t *enc)
{
    return enc->velocity;
}

uint8_t foc_encoder_check(FOC_Encoder_t *enc)
{
    uint8_t buf[2];
    return (_as5600_read_reg(enc, 0x0E, buf, 2) == HAL_OK) ? 1U : 0U;
}
