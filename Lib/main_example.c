/**
 * ============================================================
 *  main_example.c — FOC_Driver 使用示例（CubeMX 配合版本）
 * ============================================================
 *
 * 硬件平台：STM32F103C8T6 (72MHz)
 * 电机驱动：DRV8313
 * 编码器：  AS5600 (12位磁编码器)
 * 电流采样：两相内联分流 (10mΩ + 50x 运放)
 *
 * CubeMX 配置清单：
 * ┌──────────┬──────────────────────────────────────┬──────────────────────┐
 * │ 外设     │ 配置                                 │ 引脚                 │
 * ├──────────┼──────────────────────────────────────┼──────────────────────┤
 * │ RCC      │ HSE Crystal, PLL×9, SYSCLK=72MHz     │ -                    │
 * │ TIM1     │ Center-Aligned Mode1, PSC=0,ARR=1439 │ PA8=CH1,PA9=CH2,    │
 * │          │ PWM1, 内部无死区, 25kHz               │ PA10=CH3             │
 * │ EN(GPIO) │ GPIO_Output PP, 初始 Low             │ PA11                 │
 * │ I2C_SCL  │ GPIO_Output OD（软件 I2C）           │ PB10                 │
 * │ I2C_SDA  │ GPIO_Output OD（软件 I2C）           │ PB11                 │
 * │ ADC1     │ 2通道扫描, 软件触发, 12bit            │ PA0=IN0, PA1=IN1     │
 * │ USART2   │ 异步 115200 8N1 (调试)               │ PA2=TX, PA3=RX       │
 * └──────────┴──────────────────────────────────────┴──────────────────────┘
 *
 * 使用流程：
 *   1. 复制 foc_driver.h 到 Core/Inc/
 *   2. 在 CubeMX 中按上表配置并生成代码
 *   3. 将本文件替换 main.c
 *   4. 编译烧录，电机应能转起来
 *
 * 移植到其他 STM32 芯片：
 *   - 修改 CubeMX 引脚分配即可
 *   - foc_driver.h 不依赖任何特定引脚宏
 *   - 仅依赖 SystemCoreClock 变量（HAL 自动维护）
 * ============================================================
 */

#include "main.h"          /* CubeMX 生成：HAL + 时钟 + 外设句柄 */
#include "foc_driver.h"    /* FOC 驱动库：唯一需要复制的外部文件 */

/* ========================================================================
 *  全局对象
 *
 *  注意：所有对象都使用 CubeMX 生成的 HAL 句柄，
 *  不需要任何额外的 GPIO 或外设初始化代码。
 * ======================================================================== */

static FOC_PWM_t          g_pwm;       /**< PWM 驱动对象 */
static FOC_Encoder_t      g_encoder;   /**< AS5600 编码器对象 */
static FOC_CurrentSense_t g_cs;        /**< 电流采样对象 */
static FOC_Motor_t        g_motor;     /**< FOC 电机控制器对象 */

/* ========================================================================
 *  printf 重定向（用于调试输出到 USART2，可选）
 * ======================================================================== */
#ifdef __GNUC__
int _write(int fd, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 10);
    return len;
}
#endif

/* ========================================================================
 *  main()
 * ======================================================================== */
int main(void)
{
    /* ---- 第 0 步：HAL 和时钟初始化（CubeMX 生成） ---- */
    HAL_Init();
    SystemClock_Config();   /* 72MHz */

    /* ---- 第 1 步：外设初始化（CubeMX 生成） ---- */
    MX_GPIO_Init();         /* 所有 GPIO：PWM 引脚、EN 引脚、I2C 引脚、ADC 引脚 */
    MX_TIM1_Init();         /* TIM1 中心对齐 PWM，25kHz */
    MX_ADC1_Init();         /* ADC1 双通道扫描 */
    MX_USART2_UART_Init();  /* USART2 调试串口（可选） */

    /* ---- 第 2 步：FOC 时间基准初始化 ---- */
    foc_time_init();        /* 启用 DWT 微秒计时器 */
    printf("=== FOC Driver Boot ===\r\n");

    /* ---- 第 3 步：PWM 驱动初始化 ----
     * 传入 CubeMX 生成的 TIM 句柄和 EN 引脚位置。
     * 引脚信息从 MX_GPIO_Init() 的配置中可知：
     *   EN → PA11 → GPIOA, GPIO_PIN_11 */
    foc_pwm_init(&g_pwm,
                 &htim1,                    /* CubeMX 生成的 TIM1 句柄 */
                 GPIOA, GPIO_PIN_11,        /* EN 使能引脚 */
                 12.0f);                    /* 母线电压 12V */

    /* ---- 第 4 步：编码器初始化 ----
     * AS5600 使用软件 I2C，SCL=PB10, SDA=PB11。
     * CubeMX 中这两个引脚配置为 GPIO_Output_OpenDrain。
     *
     * 参数说明：
     *   scl_port/scl_pin: I2C 时钟线
     *   sda_port/sda_pin: I2C 数据线
     *   0x36:             AS5600 的 7 位 I2C 地址
     *   4096:             12 位分辨率 */
    foc_encoder_init(&g_encoder,
                     GPIOB, GPIO_PIN_10,    /* SCL: PB10 */
                     GPIOB, GPIO_PIN_11,    /* SDA: PB11 */
                     0x36,                  /* AS5600 I2C 地址 */
                     4096);                 /* 12 位分辨率 */

    /* 检测 AS5600 是否在线 */
    if (!g_encoder.initialized) {
        printf("ERROR: AS5600 not found! Check wiring.\r\n");
        while (1) {}
    }
    printf("AS5600 OK, angle=%.3f rad\r\n",
           foc_encoder_get_angle(&g_encoder));

    /* ---- 第 5 步：电流采样初始化（可选，不需要则传 NULL 给电机） ----
     * 参数：
     *   &hadc1:    CubeMX 生成的 ADC1 句柄
     *   CHANNEL_0: A 相电流 ADC 通道 (PA0)
     *   CHANNEL_1: B 相电流 ADC 通道 (PA1)
     *   3.3f:      ADC 参考电压
     *   0.01f:     采样电阻 10mΩ
     *   50.0f:     运放增益 50 倍 */
    foc_cs_init(&g_cs,
                &hadc1,
                ADC_CHANNEL_0, ADC_CHANNEL_1,
                3.3f,
                0.01f, 50.0f);

    /* 零点校准：确保电机静止、PWM 未使能 */
    printf("Calibrating current sense offsets...\r\n");
    foc_cs_calibrate(&g_cs, 200);
    printf("Offset A=%.4fV, B=%.4fV\r\n", g_cs.offset_a, g_cs.offset_b);

    /* ---- 第 6 步：FOC 电机控制器初始化 ----
     * 极对数根据实际电机修改。如果不使用电流环，cs 传 NULL。 */
    foc_motor_init(&g_motor,
                   7,           /* 极对数（如 280KV 电机通常是 7 对极） */
                   &g_pwm,
                   &g_encoder,
                   &g_cs);      /* 传 NULL 则退化为电压模式 */

    /* ---- 第 7 步：传感器对齐（约 1.5 秒，电机会轻微转动） ----
     * 这是上电后必须执行的一步，完成后 calibrated 标志置位。
     * 对齐失败通常意味着编码器方向与电机相序不匹配，
     * 换任意两相电机线即可。 */
    printf("Aligning sensor...\r\n");
    if (foc_init_foc(&g_motor) != 0) {
        printf("ERROR: FOC alignment failed!\r\n");
        while (1) {}
    }
    printf("Alignment OK. direction=%s, offset=%.4f rad\r\n",
           g_motor.sensor_dir > 0 ? "CCW" : "CW",
           g_motor.sensor_offset);

    /* ---- 第 8 步：设置控制模式和目标值 ---- */

    /* 示例 A：速度控制模式 */
    foc_set_mode(&g_motor, FOC_MODE_VELOCITY);
    foc_set_target(&g_motor, 10.0f);  /* 10 rad/s ≈ 95.5 RPM */

    /* ---- 示例 B：位置控制模式 ----
    foc_set_mode(&g_motor, FOC_MODE_POSITION);
    foc_set_target(&g_motor, 3.14159f);  // 转半圈
    */

    /* ---- 示例 C：开环速度模式（不用传感器，验证功率级用） ----
    foc_set_mode(&g_motor, FOC_MODE_OPENLOOP_VEL);
    foc_set_target(&g_motor, 5.0f);  // 低速开环
    */

    /* ---- 可选：调整 PID 参数（在 set_target 之前或之后均可） ----
     *
     * 速度环（电压模式）：
     *   foc_set_pid_vel(&g_motor, 0.5f, 10.0f, 0.0f);
     *
     * 速度环（电流模式）：
     *   foc_set_pid_vel(&g_motor, 0.3f, 30.0f, 0.0f);
     *   foc_set_pid_iq(&g_motor,  1.0f, 20.0f, 0.0f);
     *
     * 位置环（外环纯P，内环速度PI）：
     *   foc_set_pid_pos(&g_motor, 20.0f, 0.0f, 0.0f);
     *   foc_set_pid_vel(&g_motor,  0.5f, 10.0f, 0.0f);
     */

    printf("Motor started. Mode=VELOCITY, Target=10 rad/s\r\n");

    /* ---- 第 9 步：主控制循环 ---- */
    uint32_t last_print = foc_time_micros();

    while (1) {
        /* FOC 主循环——这是整个控制的核心，以最快频率调用 */
        foc_loop(&g_motor);

        /* 每 500ms 打印一次运行状态（调试用，可删除） */
        uint32_t now = foc_time_micros();
        if ((now - last_print) > 500000UL) {
            last_print = now;
            printf("vel=%.2f rad/s  pos=%.3f rad  Uq=%.2f V  Id=%.3f A  Iq=%.3f A\r\n",
                   g_motor.shaft_velocity,
                   g_motor.shaft_angle,
                   g_motor.Uq,
                   g_motor.Id_meas,
                   g_motor.Iq_meas);
        }
    }
}

/* ========================================================================
 *  PID 调参参考
 * ========================================================================
 *
 * 调参一般顺序：电流环 → 速度环 → 位置环
 *
 * 1. 电流环 (PI)：先调 Kp（让电流跟上阶跃），再加 Ki（消除静差）
 *    - 增大 Kp：响应更快，但过大→高频振荡/噪声
 *    - 增大 Ki：稳态误差更小，但过大→低频振荡/过冲
 *
 * 2. 速度环 (PI)：在电流环稳定后调试
 *    - Kp 提供"硬度"（抗负载扰动），Kp 越大越"硬"
 *    - Ki 消除速度静差，Ki 足够到达目标即可
 *    - output_ramp 可限制加速率，让启停更平顺
 *
 * 3. 位置环 (P)：外环通常纯 P 即可
 *    - Kp 决定"刚度"（偏离目标时的回正力度）
 *    - 输出限幅决定了最大跟踪速度
 *
 * 如果出现振荡：
 *   - 降低 Kp，或增大 Ki 的积分限幅
 *   - 检查速度低通 Tf 是否太小（噪声进入环路）
 *   - 电流噪声大时给微分项加低通滤波
 * ======================================================================== */
