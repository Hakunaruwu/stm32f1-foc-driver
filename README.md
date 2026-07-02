# STM32F1 FOC Driver — Field Oriented Control for STM32F103

A compact, well-documented **Field Oriented Control (FOC)** motor driver library for **STM32F103C8T6** (Cortex-M3, no FPU), designed to work **with** STM32CubeMX, not instead of it.

📖 **中文详细文档**: [Lib/README.md](Lib/README.md) | **FOC 原理**: [Lib/FOC原理与实现.md](Lib/FOC原理与实现.md)

---

## Features

- **4 control modes**: Torque (voltage / current), Velocity, Position (cascaded), Open-loop Velocity
- **Sensorless-ready**: Currently uses AS5600 magnetic encoder (12-bit); easy to swap in your own sensor
- **Current sensing**: Dual-shunt + op-amp support (optional — voltage mode works without it)
- **Efficient math**: 256-point sine LUT instead of `libm sinf()` — no FPU penalty on Cortex-M3
- **PID with anti-windup**: Integral clamping, output rate-of-change limiting, auto dt computation
- **Software I2C**: Bit-banged I2C for AS5600 — dodges the STM32F1 hardware I2C BUSY-lockup bug
- **DWT microsecond timer**: Uses the Cortex-M3 cycle counter for precise timing
- **CubeMX friendly**: No hardware init inside the library — it only takes HAL handle pointers

## Hardware

| Component | Part |
|-----------|------|
| MCU | STM32F103C8T6 (72 MHz, 64 KB Flash, 20 KB RAM) |
| Motor Driver | DRV8313 (3-phase BLDC driver) |
| Encoder | AS5600 (12-bit magnetic, I²C) |
| PWM | TIM1, center-aligned, 25 kHz |
| Current Sense | ADC1, dual-channel (optional) |

## Quick Start

### 1. CubeMX Setup

Configure in CubeMX as described in [Lib/README.md §1](Lib/README.md#1-cubemx-配置):

- **RCC**: HSE 8 MHz → PLL ×9 → 72 MHz SYSCLK
- **TIM1**: Center-aligned PWM, ARR=1439 → 25 kHz, CH1/CH2/CH3 on PA8/PA9/PA10
- **GPIO**: EN_MOTOR on PA11, I²C SCL on PB10, SDA on PB11
- **ADC1** (optional): Dual-channel for current sensing
- **USART2** (optional): Serial control / telemetry

### 2. Add Library Files

Copy everything from `Lib/` into your project. Add all `.c` files to your build.

### 3. Code

```c
#include "foc_driver.h"

// Declare driver objects
FOC_PWM_t            pwm;
FOC_Encoder_t        encoder;
FOC_CurrentSense_t   current_sense;
FOC_Motor_t          motor;

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_ADC1_Init();     // optional
    MX_USART2_UART_Init(); // optional

    // 1. Init low-level modules
    foc_pwm_init(&pwm, &htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
                 GPIOA, GPIO_PIN_11, 1440);
    foc_encoder_init(&encoder, GPIOB, GPIO_PIN_10, GPIOB, GPIO_PIN_11);
    foc_current_sense_init(&current_sense, &hadc1, 0.05f, 10.0f);

    // 2. Init motor (includes 4-step sensor alignment)
    foc_motor_init(&motor, &pwm, &encoder, &current_sense, 7);

    // 3. Set control mode and target
    foc_motor_set_mode(&motor, FOC_MODE_POSITION);
    foc_motor_set_target(&motor, 1.5708f);  // hold at 90°

    // 4. Run the loop
    while (1) {
        foc_motor_loop(&motor);
    }
}
```

Full example: [`Lib/main_example.c`](Lib/main_example.c)

## Library Structure

```
Lib/
├── foc_driver.h          ← unified include (all you need)
├── foc_math.h / .c       ← sin/cos LUT, Clarke/Park transforms, SPWM
├── foc_time.h / .c       ← DWT microsecond timer
├── foc_pid.h / .c        ← PID controller (anti-windup, output ramp)
├── foc_lpf.h / .c        ← 1st-order low-pass filter
├── foc_pwm.h / .c        ← PWM driver (wraps CubeMX TIM handle)
├── foc_encoder.h / .c    ← AS5600 encoder (software I2C)
├── foc_current_sense.h / .c ← ADC current sensing
├── foc_motor.h / .c      ← main FOC controller (orchestrates all modules)
├── main_example.c        ← complete usage example
└── README.md             ← detailed Chinese manual
```

Dependency chain (bottom-up):

```
foc_math  (no deps)
  ↓
foc_time  (HAL)
  ↓
foc_pid / foc_lpf  (foc_time)
  ↓
foc_pwm / foc_encoder / foc_current_sense  (HAL + foc_time)
  ↓
foc_motor  (all of the above)
```

## Control Modes

| Mode | Enum | Target Unit | Requires |
|------|------|-------------|----------|
| Torque (Voltage) | `FOC_MODE_TORQUE_VOLTAGE` | V | PWM only |
| Torque (Current) | `FOC_MODE_TORQUE_CURRENT` | A | PWM + ADC |
| Velocity | `FOC_MODE_VELOCITY` | rad/s | PWM + Encoder |
| Position | `FOC_MODE_POSITION` | rad | PWM + Encoder |
| Open-loop Velocity | `FOC_MODE_OPENLOOP_VELOCITY` | rad/s | PWM only |

## PID Tuning Quick Reference

| Mode | Kp | Ki | Kd |
|------|----|----|-----|
| Position (gimbal hold) | 30 | 1 | 0 |
| Velocity (inner loop) | 0.3 | 0.1 | 0 |
| Current (Iq) | 5 | 50 | 0 |
| Current (Id) | 5 | 100 | 0 |

See [Lib/README.md §6](Lib/README.md#6-pid-调参指南) for detailed tuning guide.

## FAQ Highlights

- **Motor vibrates / doesn't spin**: Check encoder alignment — run `foc_motor_align_sensor()` again
- **Current reading wrong**: Calibrate with `foc_current_sense_calibrate(&cs, adc_buf, 1000)`
- **Position drifts over time**: Increase position-loop Ki, check encoder multi-turn overflow
- **AS5600 not responding**: Verify software I2C pin config, check pull-up resistors (4.7kΩ)

Full FAQ: [Lib/README.md §7](Lib/README.md#7-常见问题)

## License

The FOC driver library (`Lib/`) is licensed under the **MIT License**. See [LICENSE](LICENSE).

Third-party components in `Drivers/` retain their original licenses:
- **CMSIS** (`Drivers/CMSIS/`) — Apache 2.0
- **STM32F1 HAL** (`Drivers/STM32F1xx_HAL_Driver/`) — BSD 3-Clause

## Contributing

Issues and pull requests are welcome. The codebase is compact (~1,350 lines of implementation) and heavily commented in Chinese — feel free to ask questions in either English or Chinese.

---

*Built with STM32CubeMX 6.17.0, STM32Cube FW_F1 V1.8.7, Keil MDK-ARM V5.32*
