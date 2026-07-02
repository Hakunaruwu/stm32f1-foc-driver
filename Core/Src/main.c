/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "foc_driver.h"
#include <stdio.h>
#include <stdlib.h>    /* atof() */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
static FOC_PWM_t          g_pwm;       /**< PWM 驱动对象 */
static FOC_Encoder_t      g_encoder;   /**< AS5600 编码器对象 */
static FOC_Motor_t        g_motor;     /**< FOC 电机控制器对象 */

/* 串口命令接收 */
static char    g_uart_buf[32];         /**< 命令行缓冲 */
static uint8_t g_uart_idx;             /**< 缓冲写入位置 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
  int fputc(int ch, FILE *f)
  {
      HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 10);
      return ch;
  }
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  SET_BIT(USART2->CR1, USART_CR1_RE);   /* 强制开接收器 */
  /* USER CODE BEGIN 2 */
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

    /* ---- 第 5 步：FOC 电机控制器初始化（电压模式，不使用电流环）----
     * 电流模式：传 &g_cs 启动电流内环 */
    foc_motor_init(&g_motor,
                   7,           /* 极对数（如 280KV 电机通常是 7 对极） */
                   &g_pwm,
                   &g_encoder,
                   NULL);      /* 电压模式，不使用电流环 */
    foc_lpf_init(&g_motor.lpf_vel, 0.02f);   /* 轻量速度滤波 */
    g_motor.pid_vel.output_limit = 10.0f;      /* 速度环输出电压上限：6V→10V */
    /* ---- 第 7 步：传感器对齐（约 1.5 秒，电机会轻微转动） ----*/
    printf("Aligning sensor...\r\n");
    if (foc_init_foc(&g_motor) != 0) {
        printf("ERROR: FOC alignment failed!\r\n");
        while (1) {}
    }
    printf("Alignment OK. direction=%s, offset=%.4f rad\r\n",
           g_motor.sensor_dir > 0 ? "CCW" : "CW",
           g_motor.sensor_offset);

    /* ---- 第 8 步：位置模式（云台）----
     *
     *  串级结构：位置 PID → 速度目标 → 速度 PID → Uq → 电机
     *  对齐后 shaft_angle ≈ 0，target=0 即保持当前位置。
     */
    foc_set_mode(&g_motor, FOC_MODE_POSITION);
    foc_set_target(&g_motor, 0.0f);     /* 锁定在 0 rad */
//    
//     foc_set_mode(&g_motor, FOC_MODE_VELOCITY);
//    foc_set_target(&g_motor, 10.0f);  /* 10 rad/s ≈ 95.5 RPM */

    /*
     * 位置环 Kp=35:  加强弹簧，推不跑
     * 位置环 Ki=2.0: 消静差但不会 windup 十几秒
     * 速度环 Kp=0.5: 快速内环跟紧位置命令
     */
    foc_set_pid_pos(&g_motor, 30.0f, 1.0f, 0.0f);
    foc_set_pid_vel(&g_motor,  0.3f, 0.1f, 0.0f);
    g_motor.pid_pos.integral_limit = 3.0f;  /* 位置积分上限砍到 3 rad/s，掐死 windup */

    printf("Motor started. Mode=POSITION, Target=0 rad (gimbal hold)\r\n");
    printf("CMD: send angle in rad (e.g. 1.57)\r\n");

    /* ---- 第 9 步：主控制循环 ---- */
    uint32_t last_print = foc_time_micros();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* ---- 串口命令轮询：发浮点数+回车即设为目标角度 ---- */
      {
          uint32_t sr = USART2->SR;
          if (sr & USART_SR_RXNE) {
              char ch = (char)(USART2->DR & 0xFF);
              if (ch == '\r' || ch == '\n') {
                  if (g_uart_idx > 0) {
                      g_uart_buf[g_uart_idx] = '\0';
                      float target = (float)atof(g_uart_buf);
                      foc_set_target(&g_motor, target);
                      printf("\r\nCMD: %.3f rad\r\n", (double)target);
                      g_uart_idx = 0;
                  }
              } else if (g_uart_idx < sizeof(g_uart_buf) - 1) {
                  g_uart_buf[g_uart_idx++] = ch;
              }
          }
      }

      /* FOC 主循环——这是整个控制的核心，以最快频率调用 */
        foc_loop(&g_motor);

        /* 每 100ms 输出：shaft_angle + raw + rotations（查漂移根因）*/
        uint32_t now = foc_time_micros();
        if ((now - last_print) > 100000UL) {
            last_print = now;
            printf("foc:%.3f,%.3f,%ld,%.2f,%.2f\r\n",
                   g_motor.shaft_angle,
                   g_encoder.angle_raw,
                   (long)g_encoder.full_rotations,
                   g_motor.shaft_velocity,
                   g_motor.Uq);
        }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
