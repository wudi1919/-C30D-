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
#include "dma.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "tim.h"
#include "usart.h"
#include "i2c.h"
#include "dma.h"
#include "HW_Init.h"
#include "Chassis_Control.h"
#include "PID_Calculator.h"
#include "serial_Print.h"
#include "My_TIM.h"
#include "ICM20948.h"
#include "OLED.h"
#include <stdio.h>
#include "EulerAnglesSolve.h"
#include "Motor_Control.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static ICM20948_Data_t imu_data;  // 六轴数据
static uint8_t imu_fail_cnt = 0;  // IMU 连续读失败计数（用于自动重新初始化）
static uint16_t imu_div = 0;      // 每 10 个控制周期（100ms）读一次
static uint32_t ctrl_acc = 0;     // 控制周期累积（TIM6 1ms tick）
static uint16_t dbg_div = 0;      // 每 20 个控制周期（200ms）打印一次四轮速度
static uint16_t oled_div = 0;     // 每 10 个控制周期（100ms）刷新一次 OLED
static uint8_t  oled_page = 0;    // OLED 页面：0=速度页 1=欧拉角页（PE0 短按切换）
static uint16_t key_hold = 0;     // PE0 按下持续时间（10ms 计数）
static uint8_t  key_long_done = 0;// 本次长按已触发（避免重复）
static uint8_t  oled_msg = 0;     // 1=正在显示临时提示
static uint8_t  oled_msg_kind = 0;// 0=YAW 闭环提示 1=小陀螺提示
static uint32_t oled_msg_until = 0;  // 临时提示结束时刻
static uint32_t beep_off_tick = 0;   // 蜂鸣器关闭时刻，0=未在响
static uint8_t  click_cnt = 0;       // PE0 短按计数（双击检测）
static uint32_t click_tick = 0;      // 首次短按松手时刻
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void OLED_FmtTenths(char *buf, size_t n, const char *tag, float v);
/* USER CODE END PFP */

/* 模式提示统一入口：按键/串口切换 YAW 闭环或小陀螺后刷新 OLED 提示 */
void App_ShowModeToast(uint8_t kind)
{
  oled_msg       = 1U;
  oled_msg_kind  = kind ? 1U : 0U;
  oled_msg_until = HAL_GetTick() + 1500U;
  OLED_Clear();
}

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 启动阶段延时：分段喂狗。IWDG 在 MX_IWDG_Init() 后立即开始计时，
 * 而开机初始化 + 四轮自检总耗时 > 2s，若期间不喂狗会形成复位循环 */
static void Boot_Delay(uint32_t ms)
{
  while (ms > 0U) {
    uint32_t step = (ms > 100U) ? 100U : ms;
    HAL_Delay(step);
    HAL_IWDG_Refresh(&hiwdg);
    ms -= step;
  }
}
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
  /* 调试器暂停内核时冻结 IWDG，避免烧录/断点期间被看门狗复位 */
  __HAL_DBGMCU_FREEZE_IWDG();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_TIM6_Init();
  MX_ADC1_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  HAL_IWDG_Refresh(&hiwdg);  // 立即喂一次，争取启动时间
  HW_Init();       // 电机 PWM、编码器、ICM20948 初始化
  HAL_IWDG_Refresh(&hiwdg);
  Serial_Init();   // 蓝牙 USART2 DMA 空闲中断接收

  OLED_Init();
  HAL_IWDG_Refresh(&hiwdg);
  OLED_ShowString16(0, 0, (const u8 *)"Kenkawa");
  OLED_Refresh_Gram();

  // 上电蜂鸣器响一声（PA8，高电平有效）
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  Boot_Delay(100);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  // 上电自检：四轮依次低速（15%）转动 300ms，用于确认驱动链路（车必须架空）
  for (uint8_t i = 1; i <= 4; i++) {
    Mo_Driver_singal(i, ccw, 15);
    Boot_Delay(300);
    Mo_Driver_singal(i, ccw, 0);
    Boot_Delay(150);
  }

    // 速度环默认参数（轮速环与 30ms 测速同节拍；含速度前馈，P/I 只修残差）
    // OutMax 与硬件占空比上限 PWM_study_MAX 一致，抗积分饱和才有效
  for (int i = 1; i <= Mo_number; i++) {
    PID_config(&Mo_PID[i], 0.30f, 0.02f, 0.50f, 100.0f, 2000.0f);
    Mo_PID[i].IntGate = 12.0f;   // 误差 >12 RPM（起步/换向）时暂停积分，抑制超调
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_IWDG_Refresh(&hiwdg);   // 喂狗（约 2s 超时）
    UART_Data_Read();   // 解析蓝牙帧 -> 目标速度 / 在线调 PID

    // 用 SysTick(HAL_GetTick) 做 1ms 基准，不依赖 TIM6 中断
    static uint32_t last_ctrl_tick = 0;
    uint32_t now_tick = HAL_GetTick();
    uint32_t elapsed_ticks = now_tick - last_ctrl_tick;
    if (elapsed_ticks > 0U) {
      last_ctrl_tick = now_tick;
      ctrl_acc += elapsed_ticks;
      if (ctrl_acc >= 10U) {                 // 10ms 控制周期
        static uint32_t spd_acc = 0;
        spd_acc += ctrl_acc;                 // 测速窗口单独累加
        ctrl_acc = 0U;
        // PE0 自定义按键：短按切页；连续按两次切换小陀螺；长按 0.6s 切换 yaw 闭环
        uint8_t key_pressed = (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET);
        if (key_pressed) {
          if (key_hold < 1000U) key_hold++;
          if (!key_long_done && key_hold >= 60U) {    // 长按 0.6s：yaw 闭环开关
            key_long_done = 1;
            click_cnt = 0U;                            // 长按不参与双击判定
            Chassis_SetYawLoop(!Chassis_GetYawLoop());
            App_ShowModeToast(0);                      // 提示显示 1.5s
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);   // 蜂鸣器响一声
            beep_off_tick  = now_tick + 100U;
          }
        } else {
          if (key_hold >= 2U && !key_long_done) {      // 短按松手（20ms 消抖）
            if (click_cnt == 0U) {
              click_cnt  = 1U;                         // 第一次：等 400ms 看有没有第二击
              click_tick = now_tick;
            } else if ((now_tick - click_tick) <= 400U) {
              click_cnt = 0U;                          // 连续两次：切换小陀螺
              Chassis_SetSpin(!Chassis_GetSpin());
              App_ShowModeToast(1);
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
              beep_off_tick  = now_tick + 100U;
            } else {
              click_cnt  = 1U;
              click_tick = now_tick;
            }
          }
          key_hold = 0;
          key_long_done = 0;
        }
        // 单击超时（400ms 内没有第二击）：切页
        if (!key_pressed && click_cnt == 1U && (now_tick - click_tick) > 400U) {
          click_cnt = 0U;
          oled_page ^= 1;
          OLED_Clear();
        }
        // 非阻塞关闭蜂鸣器
        if (beep_off_tick != 0U && (int32_t)(HAL_GetTick() - beep_off_tick) >= 0) {
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
          beep_off_tick = 0U;
        }

        if (spd_acc >= 30U) {                // 30ms 测速窗口，降低低速量化噪声
          Chassis_Speed_Feedback(spd_acc);   // 用累积 tick 算速度
          spd_acc = 0U;
        }
        Chassis_Driver(&Chassis_ST);         // 运动学解算 + 各轮 PID
        /* 每 30ms 打印一次 1 号轮速度环（目标/实际/误差），USART2 给 VOFA 看波形 */
        static uint16_t pfint_div = 0;
        if (++pfint_div >= 3) {
          pfint_div = 0;
          PID_YAW_DBG();   // 航向环 + 四轮对比输出
        }
        if (++imu_div >= 2) {                // 每 20ms 读一次 IMU
          imu_div = 0;
          if (ICM20948_ReadData(&hi2c2, &imu_data) == HAL_OK) {
            imu_fail_cnt = 0;
            EulerSolve(&imu_data, &Euler);         // 9 轴 AHRS -> roll/pitch/yaw
          } else if (++imu_fail_cnt >= 3 &&
                     Chassis_ST.Vx == 0 && Chassis_ST.Vy == 0 && Chassis_ST.omega == 0) {
            imu_fail_cnt = 0;
            ICM20948_Init(&hi2c2);              // 只在停车时重初始化（避免运动中的陀螺零偏标定）
          }
        }
        /* 调试输出只保留 PID_PFINT（见上方 30ms 处），
         * 四轮 T/A/D 行暂时关闭，避免污染 VOFA 曲线 */

        if (++oled_div >= 10) {              // 每 100ms 刷新（16px 字模，行距 16）
          oled_div = 0;
          char buf[24];
          // 长按切换 YAW 闭环后的临时提示，结束后恢复之前的页面
          if (oled_msg && (int32_t)(HAL_GetTick() - oled_msg_until) >= 0) {
            oled_msg = 0;
            OLED_Clear();
          }
          if (oled_msg) {
            if (oled_msg_kind == 0U) {
              OLED_ShowString16(0, 0, (const u8 *)"YAW LOOP:");
              OLED_ShowString16(0, 16, (const u8 *)(Chassis_GetYawLoop() ? "CLOSED" : "OPEN"));
            } else {
              OLED_ShowString16(0, 0, (const u8 *)"SPIN:");
              OLED_ShowString16(0, 16, (const u8 *)(Chassis_GetSpin() ? "ON" : "OFF"));
            }
          } else if (oled_page == 0) {
            // 速度页：第一行电源电压（开机先显示 Kenkawa，约 2s 后被电压替换）
            int mv = (int)(HW_Read_BatteryVoltage() * 1000.0f + 0.5f);
            snprintf(buf, sizeof(buf), "PWR:%d.%01dV", mv / 1000, (mv % 1000) / 100);
            OLED_ShowString16(0, 0, (const u8 *)buf);
            snprintf(buf, sizeof(buf), "Vx:%5d", (int)Chassis_ST.Vx);
            OLED_ShowString16(0, 16, (const u8 *)buf);
            snprintf(buf, sizeof(buf), "Vy:%5d", (int)Chassis_ST.Vy);
            OLED_ShowString16(0, 32, (const u8 *)buf);
            snprintf(buf, sizeof(buf), "W:%5d %c", (int)Chassis_ST.omega,
                     Chassis_GetYawLoop() ? 'C' : 'O');   // C=航向闭环, O=开环
            OLED_ShowString16(0, 48, (const u8 *)buf);
          } else {
            // 欧拉角页：横滚 / 俯仰 / 航向
            OLED_FmtTenths(buf, sizeof(buf), "R:", Euler.roll);
            OLED_ShowString16(0, 0, (const u8 *)buf);
            OLED_FmtTenths(buf, sizeof(buf), "P:", Euler.pitch);
            OLED_ShowString16(0, 16, (const u8 *)buf);
            OLED_FmtTenths(buf, sizeof(buf), "Y:", Euler.yaw);
            OLED_ShowString16(0, 32, (const u8 *)buf);
            OLED_ShowString16(0, 48, (const u8 *)(Chassis_GetYawLoop() ? "YAW:CLOSED" : "YAW:OPEN  "));
          }
          OLED_Refresh_Gram();
        }
      }
    }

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* 格式化一位小数的角度，例如 "R:-12.3"
 * 注意：工程用 newlib-nano 且未开启 _printf_float，不能用 "%f" */
static void OLED_FmtTenths(char *buf, size_t n, const char *tag, float v) {
  int t = (int)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
  int neg = (t < 0);
  int a = neg ? -t : t;
  snprintf(buf, n, "%s%s%d.%d", tag, neg ? "-" : "", a / 10, a % 10);
}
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
