/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usb.h"
#include "gpio.h"
#include "bsp_gpio.h"
#include "bsp_time.h"
#include "bsp_usb.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "DWT.h"
#include "app_main.h"
#include "rgb.h"  // RGB LED???

#ifdef __cplusplus
extern "C" {
#endif
// C wrapper functions for MotorComm
extern void MotorComm_Slave_Init(void);
extern void MotorComm_Slave_RegisterMotorID(uint16_t motor_id);

// C wrapper functions for CDCProtocol
extern void CDCProtocol_Init(void);
extern void CDCProtocol_Update(void);
extern void CDCProtocol_SetFirmwareInfo(void);

// C wrapper functions for ConfigManager
extern void ConfigManager_SaveZeroPoint(uint16_t zero_point);
extern volatile uint8_t FOC_save_zero_flag;  // Flag set when calibration completes
extern uint16_t FOC_mech_zero_u16;  // Zero point value to save
extern bool ConfigManager_LoadCANID(uint8_t* can_id);  // Load CAN ID from Flash
extern bool ConfigManager_SaveCANID(uint8_t can_id);  // Save CAN ID to Flash
#ifdef __cplusplus
}
#endif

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
static uint8_t motor_can_id = 2;  // ???ID=1???Flash???
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  // Set vector table offset for APP (after 24KB Bootloader)
  SCB->VTOR = 0x08006000;
      __enable_irq(); // Enable interrupts
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  InitDWT();  // ?????WT
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_SPI3_Init();
  MX_ADC2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  bsp_usb_cdc_init_stack();
  // Initialize TinyUSB stack

  // Initialize OTA APP module
  APP_Init();

  bsp_gpio_write(BSP_GPIO_SLEEP, BSP_LEVEL_LOW);
  bsp_time_delay_ms(100);
  bsp_gpio_write(BSP_GPIO_SLEEP, BSP_LEVEL_HIGH);
  // Initialize CDC Protocol for monitoring
  CDCProtocol_Init();
  CDCProtocol_SetFirmwareInfo();
  //  ConfigManager_SaveCANID(1);
  // Load CAN ID from Flash (??????ID?????GB???)
  // if (!ConfigManager_LoadCANID(&motor_can_id)) {
  //   // ???Flash?????D??????????
  //   motor_can_id = 2;
  //   // ???????????ID??lash
  //   ConfigManager_SaveCANID(motor_can_id);
  // }

  // ???RGB????????D
  // rgb_set_motor_id(motor_can_id);



  // Register motor ID (default ID = 1, corresponding to 0x101)


  extern void System_Start(void);
  extern void System_UpdateSlowADC(void);
  extern void FOC_PollVofaRawStream(void);
  /* ✅ P1-7：原先这里还有一句
   *      extern void MotorComm_SlavePeriodicMaintenance(void);
   *    它只服务于主循环里那处已删除的调用，一并移除。
   *    （函数体仍在 Communication.cpp:280，保留不动。 */
  System_Start();

  // ??? ???Flash?????????????????????
  // ????????x0801F808??????0xAA55

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    bsp_usb_cdc_poll();
    // ⚠️ 此处原本还有一句 MotorComm_SlavePeriodicMaintenance();，已于 P1-7 移除。
    //    因为它与 FOCController.cpp（FOC_OnPwmReload，20kHz TIM1 更新中断）
    //    里的 MotorComm::Slave::periodicMaintenance() 构成**双上下文重复调用**：
    //      · 被调函数内的 `static uint32_t counter` 是裸的读-改-写，
    //        在 Cortex-M4 上不是原子操作 —— ISR 和主循环同时 ++ 会丢更新，
    //        还会让"每 20000 次 ≈ 1 秒清一次 bus_off"的节拍完全失真；
    //      · pollReceivedFrames() 也会在两个上下文里并发跑。
    //
    //    ⚠️⚠️ 2026-10-06 重要更正：当初删掉它的理由是
    //        "只保留 20kHz 中断那一处即可：TIM_StopPWM() 只关输出、**不停计数器**，
    //          所以即便超时停车，TIM1 更新中断照常跑，收帧与断线自恢复都不受影响。"
    //        —— **这个前提是错的**，并因此造成了一个致命死锁：
    //
    //        `TIM_StopPWM()` → `Pwm::forceOff()` → `bsp_pwm_force_off()`
    //        → **`bsp_pwm_stop()`**，最后两句是
    //            HAL_TIM_Base_Stop_IT(handle);   // UIE = 0
    //            HAL_TIM_Base_Stop(handle);      // CEN = 0  ← 计数器真的被停
    //        （`Clight/bsp/port/stm32/bsp_pwm_stm32.cpp:683-719`）
    //
    //        于是 `System_Init()` 末尾那次 `TIM_StopPWM()` 会把 20 kHz 中断关掉，
    //        而主循环这句又已删除 ⇒ **没有任何路径再收 CAN 帧** ⇒ 收不到命令
    //        ⇒ `FOC_CanStart()` 不被调用 ⇒ TIM1 永远不重启。**死锁。**
    //        同样的死锁还会在"运行中 CAN 超时"时触发（`FOC_CanStop()` 也调 `TIM_StopPWM()`），
    //        且一旦触发就**只能断电重启**（实测 1 号板 `g_foc_armed_clear_reason=1`）。
    //
    //    ✅ 正确修法（已实施）：不在调用点补轮询，而是让 `TIM_StopPWM()`
    //       **停输出但不停控制节拍** —— 见 `Source/Inc/FOCController.hpp` 里
    //       `TimerManager::TIM_StopPWM()` 的长注释。这样 P1-7 想去重的意图得以保留，
    //       死锁也被解开，主循环这里**确实不需要**再兜底。
    //    完整证据链：`docs/G431_BOOT_INTERRUPT_DEADLOCK.md`
    FOC_PollVofaRawStream();
    APP_Loop();
    System_UpdateSlowADC(); // ??00ms???????TC??BUS

    // RGB?????IM2????????????????????

    // Check if zero point calibration is complete and needs to be saved
    // NOTE: Flash write will temporarily disable ALL interrupts (including TIM1 FOC)
    //       to prevent Flash access conflicts during programming
    if (FOC_save_zero_flag) {
      FOC_save_zero_flag = 0;  // Clear flag
      ConfigManager_SaveZeroPoint(FOC_mech_zero_u16);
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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

#ifdef  USE_FULL_ASSERT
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
