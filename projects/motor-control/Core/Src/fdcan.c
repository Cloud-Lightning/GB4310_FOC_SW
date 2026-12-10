/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    fdcan.c
 * @brief   This file provides code for the configuration
 *          of the FDCAN instances.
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
#include "fdcan.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

FDCAN_HandleTypeDef hfdcan1;

/* FDCAN1 init function */
void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = ENABLE;
  hfdcan1.Init.NominalPrescaler = 5;
  hfdcan1.Init.NominalSyncJumpWidth = 2;
  hfdcan1.Init.NominalTimeSeg1 = 28;
  hfdcan1.Init.NominalTimeSeg2 = 5;
  hfdcan1.Init.DataPrescaler = 5;
  hfdcan1.Init.DataSyncJumpWidth = 2;
  hfdcan1.Init.DataTimeSeg1 = 13;
  hfdcan1.Init.DataTimeSeg2 = 3;
  hfdcan1.Init.StdFiltersNbr = 2;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */
  /* ⚠️ 2026-10-06 试过打开 TDC（发送延迟补偿）来救 6 号板 —— **无效，已回退**。
   *    验证过程记录在此，供以后参考：
   *      · 配置本身是**正确**的：G4 的 TDCR 位域与 H7 相反 ——
   *          FDCAN_TDCR_TDCF_Pos = 0（bits[6:0]）
   *          FDCAN_TDCR_TDCO_Pos = 8（bits[14:8]）  ← 注意！H7 是 TDCO 在低位
   *        所以 HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 13, 0) 写出
   *        TDCR = 0x00000D00（TDCO=13, TDCF=0），实测读回一致 ✅
   *      · 但 6 号板仍然 TEC=248 / TXBTO=0 / CCCR 卡 INIT
   *      ⇒ **TDC 不是它的根因。**
   *
   *    理论依据仍然成立（ISO 11898-1 / Bosch：数据段 ≥1 Mbit/s 建议使能 TDC；
   *    本设计数据段 2 Mbit/s 且两侧 TDC 都关着，见 H7_G431_COMM_FLOW.md §1.2）。
   *    将来若出现"偶发位错误 → 错误帧 → 有效带宽骤降"，可以把下面两行打开试：
   *        HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 13, 0);
   *        HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);
   *    TDCO 取值：收发器环路延迟 ÷ 数据段 tq（G431 数据段 tq = 5/170MHz = 29.41 ns），
   *    TDCO=13 → ≈382 ns。可依次试 8 (~235ns) / 13 / 16 (~470ns)。*/
  /* USER CODE END FDCAN1_Init 2 */

}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  if(fdcanHandle->Instance==FDCAN1)
  {
  /* USER CODE BEGIN FDCAN1_MspInit 0 */

  /* USER CODE END FDCAN1_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    /* FDCAN1 clock enable */
    __HAL_RCC_FDCAN_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**FDCAN1 GPIO Configuration
    PB8-BOOT0     ------> FDCAN1_RX
    PB9     ------> FDCAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    /* ⚠️ 2026-10-06 试过改成 GPIO_SPEED_FREQ_VERY_HIGH 来救 6 号板 —— **无效，已回退**。
     *    原因分析记录在此，供以后遇到"余量不足型"CAN-FD 故障时参考：
     *      CAN-FD 数据段 2 Mbit/s（位宽 500 ns），TX 引脚若走低速压摆率，边沿变缓会吃余量。
     *      两侧原来都是 LOW（CubeMX 默认），5 块板勉强能撑。
     *      实测：改成 VERY_HIGH 后 6 号板仍然 TEC=248 / TXBTO=0 / CCCR 卡 INIT
     *      ⇒ **不是压摆率的问题，6 号板是硬件故障（收发器 TX 路径）。**
     *    如果将来其它板也出现"能收不能发"，可以再考虑这一项。*/
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* FDCAN1 interrupt Init */
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  /* USER CODE BEGIN FDCAN1_MspInit 1 */

  /* USER CODE END FDCAN1_MspInit 1 */
  }
}

void HAL_FDCAN_MspDeInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  if(fdcanHandle->Instance==FDCAN1)
  {
  /* USER CODE BEGIN FDCAN1_MspDeInit 0 */

  /* USER CODE END FDCAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_FDCAN_CLK_DISABLE();

    /**FDCAN1 GPIO Configuration
    PB8-BOOT0     ------> FDCAN1_RX
    PB9     ------> FDCAN1_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8|GPIO_PIN_9);

    /* FDCAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
  /* USER CODE BEGIN FDCAN1_MspDeInit 1 */

  /* USER CODE END FDCAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
