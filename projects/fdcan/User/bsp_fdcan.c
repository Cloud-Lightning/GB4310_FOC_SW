#include "bsp_fdcan.h"
#include "main.h"
#include <string.h>

volatile uint16_t g_fdcan_rx_id = 0U;
volatile uint8_t g_fdcan_rx_data[G431_FDCAN_TEST_DLC] = {0U};
volatile uint32_t g_fdcan_rx_count = 0U;
volatile uint32_t g_fdcan_tx_count = 0U;
volatile uint32_t g_fdcan_error_count = 0U;
volatile uint8_t g_fdcan_response_pending = 0U;
volatile uint8_t g_fdcan_last_rx_len = 0U;
volatile uint32_t g_fdcan_last_hal_error = 0U;
volatile uint32_t g_fdcan_last_psr = 0U;
volatile uint32_t g_fdcan_last_ecr = 0U;
volatile uint32_t g_fdcan_last_ir = 0U;
volatile uint32_t g_fdcan_last_ie = 0U;
volatile uint32_t g_fdcan_last_ile = 0U;
volatile uint32_t g_fdcan_last_cccr = 0U;
volatile uint32_t g_fdcan_last_nbtp = 0U;
volatile uint32_t g_fdcan_last_dbtp = 0U;
volatile uint32_t g_fdcan_last_ckdiv = 0U;
volatile uint32_t g_fdcan_last_txfqs = 0U;
volatile uint32_t g_fdcan_last_txbrp = 0U;
volatile uint32_t g_fdcan_last_txbto = 0U;
volatile uint32_t g_fdcan_last_txbcf = 0U;
volatile uint32_t g_fdcan_last_rxf0s = 0U;
volatile uint32_t g_fdcan_last_protocol_arb = 0U;
volatile uint32_t g_fdcan_last_protocol_data = 0U;
volatile uint32_t g_fdcan_last_rx_error = 0U;
volatile uint32_t g_fdcan_last_tx_error = 0U;
volatile uint32_t g_fdcan_poll_count = 0U;
volatile uint32_t g_fdcan_irq_count = 0U;
volatile uint32_t g_fdcan_loop_count = 0U;
volatile uint32_t g_fdcan_last_state = 0U;
volatile uint32_t g_fdcan_busoff_count = 0U;
volatile uint32_t g_fdcan_restart_count = 0U;
volatile uint32_t g_fdcan_recover_pending = 0U;
volatile uint32_t g_fdcan_nfault_state = 0U;
volatile uint32_t g_fdcan_sleep_wake_count = 0U;
volatile uint32_t g_fdcan_gpio_idr = 0U;
volatile uint32_t g_fdcan_rx_pin_state = 0U;
volatile uint32_t g_fdcan_rx_pin_last = 0U;
volatile uint32_t g_fdcan_rx_pin_sample_count = 0U;
volatile uint32_t g_fdcan_rx_pin_low_count = 0U;
volatile uint32_t g_fdcan_rx_pin_toggle_count = 0U;
volatile uint32_t g_fdcan_heartbeat_count = 0U;
volatile uint32_t g_fdcan_heartbeat_fail_count = 0U;
volatile uint8_t g_fdcan_heartbeat_enable = 0U;
volatile uint8_t g_fdcan_heartbeat_request = 0U;

static void fdcan_update_debug_registers(FDCAN_HandleTypeDef *hfdcan)
{
  FDCAN_ProtocolStatusTypeDef protocol_status = {0};
  FDCAN_ErrorCountersTypeDef error_counters = {0};

  if ((hfdcan == NULL) || (hfdcan->Instance == NULL)) {
    return;
  }

  g_fdcan_last_hal_error = hfdcan->ErrorCode;
  g_fdcan_last_state = (uint32_t)HAL_FDCAN_GetState(hfdcan);
  g_fdcan_last_psr = hfdcan->Instance->PSR;
  g_fdcan_last_ecr = hfdcan->Instance->ECR;
  g_fdcan_last_ir = hfdcan->Instance->IR;
  g_fdcan_last_ie = hfdcan->Instance->IE;
  g_fdcan_last_ile = hfdcan->Instance->ILE;
  g_fdcan_last_cccr = hfdcan->Instance->CCCR;
  g_fdcan_last_nbtp = hfdcan->Instance->NBTP;
  g_fdcan_last_dbtp = hfdcan->Instance->DBTP;
  g_fdcan_last_ckdiv = FDCAN_CONFIG->CKDIV;
  g_fdcan_last_txfqs = hfdcan->Instance->TXFQS;
  g_fdcan_last_txbrp = hfdcan->Instance->TXBRP;
  g_fdcan_last_txbto = hfdcan->Instance->TXBTO;
  g_fdcan_last_txbcf = hfdcan->Instance->TXBCF;
  g_fdcan_last_rxf0s = hfdcan->Instance->RXF0S;
  g_fdcan_nfault_state = (uint32_t)HAL_GPIO_ReadPin(nFAULT_GPIO_Port,
                                                    nFAULT_Pin);
  g_fdcan_gpio_idr = GPIOB->IDR;
  g_fdcan_rx_pin_state = (g_fdcan_gpio_idr & GPIO_PIN_8) != 0U ? 1U : 0U;

  if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status) == HAL_OK) {
    g_fdcan_last_protocol_arb = protocol_status.LastErrorCode;
    g_fdcan_last_protocol_data = protocol_status.DataLastErrorCode;
  }

  if (HAL_FDCAN_GetErrorCounters(hfdcan, &error_counters) == HAL_OK) {
    g_fdcan_last_rx_error = error_counters.RxErrorCnt;
    g_fdcan_last_tx_error = error_counters.TxErrorCnt;
  }
}

static void fdcan_sample_rx_pin(void)
{
  uint32_t state;

  g_fdcan_gpio_idr = GPIOB->IDR;
  state = (g_fdcan_gpio_idr & GPIO_PIN_8) != 0U ? 1U : 0U;

  if (g_fdcan_rx_pin_sample_count == 0U) {
    g_fdcan_rx_pin_last = state;
  } else if (state != g_fdcan_rx_pin_last) {
    g_fdcan_rx_pin_toggle_count++;
    g_fdcan_rx_pin_last = state;
  }

  if (state == 0U) {
    g_fdcan_rx_pin_low_count++;
  }

  g_fdcan_rx_pin_state = state;
  g_fdcan_rx_pin_sample_count++;
}

static void fdcan_wake_transceiver(void)
{
  HAL_GPIO_WritePin(SLEEP_GPIO_Port, SLEEP_Pin, GPIO_PIN_RESET);
  HAL_Delay(100U);
  HAL_GPIO_WritePin(SLEEP_GPIO_Port, SLEEP_Pin, GPIO_PIN_SET);
  HAL_Delay(2U);
  g_fdcan_sleep_wake_count++;
}

static void fdcan_recover_if_needed(FDCAN_HandleTypeDef *hfdcan)
{
  uint32_t psr;
  uint32_t cccr;

  if ((hfdcan == NULL) || (hfdcan->Instance == NULL)) {
    return;
  }

  psr = hfdcan->Instance->PSR;
  cccr = hfdcan->Instance->CCCR;

  if (((psr & FDCAN_PSR_BO) == 0U) &&
      ((cccr & FDCAN_CCCR_INIT) == 0U) &&
      (g_fdcan_recover_pending == 0U)) {
    return;
  }

  if ((psr & FDCAN_PSR_BO) != 0U) {
    g_fdcan_busoff_count++;
  }

  g_fdcan_recover_pending = 0U;
  g_fdcan_restart_count++;

  (void)HAL_FDCAN_AbortTxRequest(hfdcan, FDCAN_TX_BUFFER0 |
                                             FDCAN_TX_BUFFER1 |
                                             FDCAN_TX_BUFFER2);

  if (HAL_FDCAN_GetState(hfdcan) == HAL_FDCAN_STATE_BUSY) {
    (void)HAL_FDCAN_Stop(hfdcan);
  }

  if (HAL_FDCAN_GetState(hfdcan) == HAL_FDCAN_STATE_ERROR) {
    hfdcan->State = HAL_FDCAN_STATE_READY;
  }

  if (HAL_FDCAN_GetState(hfdcan) == HAL_FDCAN_STATE_READY) {
    hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;
    (void)HAL_FDCAN_Start(hfdcan);
  }

  fdcan_update_debug_registers(hfdcan);
}

static void fdcan_store_rx_frame(uint16_t rx_id, const uint8_t *rx_buf,
                                 uint8_t len)
{
  g_fdcan_rx_id = rx_id;
  g_fdcan_last_rx_len = len;
  memcpy((void *)g_fdcan_rx_data, rx_buf, G431_FDCAN_TEST_DLC);

  if ((rx_id == G431_FDCAN_TEST_RX_ID) && (len == G431_FDCAN_TEST_DLC)) {
    g_fdcan_rx_count++;
    g_fdcan_response_pending = 1U;
    HAL_GPIO_TogglePin(LED_OUT_GPIO_Port, LED_OUT_Pin);
  } else {
    g_fdcan_error_count++;
  }
}

static uint32_t fdcan_len_to_dlc(uint8_t len)
{
  switch (len) {
  case 0U:
    return FDCAN_DLC_BYTES_0;
  case 1U:
    return FDCAN_DLC_BYTES_1;
  case 2U:
    return FDCAN_DLC_BYTES_2;
  case 3U:
    return FDCAN_DLC_BYTES_3;
  case 4U:
    return FDCAN_DLC_BYTES_4;
  case 5U:
    return FDCAN_DLC_BYTES_5;
  case 6U:
    return FDCAN_DLC_BYTES_6;
  case 7U:
    return FDCAN_DLC_BYTES_7;
  case 8U:
    return FDCAN_DLC_BYTES_8;
  default:
    return 0xFFFFFFFFU;
  }
}

static uint8_t fdcan_dlc_to_len(uint32_t dlc)
{
  switch (dlc) {
  case FDCAN_DLC_BYTES_0:
    return 0U;
  case FDCAN_DLC_BYTES_1:
    return 1U;
  case FDCAN_DLC_BYTES_2:
    return 2U;
  case FDCAN_DLC_BYTES_3:
    return 3U;
  case FDCAN_DLC_BYTES_4:
    return 4U;
  case FDCAN_DLC_BYTES_5:
    return 5U;
  case FDCAN_DLC_BYTES_6:
    return 6U;
  case FDCAN_DLC_BYTES_7:
    return 7U;
  case FDCAN_DLC_BYTES_8:
    return 8U;
  default:
    return 0U;
  }
}

static void can_filter_init(void)
{
  FDCAN_FilterTypeDef filter = {0};

  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x000U;
  filter.FilterID2 = 0x000U;

  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK) {
    Error_Handler();
  }

}

void bsp_can_init(void)
{
  fdcan_wake_transceiver();
  can_filter_init();

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                         FDCAN_IT_RX_FIFO0_FULL |
                                         FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                         FDCAN_IT_ARB_PROTOCOL_ERROR |
                                         FDCAN_IT_DATA_PROTOCOL_ERROR |
                                         FDCAN_IT_ERROR_WARNING |
                                         FDCAN_IT_ERROR_PASSIVE |
                                         FDCAN_IT_BUS_OFF,
                                     0U) != HAL_OK) {
    Error_Handler();
  }

  fdcan_update_debug_registers(&hfdcan1);
}

uint8_t fdcan_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id,
                        const uint8_t *data, uint8_t len)
{
  FDCAN_TxHeaderTypeDef tx_header = {0};
  uint32_t dlc = fdcan_len_to_dlc(len);

  if ((hfdcan == NULL) || (data == NULL) || (dlc == 0xFFFFFFFFU)) {
    g_fdcan_error_count++;
    fdcan_update_debug_registers(hfdcan);
    return 1U;
  }

  fdcan_recover_if_needed(hfdcan);

  if ((HAL_FDCAN_GetState(hfdcan) != HAL_FDCAN_STATE_BUSY) ||
      ((hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U)) {
    g_fdcan_error_count++;
    fdcan_update_debug_registers(hfdcan);
    return 1U;
  }

  tx_header.Identifier = id;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = dlc;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  if (hfdcan->Init.FrameFormat == FDCAN_FRAME_CLASSIC) {
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  } else {
    tx_header.BitRateSwitch = FDCAN_BRS_ON;
    tx_header.FDFormat = FDCAN_FD_CAN;
  }
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, (uint8_t *)data) !=
      HAL_OK) {
    g_fdcan_error_count++;
    fdcan_update_debug_registers(hfdcan);
    return 1U;
  }

  g_fdcan_tx_count++;
  fdcan_update_debug_registers(hfdcan);
  return 0U;
}

uint8_t fdcan_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t *rx_id,
                      uint8_t *buf)
{
  FDCAN_RxHeaderTypeDef rx_header = {0};

  if ((hfdcan == NULL) || (rx_id == NULL) || (buf == NULL)) {
    g_fdcan_error_count++;
    fdcan_update_debug_registers(hfdcan);
    return 0U;
  }

  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, buf) !=
      HAL_OK) {
    g_fdcan_error_count++;
    fdcan_update_debug_registers(hfdcan);
    return 0U;
  }

  *rx_id = (uint16_t)rx_header.Identifier;
  fdcan_update_debug_registers(hfdcan);
  return fdcan_dlc_to_len(rx_header.DataLength);
}

void fdcan_poll(void)
{
  uint8_t rx_buf[G431_FDCAN_TEST_DLC] = {0U};
  uint16_t rx_id = 0U;
  uint8_t len = 0U;

  fdcan_update_debug_registers(&hfdcan1);
  fdcan_recover_if_needed(&hfdcan1);

  if ((hfdcan1.Instance->RXF0S & FDCAN_RXF0S_F0FL) == 0U) {
    return;
  }

  g_fdcan_poll_count++;
  len = fdcan_receive(&hfdcan1, &rx_id, rx_buf);
  fdcan_store_rx_frame(rx_id, rx_buf, len);
}

void fdcan_note_loop(void)
{
  g_fdcan_loop_count++;
  fdcan_sample_rx_pin();
  fdcan_recover_if_needed(&hfdcan1);

  if ((g_fdcan_loop_count & 0x3FFU) == 0U) {
    fdcan_update_debug_registers(&hfdcan1);
  }
}

void fdcan_debug_heartbeat(void)
{
  static uint32_t last_tick = 0U;
  uint8_t tx_data[G431_FDCAN_TEST_DLC] = {0xA5U, 1U, 2U, 3U, 4U, 5U, 6U, 7U};
  uint32_t now = HAL_GetTick();

  if ((g_fdcan_heartbeat_enable == 0U) &&
      (g_fdcan_heartbeat_request == 0U)) {
    return;
  }

  if ((g_fdcan_heartbeat_enable != 0U) && ((now - last_tick) < 100U)) {
    return;
  }

  g_fdcan_heartbeat_request = 0U;
  last_tick = now;
  tx_data[1] = (uint8_t)g_fdcan_heartbeat_count;

  if (fdcan_send_data(&hfdcan1, G431_FDCAN_TEST_TX_ID, tx_data,
                      sizeof(tx_data)) == 0U) {
    g_fdcan_heartbeat_count++;
  } else {
    g_fdcan_heartbeat_fail_count++;
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs)
{
  uint8_t rx_buf[G431_FDCAN_TEST_DLC] = {0U};
  uint16_t rx_id = 0U;
  uint8_t len = 0U;

  if ((hfdcan != &hfdcan1) ||
      ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)) {
    fdcan_update_debug_registers(hfdcan);
    return;
  }

  g_fdcan_irq_count++;
  len = fdcan_receive(hfdcan, &rx_id, rx_buf);
  fdcan_store_rx_frame(rx_id, rx_buf, len);
  fdcan_update_debug_registers(hfdcan);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
  if (hfdcan == &hfdcan1) {
    g_fdcan_error_count++;
    fdcan_update_debug_registers(hfdcan);
  }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                   uint32_t ErrorStatusITs)
{
  if (hfdcan == &hfdcan1) {
    g_fdcan_error_count++;
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U) {
      g_fdcan_recover_pending = 1U;
    }
    fdcan_update_debug_registers(hfdcan);
  }
}
