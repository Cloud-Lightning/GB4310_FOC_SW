#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "fdcan.h"
#include <stdint.h>

#define G431_FDCAN_TEST_RX_ID 0x520U
#define G431_FDCAN_TEST_TX_ID 0x521U
#define G431_FDCAN_TEST_DLC   8U

extern volatile uint16_t g_fdcan_rx_id;
extern volatile uint8_t g_fdcan_rx_data[G431_FDCAN_TEST_DLC];
extern volatile uint32_t g_fdcan_rx_count;
extern volatile uint32_t g_fdcan_tx_count;
extern volatile uint32_t g_fdcan_error_count;
extern volatile uint8_t g_fdcan_response_pending;
extern volatile uint8_t g_fdcan_last_rx_len;
extern volatile uint32_t g_fdcan_last_hal_error;
extern volatile uint32_t g_fdcan_last_psr;
extern volatile uint32_t g_fdcan_last_ecr;
extern volatile uint32_t g_fdcan_last_ir;
extern volatile uint32_t g_fdcan_last_ie;
extern volatile uint32_t g_fdcan_last_ile;
extern volatile uint32_t g_fdcan_last_cccr;
extern volatile uint32_t g_fdcan_last_nbtp;
extern volatile uint32_t g_fdcan_last_dbtp;
extern volatile uint32_t g_fdcan_last_ckdiv;
extern volatile uint32_t g_fdcan_last_txfqs;
extern volatile uint32_t g_fdcan_last_txbrp;
extern volatile uint32_t g_fdcan_last_txbto;
extern volatile uint32_t g_fdcan_last_txbcf;
extern volatile uint32_t g_fdcan_last_rxf0s;
extern volatile uint32_t g_fdcan_last_protocol_arb;
extern volatile uint32_t g_fdcan_last_protocol_data;
extern volatile uint32_t g_fdcan_last_rx_error;
extern volatile uint32_t g_fdcan_last_tx_error;
extern volatile uint32_t g_fdcan_poll_count;
extern volatile uint32_t g_fdcan_irq_count;
extern volatile uint32_t g_fdcan_loop_count;
extern volatile uint32_t g_fdcan_last_state;
extern volatile uint32_t g_fdcan_busoff_count;
extern volatile uint32_t g_fdcan_restart_count;
extern volatile uint32_t g_fdcan_recover_pending;
extern volatile uint32_t g_fdcan_nfault_state;
extern volatile uint32_t g_fdcan_sleep_wake_count;
extern volatile uint32_t g_fdcan_gpio_idr;
extern volatile uint32_t g_fdcan_rx_pin_state;
extern volatile uint32_t g_fdcan_rx_pin_last;
extern volatile uint32_t g_fdcan_rx_pin_sample_count;
extern volatile uint32_t g_fdcan_rx_pin_low_count;
extern volatile uint32_t g_fdcan_rx_pin_toggle_count;
extern volatile uint32_t g_fdcan_heartbeat_count;
extern volatile uint32_t g_fdcan_heartbeat_fail_count;
extern volatile uint8_t g_fdcan_heartbeat_enable;
extern volatile uint8_t g_fdcan_heartbeat_request;

void bsp_can_init(void);
uint8_t fdcan_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id,
                        const uint8_t *data, uint8_t len);
uint8_t fdcan_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t *rx_id,
                      uint8_t *buf);
void fdcan_poll(void);
void fdcan_note_loop(void);
void fdcan_debug_heartbeat(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FDCAN_H */
