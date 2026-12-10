#ifndef BSP_ADC2_H
#define BSP_ADC2_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

extern volatile uint16_t g_adc2_ntc_pb2_raw;
extern volatile uint16_t g_adc2_vbus_pc4_raw;
extern volatile uint32_t g_adc2_ntc_pb2_mv;
extern volatile uint32_t g_adc2_vbus_pc4_mv;
extern volatile float g_adc2_ntc_pb2_temp_c;
extern volatile float g_adc2_vbus_pc4_v;
extern volatile uint32_t g_adc2_sample_count;
extern volatile uint32_t g_adc2_error_count;
extern volatile uint32_t g_adc2_last_hal_error;
extern volatile uint32_t g_key_pc10_level;
extern volatile uint32_t g_key_pc10_pressed;
extern volatile uint32_t g_key_pc10_sample_count;
extern volatile uint32_t g_key_pc10_low_count;
extern volatile uint32_t g_key_pc10_press_count;

void bsp_adc2_init(void);
void bsp_adc2_poll(void);
void bsp_key_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ADC2_H */
