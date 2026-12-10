#include "bsp_adc2.h"
#include "adc.h"
#include "stm32g4xx_hal.h"
#include <math.h>

#define BSP_ADC2_VDDA_MV          3300U
#define BSP_ADC2_MAX_RAW          4095U
#define BSP_ADC2_SAMPLE_PERIOD_MS 20U
#define BSP_ADC2_POLL_TIMEOUT_MS  2U
#define BSP_ADC2_NTC_R_PULLUP     10000.0f
#define BSP_ADC2_NTC_R0           10000.0f
#define BSP_ADC2_NTC_T0_K         298.15f
#define BSP_ADC2_NTC_BETA         3950.0f
#define BSP_ADC2_VBUS_FILTER_A    0.3f
#define BSP_ADC2_VBUS_RAW_OFFSET  22.25f
#define BSP_ADC2_VBUS_RAW_PER_V   57.45f

volatile uint16_t g_adc2_ntc_pb2_raw = 0U;
volatile uint16_t g_adc2_vbus_pc4_raw = 0U;
volatile uint32_t g_adc2_ntc_pb2_mv = 0U;
volatile uint32_t g_adc2_vbus_pc4_mv = 0U;
volatile float g_adc2_ntc_pb2_temp_c = 0.0f;
volatile float g_adc2_vbus_pc4_v = 0.0f;
volatile uint32_t g_adc2_sample_count = 0U;
volatile uint32_t g_adc2_error_count = 0U;
volatile uint32_t g_adc2_last_hal_error = 0U;
volatile uint32_t g_key_pc10_level = 1U;
volatile uint32_t g_key_pc10_pressed = 0U;
volatile uint32_t g_key_pc10_sample_count = 0U;
volatile uint32_t g_key_pc10_low_count = 0U;
volatile uint32_t g_key_pc10_press_count = 0U;
static float g_adc2_vbus_pc4_filtered_raw = 0.0f;
static uint32_t key_pc10_last_pressed = 0U;

static uint32_t adc2_raw_to_mv(uint16_t raw)
{
  return ((uint32_t)raw * BSP_ADC2_VDDA_MV) / BSP_ADC2_MAX_RAW;
}

static void adc2_update_ntc_temperature(uint16_t raw)
{
  float raw_f;
  float r_ntc;
  float temp_k;

  if ((raw <= 10U) || (raw >= 4085U)) {
    return;
  }

  raw_f = (float)raw;
  r_ntc = BSP_ADC2_NTC_R_PULLUP * raw_f / (4096.0f - raw_f);
  temp_k = 1.0f / ((1.0f / BSP_ADC2_NTC_T0_K) +
                   (logf(r_ntc / BSP_ADC2_NTC_R0) / BSP_ADC2_NTC_BETA));
  g_adc2_ntc_pb2_temp_c = temp_k - 273.15f;
}

static void adc2_update_vbus_voltage(uint16_t raw)
{
  float raw_f;

  if ((raw <= 10U) || (raw >= 4085U)) {
    return;
  }

  raw_f = (float)raw;
  if (g_adc2_sample_count == 0U) {
    g_adc2_vbus_pc4_filtered_raw = raw_f;
  } else {
    g_adc2_vbus_pc4_filtered_raw =
        (BSP_ADC2_VBUS_FILTER_A * raw_f) +
        ((1.0f - BSP_ADC2_VBUS_FILTER_A) * g_adc2_vbus_pc4_filtered_raw);
  }

  g_adc2_vbus_pc4_v =
      (g_adc2_vbus_pc4_filtered_raw - BSP_ADC2_VBUS_RAW_OFFSET) /
      BSP_ADC2_VBUS_RAW_PER_V;
}

static uint8_t adc2_read_channel(uint32_t channel, uint16_t *raw)
{
  ADC_ChannelConfTypeDef config = {0};
  HAL_StatusTypeDef status;

  if (raw == NULL) {
    g_adc2_error_count++;
    return 1U;
  }

  (void)HAL_ADC_Stop(&hadc2);

  config.Channel = channel;
  config.Rank = ADC_REGULAR_RANK_1;
  config.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  config.SingleDiff = ADC_SINGLE_ENDED;
  config.OffsetNumber = ADC_OFFSET_NONE;
  config.Offset = 0U;
  config.OffsetSign = ADC_OFFSET_SIGN_NEGATIVE;
  config.OffsetSaturation = DISABLE;

  status = HAL_ADC_ConfigChannel(&hadc2, &config);
  if (status != HAL_OK) {
    g_adc2_error_count++;
    g_adc2_last_hal_error = hadc2.ErrorCode;
    return 1U;
  }

  status = HAL_ADC_Start(&hadc2);
  if (status != HAL_OK) {
    g_adc2_error_count++;
    g_adc2_last_hal_error = hadc2.ErrorCode;
    return 1U;
  }

  status = HAL_ADC_PollForConversion(&hadc2, BSP_ADC2_POLL_TIMEOUT_MS);
  if (status != HAL_OK) {
    (void)HAL_ADC_Stop(&hadc2);
    g_adc2_error_count++;
    g_adc2_last_hal_error = hadc2.ErrorCode;
    return 1U;
  }

  *raw = (uint16_t)HAL_ADC_GetValue(&hadc2);
  (void)HAL_ADC_Stop(&hadc2);
  g_adc2_last_hal_error = hadc2.ErrorCode;

  return 0U;
}

void bsp_adc2_init(void)
{
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) {
    g_adc2_error_count++;
    g_adc2_last_hal_error = hadc2.ErrorCode;
  }
}

void bsp_adc2_poll(void)
{
  static uint32_t last_tick = 0U;
  uint32_t now = HAL_GetTick();
  uint16_t ntc_raw = 0U;
  uint16_t vbus_raw = 0U;

  if ((now - last_tick) < BSP_ADC2_SAMPLE_PERIOD_MS) {
    return;
  }
  last_tick = now;

  if (adc2_read_channel(ADC_CHANNEL_12, &ntc_raw) == 0U) {
    g_adc2_ntc_pb2_raw = ntc_raw;
    g_adc2_ntc_pb2_mv = adc2_raw_to_mv(ntc_raw);
    adc2_update_ntc_temperature(ntc_raw);
  }

  if (adc2_read_channel(ADC_CHANNEL_5, &vbus_raw) == 0U) {
    g_adc2_vbus_pc4_raw = vbus_raw;
    g_adc2_vbus_pc4_mv = adc2_raw_to_mv(vbus_raw);
    adc2_update_vbus_voltage(vbus_raw);
  }

  g_adc2_sample_count++;
}

void bsp_key_poll(void)
{
  uint32_t pressed;

  g_key_pc10_level = (uint32_t)HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin);
  pressed = (g_key_pc10_level == GPIO_PIN_RESET) ? 1U : 0U;

  if (pressed != 0U) {
    g_key_pc10_low_count++;
  }

  if ((pressed != 0U) && (key_pc10_last_pressed == 0U)) {
    g_key_pc10_press_count++;
  }

  key_pc10_last_pressed = pressed;
  g_key_pc10_pressed = pressed;
  g_key_pc10_sample_count++;
}
