#include "CalculationADC.hpp"
#include "Communication.hpp"
#include "Config.hpp"
#include "ConfigManager.hpp"
#include "FOCController.hpp"
#include "MusicPlayer.hpp"
#include "Adc.hpp"
#include "Pwm.hpp"
#include "Timer.hpp"
#include "Time.hpp"
#include "adc.h"
#include "Flash.hpp"
#include "spi.h"

#include <array>
#include <cmath>

extern "C" {
extern volatile float g_position_current_limit_A;
}

using namespace FOCControl::PatternSpace;

Communication::MT6816Sensor mt6816sensor(hspi1, GPIOB, GPIO_PIN_12);

namespace {

bool ReadAdc2Single(uint32_t channel, uint16_t &value) {
  (void)HAL_ADC_Stop(&hadc2);

  /* ★★★ 2026-10-06 修复「NTC 温度系统性偏低 20~40℃」★★★
   *
   * 现场：常温上报 −5~−2℃（反推 NTC = 37~44 kΩ），
   *   而 10K B3950 在室温 20~25℃ 应该只有 10~12.5 kΩ。
   *   用户确认"以前常温读 26~27℃ 是正常的" ⇒ 说明是**后来改坏的**。
   *
   * 定位到两个问题（都在这个函数里）：
   *
   * ① ★ADC2 从来没有被校准过★
   *    `HAL_ADCEx_Calibration_Start(&hadc1, ...)` 有（校准 ADC1），
   *    而 `Calibration_Start(&hadc2, ...)` 从第一次提交起就是【注释掉】的
   *    （见 git show 95a58a9:Source/Src/System.cpp）。全工程 grep
   *    `Calibration_Start` 只有一个命中。
   *    ADC 内部电容失配不校准会带来固定失调 ⇒ 正好是"系统性偏差"的表现。
   *    ⇒ 修法：在 `System_Start()` 里显式校准 ADC2（见下方）。
   *
   * ② ★这里把 ADC2 的时钟分频从 DIV12 改成了 DIV4★
   *    `Core/Src/adc.c:136` 里 MX_ADC2_Init() 配的是 ADC_CLOCK_ASYNC_DIV12，
   *    而这个函数每 100 ms 调一次，每次都把分频改成 DIV4 ⇒
   *    采样保持电容的充电时间被压缩（虽然 247.5 周期仍够，
   *    但配合"未校准"会让误差被放大）。
   *    ⇒ 修法：**不要在这里改分频/分辨率**，保持与 MX_ADC2_Init 一致。
   *      每次读只需要"切通道"而已。
   *
   * ⚠️ 保留了「Stop → 配置 → Start → 轮询 → Stop」这个结构（它能工作），
   *    但把会改变 ADC 模拟特性的字段去掉了。 */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV12;   /* ★ 与 adc.c 一致，别再改 */
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK) {
    return false;
  }

  ADC_ChannelConfTypeDef config = {};
  config.Channel = channel;
  config.Rank = ADC_REGULAR_RANK_1;
  config.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  config.SingleDiff = ADC_SINGLE_ENDED;
  config.OffsetNumber = ADC_OFFSET_NONE;
  config.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &config) != HAL_OK) {
    return false;
  }

  if (HAL_ADC_Start(&hadc2) != HAL_OK) {
    return false;
  }
  if (HAL_ADC_PollForConversion(&hadc2, 2U) != HAL_OK) {
    (void)HAL_ADC_Stop(&hadc2);
    return false;
  }

  value = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc2) & 0xFFFFU);
  (void)HAL_ADC_Stop(&hadc2);
  return true;
}

} // namespace

extern "C" {

void System_Start(void) {
  ConfigManager::Init();

  uint8_t node_id = MotorComm::GetLocalMotorId();
  (void)ConfigManager::LoadCANID(&node_id);
  MotorComm::Slave::setNodeId(node_id);

  MotorComm::Slave::init();
  MotorComm::Slave::registerReceivedID(MotorComm::Slave::getCurrentRxID());

  SystemConfig::InitializeFOCSystem();
  // One binary serves every node: joints favor quiet holding behavior, while
  // wheels retain the higher-bandwidth current loop required by balance
  // recovery. The CAN ID is already loaded from the per-board config page.
  if (node_id >= 1U && node_id <= 4U) {
    IdPID.configure(SystemConfig::JOINT_CURRENT_PID_PARAMS);
    IqPID.configure(SystemConfig::JOINT_CURRENT_PID_PARAMS);
    g_position_current_limit_A = 1.8f;
  } else {
    g_position_current_limit_A = 1.0f;
  }
  // Isolated default SIL profile after the real node ID is loaded.
  FOC_ApplySilJointCurrentProfile();
  SystemConfig::InitializeADC();

  uint16_t saved_zero = 0;
  if (ConfigManager::LoadZeroPoint(&saved_zero)) {
    FOCControl::PatternSpace::foc_data.Mech_Zero_u16 = saved_zero;
    FOCControl::PatternSpace::foc_data.Mech_Zero =
        static_cast<float>(saved_zero) * 360.0f / 65536.0f;
  }

  uint16_t saved_user_zero = 0;
  if (ConfigManager::LoadUserZero(&saved_user_zero)) {
    FOCControl::PatternSpace::foc_data.User_Zero_u16 = saved_user_zero;
    FOCControl::PatternSpace::foc_data.User_Zero_rad =
        FOCControl::PositionRawToRad(saved_user_zero);
    FOCControl::PatternSpace::foc_data.User_Zero_valid = true;
    FOCControl::PatternSpace::foc_data.Position_target =
        FOCControl::UserToMachinePosition(0.0f);
  }

  mt6816sensor.get_raw_value();
  mt6816sensor.get_angle();
  const float initial_angle = mt6816sensor.get_current_angle();
  const float zero_deg = FOCControl::PatternSpace::foc_data.Mech_Zero;
  mt6816sensor.set_continuous_angle_offset(initial_angle - zero_deg);

  static const Pwm main_pwm(PwmId::Main);
  static const Timer timebase_timer(TimerId::Timebase);
  static const Adc phase_adc(AdcId::Phase);

  static constexpr std::array<uint8_t, 3> kPhaseChannels = {1U, 2U, 3U};
  FOCControl::TimerManager::TIM_Init();
  (void)main_pwm.onEvent(FOC_OnPwmReload, nullptr);
  FOC_SetControlOutputArmed(0U);
  (void)phase_adc.routeInjectedTimer1Cc4();
  (void)phase_adc.configurePreemption(4U, kPhaseChannels, true);
  (void)phase_adc.onPreemption(FOC_OnPhaseAdc, nullptr);
  (void)phase_adc.startPreemption();
  FOCControl::TimerManager::Tim_StartInterrupt();

  (void)timebase_timer.onEvent(FOC_OnTimebaseElapsed, nullptr);
  (void)timebase_timer.start();

  adc_calculator->startCalibration();
  FOCControl::PatternSpace::foc_data.Ia_q15 = 0;
  FOCControl::PatternSpace::foc_data.Ib_q15 = 0;
  FOCControl::PatternSpace::foc_data.Ic_q15 = 0;
  FOCControl::PatternSpace::foc_data.ia_filter.reset();
  FOCControl::PatternSpace::foc_data.ib_filter.reset();
  FOCControl::PatternSpace::foc_data.ic_filter.reset();

  adc_calculator->Start_AdcInterrupt();

  /* ★★★ 2026-10-06 新增：校准 ADC2 ★★★
   * 为什么必须加：全工程 grep `Calibration_Start` 只有 ADC1 一处命中 ——
   *   ADC2 的校准从第一次提交起就是【注释掉】的
   *   （`git show 95a58a9:Source/Src/System.cpp`）：
   *       HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);  // 校准ADC1
   *       // HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED); // 校准ADC2
   *   ADC 内部采样保持电容的失配不校准 ⇒ 固定失调 ⇒
   *   表现为"NTC 温度系统性偏低 20~40℃"。
   *
   * ⚠️ 必须在【ADC2 处于禁用状态】时校准。本函数跑在 System_Start 早期，
   *    此时 MX_ADC2_Init() 刚跑完、还没开始任何转换 ⇒ 安全。
   * ⚠️ 校准只做一次；`ReadAdc2Single()` 里每次 Stop/Init/Start 不会清掉它。 */
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) {
    /* 校准失败不阻塞启动（原来 ADC1 的调用也没检查返回码），
     * 但把标志导出去，便于用调试器确认"到底校没校上"。 */
    extern volatile uint32_t g_adc2_cal_ok;
    g_adc2_cal_ok = 0U;
  } else {
    extern volatile uint32_t g_adc2_cal_ok;
    g_adc2_cal_ok = 1U;
  }

  const uint16_t startup_encoder_raw = mt6816sensor.get_raw_value();
  mt6816sensor.get_angle();
  {
    float init_pos = mt6816sensor.get_angle_absolute_rad(
        FOCControl::PatternSpace::foc_data.Mech_Zero);
    FOCControl::PatternSpace::foc_data.Mech_Angle_u16 =
        static_cast<uint16_t>(startup_encoder_raw << 2);
    FOCControl::PatternSpace::foc_data.Mech_Angle_rad = init_pos;
    FOC_UpdateEncoderStatusSnapshot(startup_encoder_raw, init_pos);
    FOCControl::initPositionPlanner(
        init_pos, FOCControl::PatternSpace::foc_data.Position_target);
  }

  FOC_SetControlOutputArmed(0U);
  FOCControl::PatternSpace::MODE = FOCControl::PatternSpace::NULL_MODE;
  FOCControl::PatternSpace::foc_data.enable_status = false;
  /* ⚠️ 这一句会关掉电机输出。它过去会**连带把 TIM1 计数器与更新中断一起停掉**
   *    （`forceOff()` → `bsp_pwm_force_off()` → `bsp_pwm_stop()`），
   *    而 20 kHz 中断是**唯一**的 CAN 收帧路径 ⇒ 上电即锁死。
   *    现已在 `TimerManager::TIM_StopPWM()` 内部统一修好（停输出、不停控制节拍），
   *    这里不需要再补任何东西。详见 FOCController.hpp 里 `TIM_StopPWM()` 的长注释，
   *    或 docs/G431_BOOT_INTERRUPT_DEADLOCK.md。 */
  FOCControl::TimerManager::TIM_StopPWM();
}

/* ============================================================================
 *  ★★★ NTC 温度两点标定（2026-10-06 新增）★★★
 * ============================================================================
 * 为什么要加：实测上报温度系统性偏低 20~40℃，而且**电路和公式都是对的**。
 *
 * 实测证据（`ntc_check.py`）：把上报温度反推成 NTC 阻值
 *     上报 -5℃  ⇒  NTC = 44.0 kΩ
 *     上报 -3℃  ⇒  NTC = 39.5 kΩ
 *     上报 -2℃  ⇒  NTC = 37.4 kΩ
 *     上报 -4℃  ⇒  NTC = 41.7 kΩ
 *     上报 -14℃ ⇒  NTC = 73.5 kΩ
 *     上报 -12℃ ⇒  NTC = 65.3 kΩ
 *   而 10K B3950 的 NTC 在【室温 20~25℃】应该只有 10~12.5 kΩ。
 *   反推 40 kΩ 对应 -5℃ —— 重庆十月的机房不可能。
 * ⇒ 说明 `ntc_raw` 整体偏大（约 1.6 倍），温度换算本身没错。
 *   可能是 ADC 参考/满量程与假设不符，或分压网络与原理图有出入。
 *
 * 修法（不猜硬件，用实测两点拟合，一劳永逸）：
 *     真实温度 = (算出来的温度 − T_CAL_A) × ((T_CAL_B − T_CAL_A)
 *                                            / (T_CAL_A_measured − T_CAL_B_measured))
 *              + T_CAL_A
 *   即"用两个已知温度点把增益和偏置一起标掉"。
 *
 * 【怎么用】
 *   ① 先量出真实环境温度 T_real_A（用温度计/热像仪），把 NTC_CAL_A_REAL 填进去
 *   ② 开机静置，从 USB CDC 读 `GET_STATUS` 的 TEMP= 字段 ⇒ 那是 T_meas_A
 *      把它填进 NTC_CAL_A_MEAS
 *   ③ 让电机热到一个较高的已知温度 T_real_B（例如用热风枪/或者跑热后
 *      用热像仪读），同样读 TEMP= 得 T_meas_B，填进去
 *   ④ 编译烧录 ⇒ 之后上报就准了
 *
 * ⚠️ 在标定之前：**不要用上报温度做任何安全判断**（它会告诉你"很凉快"，
 *    而电机可能已经烫手）。以手感/热像为准。
 * ⚠️ NTC_CAL_A_MEAS == NTC_CAL_B_MEAS 时（默认 0/0）标定不生效，
 *    退回原始换算 —— 保证没标定也不会算错。
 * ==========================================================================*/
static constexpr float NTC_CAL_A_REAL = 0.0f;    /* 点 A 的真实温度 ℃ */
static constexpr float NTC_CAL_A_MEAS = 0.0f;    /* 点 A 的未标定读数 ℃ */
static constexpr float NTC_CAL_B_REAL = 0.0f;    /* 点 B 的真实温度 ℃ */
static constexpr float NTC_CAL_B_MEAS = 0.0f;    /* 点 B 的未标定读数 ℃ */

/* 把未标定读数 t_raw(℃) 映射成标定后的温度；未标定时原样返回 */
static inline float NtcApplyCal(float t_raw) {
  const float dm = NTC_CAL_B_MEAS - NTC_CAL_A_MEAS;
  if (dm > -0.01f && dm < 0.01f) {
    return t_raw; /* 没标定 / 两点重合 ⇒ 不生效，避免除零 */
  }
  const float gain = (NTC_CAL_B_REAL - NTC_CAL_A_REAL) / dm;
  return NTC_CAL_A_REAL + (t_raw - NTC_CAL_A_MEAS) * gain;
}

/* 暴露原始值，便于标定与排查（调试器/CDC 可读） */
extern "C" volatile uint16_t g_ntc_raw_dbg = 0;
extern "C" volatile float g_ntc_temp_raw_dbg = 0.0f;
/* ADC2 校准是否成功（1 = 成功）—— 用于确认"到底校没校上" */
extern "C" volatile uint32_t g_adc2_cal_ok = 0U;

void System_UpdateSlowADC(void) {
  static uint32_t last_ms = 0;
  const uint32_t now = Time::millis();
  if (now - last_ms < 100U) {
    return;
  }
  last_ms = now;

  uint16_t vbus_raw = 0;
  uint16_t ntc_raw = 0;
  if (!ReadAdc2Single(ADC_CHANNEL_5, vbus_raw)) {
    return;
  }
  if (!ReadAdc2Single(ADC_CHANNEL_12, ntc_raw)) {
    return;
  }

  g_ntc_raw_dbg = ntc_raw;

  if (ntc_raw > 10U && ntc_raw < 4085U) {
    const float r_ntc =
        10000.0f * static_cast<float>(ntc_raw) /
        (4096.0f - static_cast<float>(ntc_raw));
    const float temp_k =
        1.0f / (1.0f / 298.15f + logf(r_ntc / 10000.0f) / 3950.0f);
    const float t_raw = temp_k - 273.15f;
    g_ntc_temp_raw_dbg = t_raw;
    FOCControl::PatternSpace::foc_data.ntc_temperature = NtcApplyCal(t_raw);
  } else {
    /* ⚠️ 原实现这里是"静默跳过" ⇒ ntc_temperature 永远保留初值 25.0℃，
     *    上报出去是 25−50 = −25，一个看起来"正常但很凉"的值，
     *    故障完全不可见（实测轮子两路读到 −9/−6℃ 就是这么来的）。
     *    现在改成写一个【明显的错误值】200℃，让人一眼看出"这个通道没采到"。 */
    g_ntc_temp_raw_dbg = 200.0f;
    FOCControl::PatternSpace::foc_data.ntc_temperature = 200.0f;
  }

  if (vbus_raw > 10U && vbus_raw < 4085U) {
    const float vbus_filtered =
        FOCControl::PatternSpace::foc_data.udc_filter.lowPassFilter(vbus_raw,
                                                                    0.3f);
    FOCControl::PatternSpace::foc_data.Udc =
        (vbus_filtered - 22.25f) / 57.45f;
  }
}

} // extern "C"
