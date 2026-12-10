#pragma once

// ADC配置
#include "CalculationADC.hpp"
#include <stdint.h>

// ==================== 调试开关 ====================
// 本地调试时（不接CAN）打开此宏，禁用FDCAN断线检测，允许手动设置目标值
// 正常CAN通信时注释掉此行
// #define DEBUG_NO_CAN
#define ADC_RESOLUTION 4096.0f      // 12位ADC分辨率
#define ADC_REF_VOLTAGE 3.3f        // 3.3V
#define VOLTAGE_DIVIDER_RATIO 20.0f // 电压分压比
#define SHUNT_RESISTANCE 0.005f     // 分流电阻阻值
#define CURRENT_AMP_GAIN 20.0f      // 电流放大倍数

extern volatile uint32_t foc_execution_cycles;
extern volatile float foc_execution_us;
extern volatile uint32_t max_execution_cycles;
extern volatile float max_execution_us;

// 校准参数
#define CALIBRATION_SAMPLES 128
#define RATIO 1.0f
#define SQRT_3 1.73205080756887729f
#define SQRT_3_OVER_2 0.86602540378443871f
#define SQRT_3_OVER_2_Q15 28378 // 0.866 * 32768
#define HALF_Q15 16384          // 0.5 * 32768
#define ONE_Q15 32767           // 1.0 * 32768

#define M_PI 3.14159265358979323846f
#define M_2PI 6.28318530717958647692f
#define M_3PI 9.42477796076937971538f

const int32_t PWM_PERIOD = 4250;

// 在 Config.hpp 中添加基准值定义
#define BASE_VOLTAGE 24.5f // 基准电压（根据系统设计选择）
// Signed ADC full scale around VREF/2.  The schematic uses a 5 mOhm shunt
// and a non-inverting current-sense gain of 20, so +/-2048 ADC counts map to
// +/-16.5 A.  Keeping this scale consistent with the existing ADC << 4 Q15
// conversion makes all current targets and feedback use real amperes.
#define BASE_CURRENT                                                           \
  ((ADC_REF_VOLTAGE * 0.5f) / (SHUNT_RESISTANCE * CURRENT_AMP_GAIN))
// 25kHz控制频率配置
#define BASE_FREQUENCY 20000.0f
#define BASE_TS (1.0f / BASE_FREQUENCY) // 50us
#define BASE_SPEED 1028.0f              // 基准转速（RPM）
#define BASE_RADIAN M_2PI

#define BASE_TORQUE 0.25f // 基准力矩（Nm）
#define BASE_POWER 20.0f  // 基准功率（W）

// 角度360
#define BASE_ANGLE 360.0f

// 截至频率
#define BASE_CUTOFF 20.0f

// 👇 提前包含定义了 FOCControl 的头文件
#include "FOCController.hpp"
#include "MusicPlayer.hpp"
#include "PIDController.hpp"

namespace SystemConfig {

// ==================== 系统常量配置 ====================
inline constexpr uint32_t SYSTEM_INIT_DELAY_MS = 1000;
inline constexpr float SYSTEM_BASE_VOLTAGE = 15.0f;
inline constexpr uint8_t MOTOR_POLE_PAIRS = 14;
inline constexpr float OPENLOOP_DELTA_ANGLE = 0.005f;

// ==================== FOC 默认参数 ====================
// Config.hpp 中无需更改
inline constexpr FOCControl::PatternSpace::FOCData DEFAULT_FOC_DATA = {
    .Ualpha_q15 = 0, // Ua_q15
    .Ubeta_q15 = 0,  // Ub_q15
    .Uq_q15 = 0,     //
    .Ud_q15 = 0,
    .Ialpha_q15 = 0,
    .Ibeta_q15 = 0,
    .Id_q15 = 0,
    .Iq_q15 = 0,
    .Ia_q15 = 0,
    .Ib_q15 = 0,
    .Ic_q15 = 0,
    .dA = 0,
    .dB = 0,
    .dC = 0,
    .dA_q15 = 0,
    .dB_q15 = 0,
    .dC_q15 = 0,
    .Ts = BASE_TS,
    .Elec_Angle_u16 = 0,
    .Mech_Angle = 0.0f,
    .Mech_Angle_u16 = 0,
    .Mech_Zero = 0.0f,
    .Mech_Zero_u16 = 0,
    .User_Zero_u16 = 0,
    .User_Zero_rad = 0.0f,
    .User_Zero_valid = false,
    .pole_pairs = MOTOR_POLE_PAIRS,
    .Delta_Angle = OPENLOOP_DELTA_ANGLE,
    .Delta_Angle_u16 =
        static_cast<uint16_t>(OPENLOOP_DELTA_ANGLE * 65536.0f / 360.0f),
    .Speed = 0,
    .Speed_target = 0.0f, // safe default: no motion until commanded
    .real_speed = 0.0f,
    .Position_target = 0.0f, // safe default: initialized to current position at runtime
    .Mech_Angle_rad = 0.0f,     // 🆕 当前角度初始值（弧度）
    .Id_target = 0.0f,
    .Iq_target = 0.0f,
    .Vbattery = 12.0f,
    .Udc = 0.0f,
    .music_index = 0,
    .music_counter = 0,
    .audio_angle_offset = 0.0f,
    .music_playing = false,
    .Ia_A = 0.0f,
    .Ib_A = 0.0f,
    .Ic_A = 0.0f,
    .Udc_V = 0.0f,
    .REF3033 = 0,
    .ia_filter = Filter(),
    .ib_filter = Filter(),
    .ic_filter = Filter(),
    .udc_filter = Filter(),
    .vbattery_filter = Filter(),
    .ntc_filter = Filter(),
    .ntc_temperature = 25.0f,
    .Uq_pu = 0.0f,
    .Ud_pu = 0.0f,
    .Torque_target = 0.0f,
    .Torque_actual = 0.0f,
    .Mit_Iq_ff = 0.0f,
    .Mit_Kp_Iq_per_rad = 0.0f,
    .Mit_Kd_Iq_s_per_rad = 0.0f,
    .Mit_Iq_limit = 0.0f,
    .Mit_Command_sequence = 0U,
    .Mit_Command_valid = false,
    .enable_status = false,
    .driver_fault = false};

// CalibrationData 的完整初始化
inline constexpr FOCControl::PatternSpace::CalibrationData DEFAULT_CALIB_DATA =
    {.Calib_Counts = 0,
     .Calib_Time = 15000,
     .Sample_Count = 0,
     .Sample_Time = 1024,
     .Calib_Ud = 2.0f,
     .Calib_Uq = 0,
     .Calib_Angle = 0.0f,
     .Calib_Raw_value = 0,
     .Current_Value = 0.0f,
     .Mode_Switch = 0};

// Motor_Data 的完整初始化（GB4310电机参数）
inline constexpr FOCControl::PatternSpace::Motor_Data DEFAULT_MOTOR_DATA = {
    .Kt = 0.23f, //
    .R = 10.32f, // ✅ 相电阻：10.32Ω
    .L = 3.26f,  // GB4310 phase inductance: 3.26 mH
    .J = 0.0f,
    .B = 0.0f,
    .Kb = 0.0f,
    .Kv = 330,
    .actual_torque = 0.0f};

// Ratchet_DampSmooth 的完整初始化
inline constexpr FOCControl::PatternSpace::Ratchet_DampSmooth
    DEFAULT_RATCHET_DATA = {.current_gear = 5,
                            .current_units = 0.0f,
                            .target_angle = 0.0f,
                            .current_angle = 0.0f,
                            .torque_output = 0.0f,
    .Kp = 1.0f,
    .torque_target = 0.0f,
                            .actual_torque = 0.0f,
                            .target_torque = 0.0f};
// ==================== 音频播放配置 ====================
inline constexpr MusicPlayer::PlaybackState DEFAULT_PLAYBACK_STATE = {
    .note_index = 0, .duration_counter = 0, .playing = false};

// ==================== PID 默认参数 ====================
// ID环PID参数（保守）
// 带宽 ~833 Hz
// Current PI, designed conservatively for about 300 Hz bandwidth using
// R=10.32 ohm, L=3.26 mH, 24 V bus and the 16.5 A ADC full scale.  Ki is a
// continuous-time gain and therefore must be used with calculateWithDt().
inline constexpr PIDParams DEFAULT_ID_PID_PARAMS = {
    .p = 7.3f, .i = 23000.0f, .d = 0.0f, .i_limit = 1.4f, .o_limit = 32767.0f};

inline constexpr PIDParams DEFAULT_IQ_PID_PARAMS = {
    .p = 7.3f, .i = 23000.0f, .d = 0.0f, .i_limit = 1.4f, .o_limit = 32767.0f};

// Joint nodes use a quieter current-loop profile.  Lifted A/B testing on node
// 4 showed that 7.3/23000 excited a 100-110 Hz rotor micro-vibration as soon
// as PWM was enabled.  4.5/11500 preserved the requested holding current while
// cutting actual Iq ripple roughly in half and removing zero-hold encoder
// toggling.  Wheel nodes keep the faster default profile above.
inline constexpr PIDParams JOINT_CURRENT_PID_PARAMS = {
    .p = 4.5f, .i = 11500.0f, .d = 0.0f, .i_limit = 1.4f, .o_limit = 32767.0f};

// 速度环PID参数
/* ★★★ 2026-10-06 最后一次整定：★降回来★消掉高频抖动 ★★★
 *
 * 【实测历程（用户反馈为主）】
 *   ① 原值 .p=0.012 / .o_limit=0.25
 *        用户："轮子跟不上、不丝滑"
 *   ② .p=0.050 / .o_limit=1.00   （我加太猛）
 *        用户："一上电轮子就嗡嗡响" ⇒ ★速度环高频自激★，立刻退回
 *   ③ .p=0.020 / .o_limit=0.60   （折中）
 *        用户："还是会高频抖动，感觉 PID 参数太大"
 *   ⇒ ④ 本次：**直接降回原值甚至更低**
 *        .p = 0.010（比原值 0.012 还小）
 *        .i = 0.001（原值）
 *        .d = 0
 *        .o_limit = 0.30（比原值 0.25 略放，但远不到 0.6）
 *
 * 【★认识★】"速度环更快"不等于"平衡更好"：
 *   速度环自激产生的高频嗡嗡会传到车体上，把平衡彻底搞坏，
 *   还会让关节电机触发过流保护（实测发生过）。
 *   ⇒ 这一级应该【稳、不叫】，宁可稍慢。
 *   ⇒ 判据很简单：**上电不许有嗡嗡声**。一有嗡嗡就是 .p 大了。
 *
 * 【怎么继续调】
 *   上电嗡嗡      ⇒ .p 再往下（0.010 → 0.008 → 0.006）
 *   追不上/发肉   ⇒ .p 往上（一次 +0.002，加完必须重听有没有嗡嗡）
 *   ⚠️ 不要动 .d —— 速度反馈噪声大，D 项只会放大噪声。
 *   ⚠️ 6 块 G431 都要刷，刷完先听声音再上整车测试。 */
inline constexpr PIDParams DEFAULT_SPEED_PID_PARAMS = {
    // Quiet small-error gain. The speed loop smoothly raises Kp to 0.020
    // only for a genuine tracking/recovery error (see FOCController.cpp).
    .p = 0.010f,
    // Ground-balance capture (2026-10-08): with Ki=0.010, a sustained
    // 2--3 RPM request produced essentially zero wheel motion for ~1.2 s.
    // Ki=0.030 removed that low-speed stiction gap while retaining the quiet
    // Kp=0.010 and the same 1.2 A transient limit.
    .i = 0.030f,
    .d = 0.000f,
    .i_limit = 5.0f,
    /* Nodes 5/6 are the only motors operated in speed mode.  Ground testing
     * showed the former 1.2 A ceiling held continuously while the requested
     * wheel speed rose above 400 RPM and the body continued to fall.  1.8 A
     * leaves 0.1 A of command margin below the motor's 1.9 A stall-current
     * rating, because current-loop overshoot and sensing tolerance make a
     * literal 1.9 A software target unsafe.  H7 now removes wheel
     * enable at 30 deg while leaving the four load-bearing joints energized. */
    .o_limit = 1.8f}; // wheel PI: integral <= 0.15A, recovery output <= 1.8A

// 位置环PID参数（降低Kp防止启动电流冲击）
inline constexpr PIDParams DEFAULT_POSITION_PID_PARAMS = {
    .p = 9.000f,  /* 2026-10-08 loaded-height tune: a measured 0.173..0.200
                        rad error now requests 1.56..1.80 A instead of
                        0.78..0.90 A, using the new bounded joint ceiling. */
                  /* ★ 2026-10-06 从 1.500 → 3.000 → 4.500（按用户要求逐步加）
                        *
                        * 【改动历程与实测效果】落地实测腿长误差（目标 109.5mm / 96.2mm）：
                        *   Kp=1.5 ⇒ 88.6mm（−16.6mm）/ 86.1mm（−6.7mm）
                        *   Kp=3.0 ⇒ 98.8mm（ −7.7mm）/ 87.8mm（−5.4mm）  ← 明显改善
                        *   Kp=4.5 ⇒ 本次验证
                        * 同时 `T_leg` 极差从 0.014 涨到 0.102 ⇒ 位置环确实开始"使劲"了。
                        *
                        * 【为什么提】位置环输出 = Kp × 角度误差。
                        *   Kp=1.5 时，腿短 16mm 只产生 0.007A 电流，而撑住负载需要 ≈0.03A
                        *   ⇒ 它"不知道"该出更多电流。
                        *   ⚠️ 这不是电流上限问题（需要 0.03A，上限 1.0A）。
                        *
                        * 【稳定性】原注释里的核算：Kp=1.5 时 wn=87.3 rad/s、ζ=1.54（过阻尼）。
                        *   wn ∝ √Kp ⇒ Kp=4.5 时 wn≈151 rad/s，ζ 仍 >1，理论仍过阻尼。
                        *   ⚠️ 但实测中 Kp 相关的补偿一旦过大，姿态会超 30° 触发自动拉闸
                        *      （见 KP_LEG 的整定记录）⇒ 若出现振荡，优先怀疑这一项。 */
    .i = 0.0f,
    .d = 0.000f,
    .i_limit = 0.0f,
    .o_limit = 1.8f}; // joint runtime ceiling; wheel nodes keep 1.0 A

// Reserved for protocol compatibility. There is no measured-torque feedback;
// torque mode is implemented as bounded current feed-forward and does not use
// these gains.
inline constexpr PIDParams DEFAULT_TORQUE_PID_PARAMS = {
    .p = 0.0f, .i = 0.0f, .d = 0.0f, .i_limit = 0.0f, .o_limit = 0.25f};

// 棘轮PID参数
inline constexpr PIDParams DEFAULT_RATCHET_PID_PARAMS = {.p = 0.150000021f,
                                                         .i = 0.010000001f,
                                                         .d = 0.000999999f,
                                                         .i_limit = 1000.0f,
                                                         .o_limit = 2.0f};

// 阻尼PID参数
inline constexpr PIDParams DEFAULT_DAMPING_PID_PARAMS = {.p = 0.0150000f,
                                                         .i = 0.0100001f,
                                                         .d = 0.0009999f,
                                                         .i_limit = 1000.0f,
                                                         .o_limit = 2.0f};

inline constexpr float AUDIO_BASE_VOLUME = 0.8f;
inline constexpr float AUDIO_BASE_FREQ = 0.0f;

inline constexpr ADConverter::AdcParams DEFAULT_ADC_PARAMS = {
    .adcRefVoltage = ADC_REF_VOLTAGE,
    .adcResolution = ADC_RESOLUTION,
    .shuntResistance = SHUNT_RESISTANCE,
    .currentAmpGain = CURRENT_AMP_GAIN,
    .voltageDividerRatio = VOLTAGE_DIVIDER_RATIO,
    .calibrationSamples = CALIBRATION_SAMPLES};

// ==================== 初始化函数 ====================
// ==================== CAN通信配置 ====================
// ⚠️ 重要：每个电机必须配置不同的CAN ID，否则会导致总线冲突！
// 电机1: RX=0x203, TX=0x101
// 电机2: RX=0x204, TX=0x102
// 修改此值后需要重新烧录固件到对应电机
inline constexpr uint16_t MOTOR_CAN_RX_ID = 0x201; // 接收命令的ID（从H723接收）
inline constexpr uint16_t MOTOR_CAN_TX_ID = 0x101; // 发送反馈的ID（发送给H723）
inline void InitializeFOCSystem() {
  // 初始化 FOC 数据
  FOCControl::PatternSpace::foc_data = DEFAULT_FOC_DATA;
  FOCControl::PatternSpace::calib_data = DEFAULT_CALIB_DATA;
  FOCControl::PatternSpace::Motor_data = DEFAULT_MOTOR_DATA;

  FOCControl::PatternSpace::rd = SystemConfig::DEFAULT_RATCHET_DATA;

  FOCControl::PatternSpace::MODE = FOCControl::PatternSpace::NULL_MODE;

  FOCControl::PatternSpace::calib_State =
      FOCControl::PatternSpace::START_CALIBRATION;
  MusicPlayer::state = DEFAULT_PLAYBACK_STATE;

  IdPID.configure(DEFAULT_ID_PID_PARAMS);
  IqPID.configure(DEFAULT_IQ_PID_PARAMS);
  SpeedPID.configure(DEFAULT_SPEED_PID_PARAMS);
  PositionPID.configure(DEFAULT_POSITION_PID_PARAMS);
  TorquePID.configure(DEFAULT_TORQUE_PID_PARAMS);
}

inline void InitializeADC() {
  if (FOCControl::PatternSpace::adc_calculator == nullptr) {
    FOCControl::PatternSpace::adc_calculator =
        new ADConverter::CalculationADC(SystemConfig::DEFAULT_ADC_PARAMS);
  }
}

} // namespace SystemConfig
