#pragma once

#include "CalculationADC.hpp"
#include "tim.h"   /* ★ 兜底修复需要 htim1 */
#include "Communication.hpp"

#include "Adc.hpp"
#include "Filter.hpp"
#include "Pwm.hpp"
#include "PIDController.hpp"
#include "Timer.hpp"
// 在适当的位置添加

namespace FOCControl {


  
namespace PatternSpace {

// -------------------- 模式与校准状态 --------------------
enum Calibration_State { START_CALIBRATION, SAMPLE_ANGLES, IDLE };

enum Mode {
  NULL_MODE,         // 默认模式
  CALIBRATION_MODE,  // 校准模式
  OPEN_LOOP_MODE,    // 开环模式
  CURRENT_LOOP_MODE, // 电流环模式
  SPEED_LOOP_MODE,   // 速度环模式
  TORQUE_MODE,       // 转矩环模式
  POSITION_LOOP_MODE, // 🆕 位置环模式
  MIT_MODE,          // 内部 Iq 域阻抗控制：位置/速度反馈 + Iq 前馈
  // RATCHET_LOOP_MODE,  // 棘轮模式
  // DAMPING_MODE        // 阻尼模式
};

// -------------------- 校准数据 --------------------
struct CalibrationData {
  // 成员变量声明
  int Calib_Counts : 15;
  int Calib_Time : 15;
  int Sample_Count : 15;
  int Sample_Time : 15;
  float Calib_Ud;
  int Calib_Uq : 1;
  float Calib_Angle;
  int32_t Calib_Raw_value;
  float Current_Value;
  uint8_t Mode_Switch : 4;
};

// -------------------- 棘轮/阻尼参数 --------------------
struct Ratchet_DampSmooth {
  int current_gear : 5; // 齿轮比
  float current_units;
  float target_angle;
  float current_angle;
  float torque_output;
  float Kp;
  float torque_target;
  float actual_torque;
  float target_torque;
};

// -------------------- 电机参数 --------------------
struct Motor_Data {
  float Kt;
  float R;
  float L;
  float J;
  float B;
  float Kb;
  uint16_t Kv : 10;
  float actual_torque;
};

// -------------------- FOC 数据结构 --------------------
// FOCController.hpp 中的修改
struct FOCData {
  int32_t Ualpha_q15, Ubeta_q15;
  int32_t Uq_q15, Ud_q15;
  int32_t Ialpha_q15, Ibeta_q15;
  int32_t Id_q15, Iq_q15;
  int32_t Ia_q15, Ib_q15, Ic_q15;
  int32_t dA, dB, dC;
  int32_t dA_q15, dB_q15, dC_q15;
  float Ts;
  // ✅ 关键修正：使用 uint16_t 存储角度
  uint16_t Elec_Angle_u16; // 电角度，0-65535 对应 0-360°
  float Mech_Angle;        // 机械角度（浮点，方便外部设置）
  uint16_t Mech_Angle_u16; // 机械角度（定点）
  float Mech_Zero;         // 机械零点（度）
  uint16_t Mech_Zero_u16;  // 机械零点（定点）

  uint16_t User_Zero_u16;
  float User_Zero_rad;
  bool User_Zero_valid;
  uint8_t pole_pairs;
  float Delta_Angle;        // 开环角度增量（度）
  uint16_t Delta_Angle_u16; // 开环角度增量（定点）
  int32_t Speed;
  float Speed_target, real_speed;
  float Position_target;    // 🆕 位置目标（弧度）- 用于位置环
  float Mech_Angle_rad;     // 🆕 当前机械角度（弧度）- 用于位置环反馈
  float Id_target, Iq_target;
  float Vbattery;
  float Udc;                // ✅ 母线电压必须设置
  uint16_t music_index;     // 当前播放索引
  uint16_t music_counter;   // 采样计数器
  float audio_angle_offset; // 音频角度偏移（度）
  bool music_playing;       // 播放标志
  float Ia_A, Ib_A, Ic_A;   // 三相电流(A)
  float Udc_V;
  uint16_t REF3033; // 参考REF3033
  Filter ia_filter, ib_filter, ic_filter;
  Filter udc_filter, vbattery_filter, ntc_filter;
  float ntc_temperature; // NTC温度 (°C)
  float Uq_pu, Ud_pu;
  float Torque_target, Torque_actual;
  float Mit_Iq_ff;
  float Mit_Kp_Iq_per_rad;
  float Mit_Kd_Iq_s_per_rad;
  float Mit_Iq_limit;
  uint32_t Mit_Command_sequence;
  bool Mit_Command_valid;
  bool enable_status;
  bool driver_fault; // MP6539 nFAULT: true=故障(nFAULT低电平)
};

bool setcurrent_gear(PatternSpace::Ratchet_DampSmooth &rd, int current_gear);
// 设置电角度0点
//  360度机械角转换为电角度（弧度）

// zunixishu

extern FOCData foc_data;
extern CalibrationData calib_data;
extern Motor_Data Motor_data;
extern Ratchet_DampSmooth rd;

extern Mode MODE;
extern Calibration_State calib_State;
extern ADConverter::CalculationADC *adc_calculator;

// Zero point calibration save flag
extern volatile bool save_zero_flag;

} // namespace PatternSpace

// -------------------- FOC 控制类 --------------------
class FOC {
public:
  static void SetMode(PatternSpace::Mode mode);
  static void SetCalibrationData(const PatternSpace::CalibrationData &data);
  static void SetMotorParameter(const PatternSpace::Motor_Data &param);
  static void Park(PatternSpace::FOCData &f);
  static void InversePark(PatternSpace::FOCData &f);
  static void Clark(PatternSpace::FOCData &f);
  static void Mechanical_to_Electrical(PatternSpace::FOCData &f);
  static void Mechanical_to_Electrical_u16(PatternSpace::FOCData &f);
  static void SVPWM(PatternSpace::FOCData &f);
  static void Setpwm(PatternSpace::FOCData &f, float ratio);
};

// -------------------- 定时器管理 --------------------
namespace TimerManager {
inline void TIM_StartPWM() {
  static const Pwm main_pwm(PwmId::Main);
  (void)main_pwm.complementaryOutputs(true);
  (void)main_pwm.start();

  /* 🔴🔴🔴 2026-10-06 兜底修复（实机定位，影响所有六块 G431）🔴🔴🔴
   *
   * 现场证据（ST-Link 直读 1 号板寄存器）：
   *     TIM1->CR1  = 0x000000B1   → CEN=1，计数器在跑
   *     TIM1->CCER = 0x00001555   → 三路通道 CCxE 已使能
   *     TIM1->BDTR = 0x0200800A   → ★ BDTR.MOE = 0 ★
   *     STATU      : M=6(位置环) E=0(无故障) Position_target=0.210rad
   *                  Iq_target=0.302A 但 IA 只有 -47mA
   *     ⇒ 位置环算对了、通道开了、计数器在跑，唯独【主输出 MOE 关着】
   *       ⇒ PWM 根本没到电机 ⇒ 没有转矩 ⇒ 电机完全不动（实测 8 秒零位移）。
   *
   * 根因：TIM_StopPWM() 会 forceOff + complementaryOutputs(false)（清 MOE），
   *   而再调 TIM_StartPWM() 时，框架的 complementaryOutputs(true) 无法把 MOE
   *   可靠地恢复起来（Clight 是预编译库，内部使能表未复位）。
   *
   * 修法：直接操作寄存器兜底，无视框架状态，强制打开 MOE 与六路输出。 */
  {
    /* htim1 由 tim.h 全局声明，这里不能再 extern（会变成命名空间成员）*/    htim1.Instance->BDTR |= TIM_BDTR_MOE;
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    (void)HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  }
}

inline void Tim_StartInterrupt() {
  static const Pwm main_pwm(PwmId::Main);
  (void)main_pwm.start();
}

inline void TIM_StopPWM() {
  static const Pwm main_pwm(PwmId::Main);
  (void)main_pwm.forceOff();
  (void)main_pwm.complementaryOutputs(false);

  /* 🔴🔴 2026-10-06 关键修复：关完输出后**必须把计数器与更新中断重新开起来** 🔴🔴
   *
   * 不改这一句，6 块 G431 会在两种情况下**永久锁死**（实测两次都复现了）：
   *
   * ① 上电即死锁（boot 路径）
   *    `System_Init()` 末尾调 `TIM_StopPWM()`，把 20 kHz 中断停掉；
   *    而 `Core/Src/main.c:181` 主循环里的 `MotorComm_SlavePeriodicMaintenance()`
   *    已被 P1-7 删除，于是**没有任何路径再收 CAN 帧**。
   *
   * ② 运行中一旦 CAN 超时就永久锁死（更凶，本次实机抓到）
   *    `FOC_OnPwmReload()` 的超时保护（`FOCController.cpp:1756-1769`）在
   *    "200 ms 没收到命令"时调 `FOC_CanStop()` → `TIM_StopPWM()` → 中断停
   *    ⇒ 收帧路径本身被掐死 ⇒ **主机恢复发送也没用，只能断电重启**。
   *    实测证据：1 号板 `g_foc_armed_clear_reason = 1`（=CAN超时）、
   *    `g_control_output_armed = 0`、`TIM1->CR1 = 0x000000A0`（CEN=0）、
   *    `TIM1->DIER = 0`（UIE=0），而 `g_rx_count = 21201`（说明它没被复位过、
   *    曾经正常收过两万多帧，是**运行中**被关掉的）。
   *
   * 根因：`forceOff()` → `bsp_pwm_force_off()` → **`bsp_pwm_stop()`**，
   *       而 `bsp_pwm_stop()` 最后两句是（`Clight/bsp/port/stm32/bsp_pwm_stm32.cpp:683-719`）
   *           HAL_TIM_Base_Stop_IT(handle);   // UIE = 0
   *           HAL_TIM_Base_Stop(handle);      // CEN = 0  ← 计数器真的被停了
   *       ⚠️ 所以"TIM_StopPWM() 只关输出、不停计数器"这个说法是**错的**
   *          （`Core/Src/main.c:188` 与 `docs/H7_G431_COMM_FLOW.md` §P1#7 都这么写过，已订正）。
   *
   * 为什么 `main_pwm.start()` 是安全的（不会把电机打开）：
   *   `bsp_pwm_start()` 里对每个通道是
   *       if (map.output_enabled[index] && ...) HAL_TIM_PWM_Start(...);      // :665
   *       if (map.pair_enabled[index]   && ...) HAL_TIMEx_PWMN_Start(...);   // :669
   *   而上面那句 `complementaryOutputs(false)` 已经把 `output_enabled[]`/`pair_enabled[]`
   *   全置 false（`bsp_pwm_stm32.cpp:530 / 549`），`disable_advanced_timer_outputs()`
   *   也清了 `BDTR.MOE` ⇒ `start()` 只会启动**计数器 + 更新中断**，通道一律不启动。
   *   `FOC_OnPwmReload()` 在 `g_control_output_armed == 0` 时会在做完
   *   收帧 / 超时检查 / 编码器刷新之后提前 `return`，不碰 SVPWM。
   *
   * ⇒ 语义变成"**停输出，不停控制节拍**"。这才是 P1-7 想要的形态：
   *    20 kHz 中断常驻，收帧与断线自恢复都不受影响，且不会与主循环并发。*/
  (void)main_pwm.start();
}

inline void TIM_Init() {
  static constexpr uint32_t kLowSideAdcTriggerTicks = 200U;
  static const Pwm main_pwm(PwmId::Main);
  (void)main_pwm.compareTicks(1U, 0U);
  (void)main_pwm.compareTicks(2U, 0U);
  (void)main_pwm.compareTicks(3U, 0U);
  (void)main_pwm.setCompareTrigger(4U, kLowSideAdcTriggerTicks);
}
} // namespace TimerManager

// -------------------- 控制 Loop 接口 --------------------
float Target_Torque(PatternSpace::Ratchet_DampSmooth &rd,
                    PatternSpace::Mode mode, float &current_angle);
float Actual_Torque(PatternSpace::Motor_Data &m, float Iq);

// ✅ 上电/模式切换时初始化位置规划器（防止猛震）
// current_pos_rad: 当前真实位置（弧度）
// target_pos_rad: 目标位置（弧度），默认NaN表示不设置目标
void initPositionPlanner(float current_pos_rad, float target_pos_rad = __builtin_nanf(""));
float MachineToUserPosition(float machine_pos_rad);
float UserToMachinePosition(float user_pos_rad);
uint16_t PositionRadToRaw(float pos_rad);
float PositionRawToRad(uint16_t raw);

} // namespace FOCControl

void Running(void);
void FOC_OnPhaseAdc(uint8_t trigger_channel, const AdcSample *samples,
                    uint8_t count, void *arg);
#ifdef __cplusplus
extern "C" {
#endif
void FOC_ApplySilJointCurrentProfile(void);
void FOC_SetControlOutputArmed(uint8_t enabled);
uint8_t FOC_IsControlOutputArmed(void);
void FOC_UseLocalControl(void);
void FOC_UseCanControl(void);
uint8_t FOC_IsLocalControlActive(void);
void FOC_CanStart(void);
void FOC_CanStop(void);
#ifdef __cplusplus
}
#endif
void FOC_UpdateEncoderStatusSnapshot(uint16_t raw, float machine_position_rad);
void FOC_OnPwmReload(uint32_t event_mask, void *arg);
void FOC_OnTimebaseElapsed(bsp_timer_event_t event, uint32_t value, void *arg);
