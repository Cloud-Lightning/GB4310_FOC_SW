/**
 * @file FOCController.cpp
 * @brief FOC 主控制实现
 *
 * 主要职责：
 * 1) 电流采样与 Clarke/Park/逆变换/SVPWM
 * 2) 开环、校准、电流环、速度环、位置环、扭矩环调度
 * 3) TIM1 高频中断内执行控制闭环，TIM2 周期发送 CAN 反馈
 * 4) 提供 C 接口给上位机/协议层切换模式与设置参数
 */

#include "FOCController.hpp"
#include "CDCProtocol.hpp"
#include "Communication.hpp"
#include "Gpio.hpp"
#include "Time.hpp"
#include "adc.h"
#include "bsp_usb.h"
// #include "Flash.hpp"
// #include "Observer.hpp"
// #include "CalculationADC.hpp"
// #include "PIDController.hpp"
#include "Config.hpp"
#include "DWT.h" // DWT 计时统计（控制环耗时）
#include "MusicPlayer.hpp"
#ifdef GB4310_MUSIC_TEST
#include "music_test.hpp"
#include "music_command.hpp"
#include <atomic>
static std::atomic<MusicBench::Command> music_command{MusicBench::Command::None};
static std::atomic<uint32_t> music_adc_sequence{0};
void music_bench_request(bool play) {
    if (!play) {
        music_command.store(MusicBench::Command::Stop);
        return;
    }
    auto idle = MusicBench::Command::None;
    music_command.compare_exchange_strong(idle, MusicBench::Command::Play);
}
#endif
#include "TrapezoidalPlanner.hpp" // 位置环轨迹规划器
#include "Trig_Q15.hpp"
#include <cmath>   // 对于 sinf, fmod 等数学函数
#include <cstdio>  // 如果需要 stdio 功能
#include <cstdlib>
#include <cstring> // 对于 strcmp, sscanf 等字符串函数

// 热路径函数放入 CCM SRAM（零等待，提高中断实时性）
#define CCMRAM_FUNC __attribute__((section(".ccmram"), noinline))

Filter ia_filter, ib_filter, ic_filter, udc_filter, vbattery_filter, ntc_filter;

// 位置环梯形轨迹规划器：用于生成平滑目标，降低位置突变时电流冲击
static TrapezoidalMotionPlanner position_planner(6.0f, 12.0f);
static volatile uint8_t g_control_output_armed = 0U;
extern "C" volatile uint32_t g_foc_armed_clear_reason = 0U;
extern "C" volatile uint32_t g_foc_armed_clear_count = 0U;
extern "C" volatile uint32_t g_foc_armed_set_count = 0U;
extern "C" volatile uint32_t g_foc_last_timeout_now_ms = 0U;
extern "C" volatile uint32_t g_foc_last_timeout_rx_ms = 0U;
static volatile uint8_t g_local_control_active = 0U;

PIDController IdPID;
PIDController IqPID;
PIDController PositionPID;
PIDController SpeedPID;
PIDController TorquePID;

// Isolated, UNSELECTED motor-algorithm profile; current SIL cold-MIT path only.
// Applied once after the original node/default initialization; live tuning API remains.
// Existing object layout, PID state/reset and calculateWithDt are unchanged.
extern "C" volatile uint32_t g_sil_joint_profile_code = 0U;
extern "C" volatile float g_sil_mit_spring_iq = 0.0f;
static bool SilJointProfileNode() {
  const uint8_t id = MotorComm::GetLocalMotorId();
  return id >= 1U && id <= 4U;
}
static void ApplySilJointCurrentProfile(PIDController &id, PIDController &iq) {
  if (SilJointProfileNode()) {
    const PIDParams d = {4.5f, 11500.0f, 0.0f, 1.4f, 32767.0f};
    const PIDParams q = {4.5f, 11500.0f, 0.0f, 1.4f, 32767.0f};
    id.configure(d);
    iq.configure(q);
    g_sil_joint_profile_code = 0x20261206U;
  }
}

extern "C" void FOC_ApplySilJointCurrentProfile(void) {
  ApplySilJointCurrentProfile(IdPID, IqPID);
}

extern "C" {
volatile float g_mit_pos_error_rad = 0.0f;
volatile float g_mit_vel_error_rad_s = 0.0f;
volatile float g_mit_iq_raw = 0.0f;
volatile float g_mit_iq_cmd = 0.0f;
volatile float g_mit_ramp = 0.0f;
volatile uint32_t g_mit_sequence = 0U;
/* MIT feed-forward uses the controller's internal Iq unit, not calibrated A.
 * Keep these limits runtime-visible so a trace can prove the actuator dynamics
 * that the H7 controller actually sees.  200 unit/s matches the established
 * torque-mode target slew (0.010 per 20-kHz tick): a full +1.5 -> -1.5
 * reversal therefore takes about 15 ms instead of the former 100 ms. */
volatile float g_mit_entry_ramp_seconds = 0.050f;
volatile float g_mit_iq_slew_units_per_s = 200.0f;
volatile float g_mit_iq_step_applied = 0.0f;
volatile float g_mit_trace[4][256] = {{0.0f}};
volatile uint32_t g_mit_trace_idx = 0U;
volatile uint32_t g_mit_trace_done = 0U;
volatile uint32_t g_mit_trace_trigger_count = 0U;
/* Runtime position-loop current ceiling.  System_Start selects 1.8 A for
 * joint nodes 1..4 (0.1 A below the GB4310 1.9 A stall-current rating) and
 * keeps 1.0 A for wheel nodes.  Existing soft-start, slew-rate and final
 * clamps remain active. */
volatile float g_position_current_limit_A = 1.0f;
volatile float g_position_current_limit_applied_A = 0.0f;
}

static float s_mit_trace_last_target_rad = 0.0f;
static bool s_mit_trace_target_valid = false;

using Communication::MT6816Sensor;

MusicPlayer::PlaybackState MusicPlayer::state;

float mech_zero;
bool save_flag = false;

namespace FOCControl {

static float WrapPi(float value) {
  const float two_pi = 6.28318530717958647692f;
  while (value > M_PI) {
    value -= two_pi;
  }
  while (value < -M_PI) {
    value += two_pi;
  }
  return value;
}

uint16_t PositionRadToRaw(float pos_rad) {
  const float two_pi = 6.28318530717958647692f;
  float wrapped = fmodf(pos_rad, two_pi);
  if (wrapped < 0.0f) {
    wrapped += two_pi;
  }
  uint32_t raw = static_cast<uint32_t>(wrapped * 65536.0f / two_pi + 0.5f);
  return static_cast<uint16_t>(raw & 0xFFFFU);
}

float PositionRawToRad(uint16_t raw) {
  const float two_pi = 6.28318530717958647692f;
  return static_cast<float>(raw) * two_pi / 65536.0f;
}

float MachineToUserPosition(float machine_pos_rad) {
  const auto &f = PatternSpace::foc_data;
  if (!f.User_Zero_valid) {
    return machine_pos_rad;
  }
  return WrapPi(machine_pos_rad - f.User_Zero_rad);
}

float UserToMachinePosition(float user_pos_rad) {
  const auto &f = PatternSpace::foc_data;
  if (!f.User_Zero_valid) {
    return user_pos_rad;
  }
  return WrapPi(user_pos_rad + f.User_Zero_rad);
}

} // namespace FOCControl
// C 侧可访问的零点保存标志
extern "C" {
extern volatile uint8_t FOC_save_zero_flag;
extern uint16_t FOC_mech_zero_u16;

uint16_t FOC_GetMechZeroRaw(void) {
  return FOCControl::PatternSpace::foc_data.Mech_Zero_u16;
}

uint16_t FOC_GetUserZeroRaw(void) {
  return FOCControl::PatternSpace::foc_data.User_Zero_u16;
}

bool FOC_IsUserZeroValid(void) {
  return FOCControl::PatternSpace::foc_data.User_Zero_valid;
}

uint16_t FOC_CaptureUserZeroRaw(void) {
  extern Communication::MT6816Sensor mt6816sensor;
  mt6816sensor.get_raw_value();
  mt6816sensor.get_angle();
  const float machine_pos = mt6816sensor.get_angle_absolute_rad(
      FOCControl::PatternSpace::foc_data.Mech_Zero);
  return FOCControl::PositionRadToRaw(machine_pos);
}

void FOC_ApplyUserZeroRaw(uint16_t raw, bool valid) {
  auto &f = FOCControl::PatternSpace::foc_data;
  f.User_Zero_u16 = raw;
  f.User_Zero_rad = FOCControl::PositionRawToRad(raw);
  f.User_Zero_valid = valid;

  extern Communication::MT6816Sensor mt6816sensor;
  mt6816sensor.get_raw_value();
  mt6816sensor.get_angle();
  const float current_pos = mt6816sensor.get_angle_absolute_rad(f.Mech_Zero);
  f.Mech_Angle_rad = current_pos;
  f.Position_target = current_pos;
  position_planner.setCurrentPosition(current_pos);
  position_planner.setTarget(current_pos);
}

/**
 * @brief 通过协议切换 FOC 运行模式（带安全切换保护）
 * @note 切换前会关 PWM、清目标、清 PID 积分，并短延时等待电流衰减
 */
void FOC_SetMode(uint8_t mode) {
  FOC_UseLocalControl();
  // ⚠️ 模式切换安全保护：防止电流突变触发过流保护

  // 1. 短暂停止PWM输出，避免电流冲击
  FOCControl::TimerManager::TIM_Init();

  // 2. 清零所有电流目标，防止PID输出突变
  FOCControl::PatternSpace::foc_data.Id_target = 0.0f;
  FOCControl::PatternSpace::foc_data.Iq_target = 0.0f;

  // 3. 重置所有PID控制器，清除积分累积
  IdPID.reset();
  IqPID.reset();
  SpeedPID.reset();
  PositionPID.reset();
  TorquePID.reset();

  // 4. 延时10ms，让电机电流完全衰减到零（防止MP6539瞬间触发保护）
  Time::delayMs(10);

  // 5. 切换模式
  FOCControl::PatternSpace::MODE =
      static_cast<FOCControl::PatternSpace::Mode>(mode);

  // 6. 如果切换到位置环，初始化梯形轨迹规划器
  if (mode ==
      static_cast<uint8_t>(FOCControl::PatternSpace::POSITION_LOOP_MODE)) {
    extern Communication::MT6816Sensor mt6816sensor;
    float current_pos = mt6816sensor.get_angle_absolute_rad(
        FOCControl::PatternSpace::foc_data.Mech_Zero);

    // 设置当前位置为目标位置（避免大误差启动）
    FOCControl::PatternSpace::foc_data.Position_target = current_pos;

    // ✅ 初始化梯形规划器：设置当前位置和目标位置
    position_planner.setCurrentPosition(current_pos);
    position_planner.setTarget(current_pos);
  }
}

uint8_t FOC_GetMode(void) {
  return static_cast<uint8_t>(FOCControl::PatternSpace::MODE);
}

/**
 * @brief 手写十进制浮点解析（替代 strtof）
 *
 * 为什么不用 strtof：newlib 的 strtof 内部转调 _strtod_l，连带 gdtoa/mprec
 * 一整套十进制大数库。实测 _strtod_l 单个符号就 3,016 B，是整份固件里最大的
 * text 符号，再加上它引入的双精度软浮点，整簇约 6.2 KB FLASH。
 * 而调用点只有下面 SET_PARAM 这一条人工低频串口命令，完全不值得。
 *
 * 支持的格式（覆盖上位机 / 调试串口实际会下发的全部写法）：
 *     [+|-] 数字 [ . 数字 ] [ (e|E) [+|-] 数字 ]
 * 例：12   -1.5   .5   0.002   1.5e-3   -2E+2
 * 不支持：十六进制浮点（0x1p3）、inf / nan —— 本工程协议不会下发这些。
 *
 * 精度：尾数用 uint32 累积最多 9 位有效数字（float 本身只有约 7.2 位十进制
 * 精度，足够），再用 10 的幂表缩放，与 strtof 的差最多 1 ulp。
 * ⚠️ 本函数只用于"人工设参"路径，不参与任何需要两侧对齐的解码运算
 *    （协议 scale 仍然走 protocolToFloat 的 /1000.0f，未改动）。
 *
 * @param[in]  s       输入串
 * @param[out] end_out 指向最后一个被消费字符的下一位；未消费任何字符时 == s
 * @param[out] out     解析结果（未消费任何字符时置 0.0f）
 * @return true 表示至少消费了 1 个字符（与 strtof 的 end != s 判据一致）
 */
static bool ParseFloatToken(const char *s, const char **end_out, float *out) {
  static const float kPow10Pos[11] = {1e0f, 1e1f, 1e2f, 1e3f, 1e4f, 1e5f,
                                      1e6f, 1e7f, 1e8f, 1e9f, 1e10f};
  static const float kPow10Neg[11] = {1e0f,  1e-1f, 1e-2f, 1e-3f, 1e-4f, 1e-5f,
                                      1e-6f, 1e-7f, 1e-8f, 1e-9f, 1e-10f};

  if (out != nullptr) {
    *out = 0.0f;
  }
  if (end_out != nullptr) {
    *end_out = s;
  }
  if (s == nullptr) {
    return false;
  }

  const char *p = s;
  while (*p == ' ' || *p == '\t') {
    p++;
  }

  int sign = 1;
  if (*p == '+') {
    p++;
  } else if (*p == '-') {
    sign = -1;
    p++;
  }

  uint32_t mant = 0U;     // 有效数字（尾数）
  int exp10 = 0;          // 十进制指数补偿
  bool any_digit = false; // 是否见到过至少一个数字
  bool saturated = false; // 有效数字已满 9 位，后续只调整指数

  while (*p >= '0' && *p <= '9') {
    any_digit = true;
    if (!saturated) {
      const uint32_t t = mant * 10U + static_cast<uint32_t>(*p - '0');
      if (t < mant || t > 999999999U) {
        saturated = true; // 再加就丢精度了，改由指数补偿
        exp10++;
      } else {
        mant = t;
      }
    } else {
      exp10++;
    }
    p++;
  }

  if (*p == '.') {
    p++;
    while (*p >= '0' && *p <= '9') {
      any_digit = true;
      if (!saturated) {
        const uint32_t t = mant * 10U + static_cast<uint32_t>(*p - '0');
        if (t < mant || t > 999999999U) {
          saturated = true; // 小数位超出精度，直接丢弃（不再减指数）
        } else {
          mant = t;
          exp10--;
        }
      }
      p++;
    }
  }

  if (!any_digit) {
    if (end_out != nullptr) {
      *end_out = s; // 与 strtof 一致：一个字符都不消费
    }
    return false;
  }

  if (*p == 'e' || *p == 'E') {
    const char *e_save = p;
    p++;
    int esign = 1;
    if (*p == '+') {
      p++;
    } else if (*p == '-') {
      esign = -1;
      p++;
    }
    if (*p >= '0' && *p <= '9') {
      int eval = 0;
      while (*p >= '0' && *p <= '9') {
        if (eval < 10000) {
          eval = eval * 10 + (*p - '0');
        }
        p++;
      }
      exp10 += esign * eval;
    } else {
      p = e_save; // "e" 后面没有数字 → 回退（与 strtof 行为一致）
    }
  }

  if (exp10 > 45) {
    exp10 = 45;
  } else if (exp10 < -45) {
    exp10 = -45;
  }

  float v = static_cast<float>(mant);
  while (exp10 > 10) {
    v *= kPow10Pos[10];
    exp10 -= 10;
  }
  while (exp10 < -10) {
    v *= kPow10Neg[10];
    exp10 += 10;
  }
  v *= (exp10 >= 0) ? kPow10Pos[exp10] : kPow10Neg[-exp10];

  if (out != nullptr) {
    *out = (sign < 0) ? -v : v;
  }
  if (end_out != nullptr) {
    *end_out = p;
  }
  return true;
}

/**
 * @brief 通过字符串 name=value 形式在线设置控制参数
 * @note 仅解析已支持的字段（目标值与 PID 参数）
 */
bool FOC_SetParameter(const char *param_str) {
  FOC_UseLocalControl();
  if (param_str == nullptr) {
    return false;
  }

  char name[32] = {0};
  const char *eq = strchr(param_str, '=');
  if (eq == nullptr || eq == param_str) {
    return false;
  }
  size_t name_len = static_cast<size_t>(eq - param_str);
  if (name_len >= sizeof(name)) {
    name_len = sizeof(name) - 1U;
  }
  memcpy(name, param_str, name_len);
  name[name_len] = '\0';

  // ✅ 原为 strtof(eq + 1, &end)：strtof 会拖入 _strtod_l + gdtoa/mprec
  //    整簇约 6.2 KB FLASH，只为解析一条人工下发的 name=value 命令，不值。
  //    手写版本在 |指数| <= 10 时只有一次缩放乘法，与 strtof 最多差 1 ulp。
  const char *end = nullptr;
  float value = 0.0f;
  if (!ParseFloatToken(eq + 1, &end, &value) || end == eq + 1) {
    return false;
  }

  auto &f = FOCControl::PatternSpace::foc_data;

  if (strcmp(name, "Id_target") == 0) {
    f.Id_target = value;
  } else if (strcmp(name, "Iq_target") == 0) {
    f.Iq_target = value;
  } else if (strcmp(name, "Speed_target") == 0) {
    f.Speed_target = value;
  } else if (strcmp(name, "Position_target") == 0) {
    f.Position_target = FOCControl::UserToMachinePosition(value);
  } else if (strcmp(name, "Torque_target") == 0) {
    f.Torque_target = value;
  } else if (strcmp(name, "Delta_Angle") == 0) {
    f.Delta_Angle = value;
    f.Delta_Angle_u16 = static_cast<uint16_t>(value * 65536.0f / 360.0f);
  } else if (strcmp(name, "Id_Kp") == 0) {
    IdPID.setKp(value);
  } else if (strcmp(name, "Id_Ki") == 0) {
    IdPID.setKi(value);
  } else if (strcmp(name, "Id_Kd") == 0) {
    IdPID.setKd(value);
  } else if (strcmp(name, "Iq_Kp") == 0) {
    IqPID.setKp(value);
  } else if (strcmp(name, "Iq_Ki") == 0) {
    IqPID.setKi(value);
  } else if (strcmp(name, "Iq_Kd") == 0) {
    IqPID.setKd(value);
  } else if (strcmp(name, "Speed_Kp") == 0) {
    SpeedPID.setKp(value);
  } else if (strcmp(name, "Speed_Ki") == 0) {
    SpeedPID.setKi(value);
  } else if (strcmp(name, "Speed_Kd") == 0) {
    SpeedPID.setKd(value);
  } else if (strcmp(name, "Position_Kp") == 0) {
    PositionPID.setKp(value);
  } else if (strcmp(name, "Position_Ki") == 0) {
    PositionPID.setKi(value);
  } else if (strcmp(name, "Position_Kd") == 0) {
    PositionPID.setKd(value);
  } else if (strcmp(name, "Torque_Kp") == 0) {
    TorquePID.setKp(value);
  } else if (strcmp(name, "Torque_Ki") == 0) {
    TorquePID.setKi(value);
  } else if (strcmp(name, "Torque_Kd") == 0) {
    TorquePID.setKd(value);
  } else {
    return false;
  }
  return true;
}
bool FOC_GetParameter(const char *name, float *value) {
  if (name == nullptr || value == nullptr) {
    return false;
  }

  auto &f = FOCControl::PatternSpace::foc_data;

  if (strcmp(name, "Id_target") == 0) {
    *value = f.Id_target;
  } else if (strcmp(name, "Iq_target") == 0) {
    *value = f.Iq_target;
  } else if (strcmp(name, "Speed_target") == 0) {
    *value = f.Speed_target;
  } else if (strcmp(name, "Position_target") == 0) {
    *value = FOCControl::MachineToUserPosition(f.Position_target);
  } else if (strcmp(name, "Torque_target") == 0) {
    *value = f.Torque_target;
  } else if (strcmp(name, "Delta_Angle") == 0) {
    *value = f.Delta_Angle;
  } else if (strcmp(name, "Id_Kp") == 0) {
    *value = IdPID.getKp();
  } else if (strcmp(name, "Id_Ki") == 0) {
    *value = IdPID.getKi();
  } else if (strcmp(name, "Id_Kd") == 0) {
    *value = IdPID.getKd();
  } else if (strcmp(name, "Iq_Kp") == 0) {
    *value = IqPID.getKp();
  } else if (strcmp(name, "Iq_Ki") == 0) {
    *value = IqPID.getKi();
  } else if (strcmp(name, "Iq_Kd") == 0) {
    *value = IqPID.getKd();
  } else if (strcmp(name, "Speed_Kp") == 0) {
    *value = SpeedPID.getKp();
  } else if (strcmp(name, "Speed_Ki") == 0) {
    *value = SpeedPID.getKi();
  } else if (strcmp(name, "Speed_Kd") == 0) {
    *value = SpeedPID.getKd();
  } else if (strcmp(name, "Position_Kp") == 0) {
    *value = PositionPID.getKp();
  } else if (strcmp(name, "Position_Ki") == 0) {
    *value = PositionPID.getKi();
  } else if (strcmp(name, "Position_Kd") == 0) {
    *value = PositionPID.getKd();
  } else if (strcmp(name, "Torque_Kp") == 0) {
    *value = TorquePID.getKp();
  } else if (strcmp(name, "Torque_Ki") == 0) {
    *value = TorquePID.getKi();
  } else if (strcmp(name, "Torque_Kd") == 0) {
    *value = TorquePID.getKd();
  } else {
    return false;
  }

  return true;
}

void FOC_Start(void) {
  FOC_UseLocalControl();
  FOCControl::PatternSpace::foc_data.enable_status = true;
  FOC_SetControlOutputArmed(1U);
  // Enable PWM output
  FOCControl::TimerManager::TIM_StartPWM();
}

void FOC_Stop(void) {
  FOC_UseLocalControl();
  g_foc_armed_clear_reason = 3U;
  FOC_SetControlOutputArmed(0U);
  auto &f = FOCControl::PatternSpace::foc_data;
  f.enable_status = false;
  f.Id_target = 0.0f;
  f.Iq_target = 0.0f;
  f.Speed_target = 0.0f;
  f.Torque_target = 0.0f;
  f.Mit_Command_valid = false;
  f.real_speed = 0.0f;
  f.Ia_q15 = 0;
  f.Ib_q15 = 0;
  f.Ic_q15 = 0;
  f.Id_q15 = 0;
  f.Iq_q15 = 0;
  f.Ud_q15 = 0;
  f.Uq_q15 = 0;
  f.ia_filter.reset();
  f.ib_filter.reset();
  f.ic_filter.reset();
  // Disable PWM output
  FOCControl::TimerManager::TIM_StopPWM();

  // Reset duty cycles to 0
  FOCControl::TimerManager::TIM_Init();
  FOCControl::TimerManager::Tim_StartInterrupt();
}
}

extern "C" void FOC_SetControlOutputArmed(uint8_t enabled) {
  if (enabled != 0U) {
    g_foc_armed_set_count++;
  } else if (g_control_output_armed != 0U) {
    g_foc_armed_clear_count++;
  }
  g_control_output_armed = (enabled != 0U) ? 1U : 0U;
}

extern "C" uint8_t FOC_IsControlOutputArmed(void) {
  return g_control_output_armed;
}

extern "C" void FOC_UseLocalControl(void) { g_local_control_active = 1U; }

extern "C" void FOC_UseCanControl(void) { g_local_control_active = 0U; }

extern "C" uint8_t FOC_IsLocalControlActive(void) {
  return g_local_control_active;
}

extern "C" void FOC_CanStart(void) {
  FOC_UseCanControl();
  IdPID.reset();
  IqPID.reset();
  SpeedPID.reset();
  g_foc_armed_clear_reason = 0U;
  FOCControl::PatternSpace::foc_data.enable_status = true;
  FOC_SetControlOutputArmed(1U);
  FOCControl::TimerManager::TIM_StartPWM();
}

extern "C" void FOC_CanStop(void) {
  FOC_UseCanControl();
  IdPID.reset();
  IqPID.reset();
  SpeedPID.reset();
  g_foc_armed_clear_reason = 2U;
  FOC_SetControlOutputArmed(0U);
  auto &f = FOCControl::PatternSpace::foc_data;
  f.enable_status = false;
  f.Id_target = 0.0f;
  f.Iq_target = 0.0f;
  f.Speed_target = 0.0f;
  f.Torque_target = 0.0f;
  f.Mit_Command_valid = false;
  f.real_speed = 0.0f;
  FOCControl::TimerManager::TIM_StopPWM();
}

volatile bool save_zero_flag = false;
uint8_t speed_counter = 0;

/* 位置环使能软启动：持续 150 个位置环周期（500 Hz × 150 = 300 ms） */
static constexpr uint16_t kPosSoftStartTicks = 60U;
/* ★ 阻尼屏蔽时长：只需盖住编码器首帧无效那几帧（20ms）。
 *   实测：原来用软启动的 120ms 做阻尼屏蔽，导致启动前 128ms 电机"愣"住不动（纯P无阻尼）。 */
static constexpr uint16_t kDampingGateTicks = 10U;
/* ★ 启动静默周期数：500Hz × 25 = 50ms，用于等待磁编码器完成首次转换 */
static constexpr uint8_t kStartupQuietTicks = 25U;

/* ============================================================================
 *  ★★ 2026-10-06 上电诊断记录仪 —— 专查"一上电就哐"
 * ============================================================================
 *  现场：节点一上电（或重新供电）就会"哐"一声猛冲到目标。稳态完全正常，
 *        复位后首次运动也正常，只有"断电上电"这条路出问题。
 *        因为断电会连 USB 一起掉，CDC 抓不到最开始那 1~2 秒。
 *
 *  做法：把启动后前 2 秒里位置环的关键量记到 RAM 里（125 Hz × 250 点），
 *        上电完事后用调试器读出来，就能看清到底哪一步不对。
 *
 *  记录内容（每点 3 个 float）：
 *    [0] 实际机械角 Mech_Angle_rad
 *    [1] 规划器参考 planned_position
 *    [2] 位置环输出 Iq_target_raw
 *
 *  RAM 占用：3 × 256 × 4 = 3 KB。读法见 docs 或调试脚本。 */
static constexpr uint16_t kBootTraceLen = 250U; // 125 Hz × 2 s
volatile float g_boot_trace[3][kBootTraceLen];
volatile uint16_t g_boot_trace_idx = 0U; // 0..kBootTraceLen，到顶后停
static uint8_t s_boot_trace_div = 0U;
uint8_t position_counter = 0;
using namespace FOCControl::PatternSpace;
uint16_t mech_angle_u16;

uint8_t sectorL = 0;

// 添加全局变量来存储执行时间
volatile uint32_t foc_execution_cycles = 0;
volatile float foc_execution_us = 0.0f;
volatile uint32_t max_execution_cycles = 0;
volatile float max_execution_us = 0.0f;
volatile uint32_t adc_execution_cycles = 0;
volatile float adc_execution_us = 0.0f;
volatile uint32_t max_adc_cycles = 0;
volatile float max_adc_us = 0.0f;

volatile uint32_t current_loop_cycles = 0;
volatile float current_loop_us = 0.0f;
volatile uint32_t max_current_loop_cycles = 0;
volatile float max_current_loop_us = 0.0f;

static const uint16_t s_speed_loop_divider =
    10; // 20kHz / 10 = 2kHz (可调，10-20对应1-2kHz)
static const uint16_t s_position_loop_divider = 40; // 20kHz / 40 = 500Hz

// extern

// float sign2 = cosf(HAL_GetTick() / 1000.0f);31

extern MT6816Sensor mt6816sensor;

static volatile uint16_t g_encoder_raw_snapshot = 0U;
static volatile float g_machine_position_snapshot_rad = 0.0f;
static volatile uint8_t g_encoder_snapshot_valid = 0U;
static volatile int32_t g_adc_debug_ia = 0;
static volatile int32_t g_adc_debug_ib = 0;
static volatile int32_t g_adc_debug_ic = 0;
static volatile uint8_t g_vofa_raw_stream_enabled = 0U;
static volatile uint16_t g_vofa_raw_stream_divider = 1U;
static volatile uint16_t g_vofa_raw_stream_count = 0U;
struct VofaRawSample {
  int16_t ia;
  int16_t ib;
  int16_t ic;
};
static constexpr uint16_t kVofaRawQueueSize = 256U;
static volatile uint16_t g_vofa_raw_head = 0U;
static volatile uint16_t g_vofa_raw_tail = 0U;
static volatile uint32_t g_vofa_raw_drops = 0U;
static VofaRawSample g_vofa_raw_queue[kVofaRawQueueSize] = {};

static int16_t ClampToI16(int32_t value) {
  if (value > 32767) {
    return 32767;
  }
  if (value < -32768) {
    return -32768;
  }
  return static_cast<int16_t>(value);
}

static void FOC_QueueVofaRawFrameFromIsr(int32_t ia, int32_t ib, int32_t ic) {
  if (g_vofa_raw_stream_enabled == 0U) {
    return;
  }

  const uint16_t divider = (g_vofa_raw_stream_divider == 0U)
                               ? 1U
                               : g_vofa_raw_stream_divider;
  g_vofa_raw_stream_count++;
  if (g_vofa_raw_stream_count < divider) {
    return;
  }
  g_vofa_raw_stream_count = 0U;

  const uint16_t head = g_vofa_raw_head;
  const uint16_t next =
      static_cast<uint16_t>((head + 1U) % kVofaRawQueueSize);
  if (next == g_vofa_raw_tail) {
    g_vofa_raw_drops++;
    return;
  }

  g_vofa_raw_queue[head] = {
      ClampToI16(ia),
      ClampToI16(ib),
      ClampToI16(ic),
  };
  g_vofa_raw_head = next;
}

static bool FOC_PopVofaRawFrame(VofaRawSample &sample) {
  const uint16_t tail = g_vofa_raw_tail;
  if (tail == g_vofa_raw_head) {
    return false;
  }

  sample = g_vofa_raw_queue[tail];
  g_vofa_raw_tail = static_cast<uint16_t>((tail + 1U) % kVofaRawQueueSize);
  return true;
}

extern "C" void FOC_PollVofaRawStream(void) {
  if (g_vofa_raw_stream_enabled == 0U || !bsp_usb_cdc_is_connected()) {
    return;
  }

  for (uint8_t sent = 0U; sent < 16U; ++sent) {
    VofaRawSample sample = {};
    if (!FOC_PopVofaRawFrame(sample)) {
      return;
    }

  const float values[3] = {
        static_cast<float>(sample.ia),
        static_cast<float>(sample.ib),
        static_cast<float>(sample.ic),
  };
  static constexpr uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
  uint8_t buffer[sizeof(values) + sizeof(tail)];
  memcpy(buffer, values, sizeof(values));
  memcpy(buffer + sizeof(values), tail, sizeof(tail));
    if (bsp_usb_cdc_write(buffer, sizeof(buffer)) != BSP_OK) {
      return;
    }
  }
}

extern "C" void FOC_SetVofaRawStream(uint8_t enabled, uint16_t divider) {
  g_vofa_raw_stream_enabled = enabled ? 1U : 0U;
  g_vofa_raw_stream_divider = (divider == 0U) ? 1U : divider;
  g_vofa_raw_stream_count = 0U;
  g_vofa_raw_head = 0U;
  g_vofa_raw_tail = 0U;
  g_vofa_raw_drops = 0U;
}

extern "C" bool FOC_GetPhaseAdcDebugSnapshot(int32_t *ia, int32_t *ib,
                                             int32_t *ic) {
  if (ia == nullptr || ib == nullptr || ic == nullptr) {
    return false;
  }

  *ia = g_adc_debug_ia;
  *ib = g_adc_debug_ib;
  *ic = g_adc_debug_ic;
  return true;
}

void FOC_UpdateEncoderStatusSnapshot(uint16_t raw, float machine_position_rad) {
  g_encoder_raw_snapshot = raw;
  g_machine_position_snapshot_rad = machine_position_rad;
  g_encoder_snapshot_valid = 1U;
}

static uint16_t CurrentEncoderRawForStatus() {
  if (g_encoder_snapshot_valid != 0U) {
    return g_encoder_raw_snapshot;
  }
  return static_cast<uint16_t>(foc_data.Mech_Angle_u16 >> 2);
}

static float CurrentMachinePositionForStatus() {
  if (g_encoder_snapshot_valid != 0U) {
    return g_machine_position_snapshot_rad;
  }
  return foc_data.Mech_Angle_rad;
}

static void FillMotorStatusSnapshot(CDCProtocol::MotorStatus &motor_status) {
  memset(&motor_status, 0, sizeof(motor_status));

  const uint16_t encoder_raw = CurrentEncoderRawForStatus();
  const float machine_position = CurrentMachinePositionForStatus();

  motor_status.position =
      FOCControl::MachineToUserPosition(machine_position);
  motor_status.velocity = foc_data.real_speed;
  motor_status.torque = foc_data.Iq_q15 / 32768.0f * BASE_CURRENT;

  if (foc_data.Ia_q15 != 0 || foc_data.Ib_q15 != 0 || foc_data.Ic_q15 != 0) {
    motor_status.ia = foc_data.Ia_q15 / 32768.0f * BASE_CURRENT;
    motor_status.ib = foc_data.Ib_q15 / 32768.0f * BASE_CURRENT;
    motor_status.ic = foc_data.Ic_q15 / 32768.0f * BASE_CURRENT;
  }

  motor_status.vbus = foc_data.Udc;
  motor_status.temperature = foc_data.ntc_temperature;
  motor_status.mode = static_cast<uint8_t>(MODE);
  motor_status.error_code = foc_data.driver_fault ? 0x01U : 0U;
  motor_status.enable_status = foc_data.enable_status ? 1U : 0U;
  motor_status.encoder_raw = encoder_raw;
}

extern "C" bool FOC_GetMotorStatusSnapshot(CDCProtocol::MotorStatus *status) {
  if (status == nullptr) {
    return false;
  }
  FillMotorStatusSnapshot(*status);
  return true;
}

// Observer::LESO leso(10.0f, 500.0f, 0.0002f);

// -------------------- 全局实例 --------------------

// // PID 控制器
// IdPID idPID;
// IqPID iqPID;
// SpeedPID speedPID;
// PositionPID positionPID;
// RatchetPID ratchetPID;
// DampingPID dampingPID;

namespace FOCControl {

FOC foc;

namespace PatternSpace {

Motor_Data Motor_data;
FOCData foc_data;
Ratchet_DampSmooth rd;
Mode MODE;
Calibration_State calib_State;
CalibrationData calib_data;
ADConverter::CalculationADC *adc_calculator = nullptr;
bool setcurrent_gear(PatternSpace::Ratchet_DampSmooth &rd, int current_gear) {
  if (current_gear < 1 || current_gear > 31) {
    return false; // 齿轮比必须在1到31之间
  }
  rd.current_gear = current_gear;
  return true;
}
} // namespace PatternSpace

// -------------------- 力矩计算 --------------------
// float Target_Torque(PatternSpace::Ratchet_DampSmooth &rd,
//                     PatternSpace::Mode mode, float current_angle) {
//   if (mode == PatternSpace::RATCHET_LOOP_MODE) {
//     rd.current_angle = current_angle;
//     rd.current_units = 360.0f / (float)rd.current_gear;
//     rd.target_angle =
//         roundf(rd.current_angle / rd.current_units) * rd.current_units;
//     rd.target_torque = rd.Kp * (rd.target_angle - rd.current_angle);
//     return rd.target_torque;
//   } else if (mode == PatternSpace::DAMPING_MODE) {
//     rd.target_torque = rd.Kp * (-1.0f) * current_angle;
//     return rd.target_torque;
//   }
//   return 0.0f;
// }

// float Actual_Torque(PatternSpace::Motor_Data &m, float Iq) {
//   m.Kt = 60.0f / (m.Kv * 2.0f * M_PI);
//   m.actual_torque = m.Kt * Iq;
//   return m.actual_torque;
// }

// -------------------- FOC 基础算法实现 --------------------

/**
 * @brief Park 变换：alpha/beta 电流 -> d/q 电流（Q15）
 */
CCMRAM_FUNC void FOC::Park(PatternSpace::FOCData &f) {
  int16_t cos_theta = q15_cos(f.Elec_Angle_u16);
  int16_t sin_theta = q15_sin(f.Elec_Angle_u16);

  f.Id_q15 = q15_mul(f.Ialpha_q15, cos_theta) + q15_mul(f.Ibeta_q15, sin_theta);
  f.Iq_q15 = q15_mul(f.Ibeta_q15, cos_theta) - q15_mul(f.Ialpha_q15, sin_theta);
}

/**
 * @brief 逆 Park 变换：d/q 电压 -> alpha/beta 电压（Q15）
 */
CCMRAM_FUNC void FOC::InversePark(PatternSpace::FOCData &f) {
  int16_t cos_theta = q15_cos(f.Elec_Angle_u16);
  int16_t sin_theta = q15_sin(f.Elec_Angle_u16);

  // InversePark：αβ = [cos -sin; sin cos] * dq
  f.Ualpha_q15 = q15_mul(f.Ud_q15, cos_theta) - q15_mul(f.Uq_q15, sin_theta);
  f.Ubeta_q15 = q15_mul(f.Ud_q15, sin_theta) + q15_mul(f.Uq_q15, cos_theta);
}
/**
 * @brief Clarke 变换：三相电流 -> alpha/beta 两相静止坐标（Q15）
 */
CCMRAM_FUNC void FOC::Clark(PatternSpace::FOCData &f) {

  const int32_t k_q15 = 0x5555; // 2/3 in Q15

  f.Ialpha_q15 = q15_mul(k_q15, (f.Ia_q15 - (f.Ib_q15 >> 1) - (f.Ic_q15 >> 1)));
  f.Ibeta_q15 =
      q15_mul(k_q15, q15_mul(SQRT_3_OVER_2_Q15, (f.Ib_q15 - f.Ic_q15)));
}

/**
 * @brief SVPWM 调制：根据 alpha/beta 电压计算三相占空比
 * @note 内含扇区判断、过调制限制和占空比限幅
 */
CCMRAM_FUNC void FOC::SVPWM(PatternSpace::FOCData &f) {
  // 1) Q15 输入（已按 Udc/√3 标幺）
  int32_t Ualpha = f.Ualpha_q15; // Q15
  int32_t Ubeta = f.Ubeta_q15;   // Q15

  // 2) 组合量 X/Y/Z（Q15）
  int32_t X = Ubeta; // U1/Ts
  int32_t Y =
      q15_mul(SQRT_3_OVER_2_Q15, Ualpha) - q15_mul(HALF_Q15, Ubeta); // U2/Ts
  int32_t Z =
      -q15_mul(SQRT_3_OVER_2_Q15, Ualpha) - q15_mul(HALF_Q15, Ubeta); // U3/Ts

  // 扇区判定
  int N = 0;
  if (X > 0)
    N += 1;
  if (Y > 0)
    N += 2;
  if (Z > 0)
    N += 4;

  int sector = 0;
  switch (N) {
  case 3:
    sector = 1;
    break; // X>0,Y>0
  case 1:
    sector = 2;
    break; // X>0
  case 5:
    sector = 3;
    break; // X>0,Z>0
  case 4:
    sector = 4;
    break; // Z>0
  case 6:
    sector = 5;
    break; // Y>0,Z>0
  case 2:
    sector = 6;
    break; // Y>0
  default:
    sector = 0;
    break;
  }
  sectorL = sector;

  // 3) 相邻有源矢量时间（无量纲Q15，>=0）
  int32_t T1 = 0, T2 = 0;
  switch (sector) {
  case 1:
    T1 = Y;
    T2 = X;
    break; // t4=Y, t6=X
  case 2:
    T1 = -Y;
    T2 = -Z;
    break; // t2=-Y, t6=-Z
  case 3:
    T1 = X;
    T2 = Z;
    break; // t2=X,  t3=Z
  case 4:
    T1 = -X;
    T2 = -Y;
    break; // t1=-X, t3=-Y
  case 5:
    T1 = Z;
    T2 = Y;
    break; // t1=Z,  t5=Y
  case 6:
    T1 = -Z;
    T2 = -X;
    break; // t4=-Z, t5=-X
  default:
    T1 = 0;
    T2 = 0;
    break;
  }
  if (T1 < 0)
    T1 = 0;
  if (T2 < 0)
    T2 = 0;

  // 4) 过调制保护：T1+T2 <= 1
  int32_t sum_T = T1 + T2;
  if (sum_T > ONE_Q15) {
    int32_t scale = q15_div(ONE_Q15, sum_T);
    T1 = q15_mul(T1, scale);
    T2 = q15_mul(T2, scale);
  }
  int32_t T0 = ONE_Q15 - T1 - T2;
  int32_t T0_half = T0 >> 1;
  // 按扇区分配（标准公式）
  int32_t Ta, Tb, Tc;
  switch (sector) {
  case 1: // 0°~60°
    Ta = T0_half + T1 + T2;
    Tb = T0_half + T2;
    Tc = T0_half;
    break;
  case 2: // 60°~120°
    Ta = T0_half + T2;
    Tb = T0_half + T1 + T2;
    Tc = T0_half;
    break;
  case 3: // 120°~180°
    Ta = T0_half;
    Tb = T0_half + T1 + T2;
    Tc = T0_half + T2;
    break;
  case 4: // 180°~240°
    Ta = T0_half;
    Tb = T0_half + T2;
    Tc = T0_half + T1 + T2;
    break;
  case 5: // 240°~300°
    Ta = T0_half + T2;
    Tb = T0_half;
    Tc = T0_half + T1 + T2;
    break;
  case 6: // 300°~360°
    Ta = T0_half + T1 + T2;
    Tb = T0_half;
    Tc = T0_half + T2;
    break;
  default:
    Ta = Tb = Tc = HALF_Q15;
    break;
  }
  // 限幅到[0, 1]
  if (Ta < 0)
    Ta = 0;
  else if (Ta > ONE_Q15)
    Ta = ONE_Q15;
  if (Tb < 0)
    Tb = 0;
  else if (Tb > ONE_Q15)
    Tb = ONE_Q15;
  if (Tc < 0)
    Tc = 0;
  else if (Tc > ONE_Q15)
    Tc = ONE_Q15;

  // 7) 输出：Q15 + PWM计数
  f.dA_q15 = Ta;
  f.dB_q15 = Tb;
  f.dC_q15 = Tc;

  f.dA = (int32_t)(((int64_t)PWM_PERIOD * Ta) >> 15);
  f.dB = (int32_t)(((int64_t)PWM_PERIOD * Tb) >> 15);
  f.dC = (int32_t)(((int64_t)PWM_PERIOD * Tc) >> 15);

  // f.dA = (float)f.dA_q15 / ONE_Q15 * PWM_PERIOD;
  // f.dB = (float)f.dB_q15 / ONE_Q15 * PWM_PERIOD;
  // f.dC = (float)f.dC_q15 / ONE_Q15 * PWM_PERIOD;
}

/**
 * @brief 写入 TIM1 CCR，占空比输出到三相 PWM
 */
CCMRAM_FUNC void FOC::Setpwm(PatternSpace::FOCData &f, float ratio) {
  auto duty_to_compare = [](int32_t duty, float scale) -> uint32_t {
    int32_t compare = PWM_PERIOD - static_cast<int32_t>(duty * scale);
    if (compare < 0) {
      compare = 0;
    } else if (compare > PWM_PERIOD) {
      compare = PWM_PERIOD;
    }
    return static_cast<uint32_t>(compare);
  };

  static const Pwm main_pwm(PwmId::Main);
  (void)main_pwm.compareTicks(1U, duty_to_compare(f.dA, ratio));
  (void)main_pwm.compareTicks(2U, duty_to_compare(f.dB, ratio));
  (void)main_pwm.compareTicks(3U, duty_to_compare(f.dC, ratio));
}

/**
 * @brief 机械角 -> 电角（float 角度版本）
 */
CCMRAM_FUNC void FOC::Mechanical_to_Electrical(PatternSpace::FOCData &f) {
  // 计算电角度（考虑极对数）
  // 机械角度范围：0-360°，乘以极对数后：0-(360°×pole_pairs)
  float mech_angle_deg = f.Mech_Angle - f.Mech_Zero;
  if (mech_angle_deg < 0)
    mech_angle_deg += 360.0f;

  float elec_angle_deg = mech_angle_deg * f.pole_pairs; // 乘以极对数

  // 电角度归一化到 0-360°
  elec_angle_deg = fmodf(elec_angle_deg, 360.0f);
  if (elec_angle_deg < 0)
    elec_angle_deg += 360.0f;

  // 转换为 Q15 格式 (0-65535 对应 0-360°)
  f.Elec_Angle_u16 = (uint16_t)(elec_angle_deg * 65536.0f / 360.0f);
}

/**
 * @brief 机械角 -> 电角（u16 周期角版本）
 */
CCMRAM_FUNC void FOC::Mechanical_to_Electrical_u16(PatternSpace::FOCData &f) {
  // if (f.Mech_Angle != 0.0f || f.Mech_Zero != 0.0f) {
  // ✅ 原为 std::fmod(q15_mul(...), 65535.0f) —— 双精度版本。
  //    M4F 上 fpv4-sp-d16 没有硬件 double，一次 std::fmod 是纯软件实现，
  //    而这个函数是 CCMRAM 热路径、每个 PWM 周期都跑。
  //    操作数本身就是 int32_t，整数 % 与 fmod(...,65535.0) 在 |v|<2^31 时
  //    结果逐位相同，同时让 __ieee754_fmod + fmod + veneer 共 628 B 可被回收。
  int32_t elec_angle_deg =
      q15_mul((f.Mech_Angle_u16 - f.Mech_Zero_u16) << 2, f.pole_pairs) % 65535;
  if (elec_angle_deg < 0)
    elec_angle_deg += 65535;
  else if (elec_angle_deg >= 65535)
    elec_angle_deg -= 65535;
  f.Elec_Angle_u16 = elec_angle_deg;
  // }
}
/**
 * @brief 基础开环 SVPWM：固定 q 轴电压 + 固定角速度旋转
 */
void OpenLoopSVPWM(FOC &foc, PatternSpace::FOCData &f) {
  constexpr float kOpenLoopBusVoltage = 24.0f;
  constexpr float kOpenLoopVoltage = 2.0f;
  float Udc_base = kOpenLoopBusVoltage / SQRT_3;
  f.Ud_q15 = 0;
  f.Uq_q15 = base_to_q15(kOpenLoopVoltage, Udc_base);
  f.Delta_Angle = 0.0193f;
  // 角度更新
  f.Mech_Angle += f.Delta_Angle;
  if (f.Mech_Angle >= 360.0f)
    f.Mech_Angle -= 360.0f;

  foc.Mechanical_to_Electrical(f);
  foc.InversePark(f);
  foc.SVPWM(f);
  foc.Setpwm(f, RATIO);
}

/**
 * @brief 开环音频模式：在 dq 电压上叠加音频信号
 * @note 本质是“电压调制发声”，不用于高精度伺服控制
 */
void OpenLoopSVPWM_WithMusic(FOC &foc, PatternSpace::FOCData &f) {
  f.Udc = 15.0f;
  float Udc_base = 15.0f / SQRT_3;

  // 系统参数
  const float interrupt_freq = 10000.0f;    // TIM1中断频率
  const float base_rotation_speed = 0.005f; // 慢速旋转（可设为0）
  const float base_voltage = 0.4f;          // 基础电压
  const float audio_volume = 0.9f;          // 音量系数

  // 获取音频参数
  float audio_freq_hz = 0.0f;
  float audio_amplitude = 0.0f;
  MusicPlayer::GetAudioParams(audio_freq_hz, audio_amplitude);

  // 生成音频调制信号
  static float audio_phase = 0.0f;
  float audio_signal = 0.0f;

  if (audio_freq_hz > 0) {
    // 相位累加（关键修正）
    float phase_increment = (audio_freq_hz / interrupt_freq) * M_2PI;
    audio_phase += phase_increment;
    if (audio_phase >= M_2PI)
      audio_phase -= M_2PI;

    // ✅ 原为 sinf(audio_phase) * audio_amplitude * audio_volume：
    //    sinf 会把 libm 的三角大参数归约整条拖进镜像 ——
    //    __kernel_rem_pio2f(1230) + __ieee754_rem_pio2f(608) +
    //    __kernel_sinf(144) + __kernel_cosf(176) + sinf(140) + two_over_pi 表
    //    约 3.1 KB，再连带双精度软浮点（__muldf3/__adddf3/__subdf3 约 1.9 KB），
    //    合计约 5 KB FLASH。而本工程本来就有一张 256 点、带线性插值的
    //    Q15 正弦表（q15_sin），整个 FOC 内核也都在用 Q15 —— 用 sinf 反而不一致。
    //    精度代价：相位由 float 量化到 u16（2π/65536 ≈ 9.6e-5 rad）叠加表插值
    //    误差，合成误差 < 7e-5（约 -83 dB），远低于 16bit PWM 自身量化，
    //    且本函数只用于"开环发声"演示模式，不参与任何闭环控制。
    //    注意：audio_phase 的 float 累加逻辑保持原样（频率特性逐位不变），
    //    只把正弦求值换成查表。
    const uint16_t audio_angle_u16 =
        static_cast<uint16_t>(audio_phase * (65536.0f / M_2PI));
    audio_signal = static_cast<float>(q15_sin(audio_angle_u16)) *
                   (audio_amplitude * audio_volume * (1.0f / 32768.0f));
  }

  // 更新机械角度
  f.Mech_Angle += base_rotation_speed;
  if (f.Mech_Angle >= 360.0f)
    f.Mech_Angle -= 360.0f;

  // 设置dq轴电压（方案选择）

  // 方案1：仅q轴调制（简单）
  // f.Ud_q15 = 0;
  // f.Uq_q15 = base_to_q15(base_voltage + audio_signal, Udc_base);

  // 方案2：双轴调制（更好音质，取消注释使用）
  f.Ud_q15 = base_to_q15(audio_signal * 0.5f, Udc_base);
  f.Uq_q15 = base_to_q15(base_voltage + audio_signal * 0.5f, Udc_base);

  // 限幅保护
  int32_t max_voltage_q15 = base_to_q15(0.95f, Udc_base);
  if (f.Uq_q15 > max_voltage_q15)
    f.Uq_q15 = max_voltage_q15;
  if (f.Uq_q15 < -max_voltage_q15)
    f.Uq_q15 = -max_voltage_q15;

  // FOC变换
  foc.Mechanical_to_Electrical(f);
  foc.InversePark(f);
  foc.SVPWM(f);
  foc.Setpwm(f, RATIO);
}

// -------------------- 校准 --------------------
/**
 * @brief 零点校准状态机
 * @return true 表示校准完成并得到 Mech_Zero_u16
 */
bool CalibrateZeroPoint(FOC &foc, PatternSpace::FOCData &f,
                        PatternSpace::CalibrationData &calib,
                        PatternSpace::Calibration_State &calib_State,
                        Communication::MT6816Sensor &mt6816sensor) {
  // 转化成q15格式
  f.Ud_q15 = base_to_q15(calib.Calib_Ud, f.Udc / SQRT_3);
  f.Uq_q15 = base_to_q15(calib.Calib_Uq, f.Udc / SQRT_3);

  switch (calib_State) {
  case PatternSpace::START_CALIBRATION:
    calib.Calib_Counts++;
    if (calib.Calib_Counts > calib.Calib_Time) {
      calib_State = PatternSpace::SAMPLE_ANGLES;
      calib.Calib_Counts = 0;
    }
    break;

  case PatternSpace::SAMPLE_ANGLES:
    if (calib.Sample_Count < calib.Sample_Time) {
      int32_t raw_value = mt6816sensor.get_raw_value();
      int32_t raw_value_u16 = ((int32_t)raw_value) << 2; // 转为q15格式
      calib.Calib_Raw_value += raw_value_u16;
      calib.Sample_Count++;
    } else {
      f.Mech_Zero_u16 = calib.Calib_Raw_value >> 10; // 取平均值
      /* ★★ 2026-10-06 修复：校准后必须同步更新【浮点】机械零点 + 位置反馈 + 规划器
       *
       * 问题：位置反馈走的是 `get_angle_absolute_rad(f.Mech_Zero)` ——
       *       它用的是**浮点度数** `Mech_Zero`；而换相用的是 `Mech_Zero_u16`。
       *       原来这里**只更新了 _u16**，浮点 `Mech_Zero` 还是开机时从 Flash
       *       加载的旧值 ⇒ 校准完位置读数带一个固定偏移，**必须重启才正确**。
       *       （这正是现场"编码器 9109 / 机械零点 36436 看着对，但位置 rad 明显不对"
       *         的原因。）
       *
       * 实测证据（6 号板运行时校准后立即读取）：
       *   Mech_Zero_u16 = 36436 → 200.08°（新值，已写 Flash ✅）
       *   浮点 Mech_Zero 仍是旧值 13236 × 360/65536 = 72.70°（❌ 未更新）
       *   编码器 raw 9111 → 当前角 200.22°
       *   ⇒ get_angle_absolute_rad = 200.22 − 72.70 = 127.52° = 2.226 rad
       *   实测 foc_data.Mech_Angle_rad = 2.219 rad —— 完全吻合，确认根因。
       *
       * 修法：与 FOC_ApplyUserZeroRaw() 保持一致 ——
       *   ① 由 _u16 反算浮点度数（Q15 → 度：u16/65536 × 360）
       *   ② 重算 Mech_Angle_rad / Position_target
       *   ③ 重新同步轨迹规划器，避免坐标系跳变 */
      f.Mech_Zero = static_cast<float>(f.Mech_Zero_u16) * 360.0f / 65536.0f;
      {
        const float calibrated_pos =
            mt6816sensor.get_angle_absolute_rad(f.Mech_Zero);
        f.Mech_Angle_rad = calibrated_pos;
        f.Position_target = calibrated_pos;
        position_planner.setCurrentPosition(calibrated_pos);
        position_planner.setTarget(calibrated_pos);
      }
      calib_State = PatternSpace::IDLE;
      return true;
    }

    break;

  case PatternSpace::IDLE:
    return false;
    break;

  default:
    return false; // 防止遗漏状态处理
    break;
  }

  f.Elec_Angle_u16 = 0;
  foc.InversePark(f);
  foc.SVPWM(f);
  foc.Setpwm(f, RATIO);

  return false; // 默认返回false表示仍在校准中
}

// // -------------------- 各种闭环控制 --------------------

/**
 * @brief 纯电流环：采样电流 -> Clarke/Park -> PID -> 逆变换 -> SVPWM
 */
static void CurrentLoop(FOC &foc, PatternSpace::FOCData &f,
                        PIDController &idPID, PIDController &iqPID) {

  foc.Clark(f);
  foc.Park(f);

  // ✅ Q15归一化因子是32768（2^15）
  f.Ud_q15 = idPID.calculateWithDt(
      f.Id_q15, f.Id_target / BASE_CURRENT * 32768.0f, BASE_TS, 32767.0f);
  f.Uq_q15 = iqPID.calculateWithDt(
      f.Iq_q15, f.Iq_target / BASE_CURRENT * 32768.0f, BASE_TS, 32767.0f);

  foc.Mechanical_to_Electrical(f);

  foc.InversePark(f);
  foc.SVPWM(f);
  foc.Setpwm(f, RATIO);
}

// ========== 速度环和位置环已移到中断中实现（TIM1回调） ==========
// 原因：需要精确控制执行频率和嵌套逻辑

// 位置环 (500Hz执行)
// ========== 位置环（已废弃，逻辑移到TIM1中断中） ==========
// 原因：位置环现在使用P-I控制，直接输出电流，不经过速度环
/*
static void PositionLoop(FOC &foc, PatternSpace::FOCData &f,
                        Communication::MT6816Sensor &mt6816sensor,
                        PIDController &idPID, PIDController &iqPID,
                        PIDController &speedPID, PIDController &positionPID) {
  // ... 代码已移到TIM1中断
}
*/

// static void RatchetMode(FOC &foc, PatternSpace::FOCData &f,
//                         Communication::MT6816Sensor &mt6816sensor,
//                         PatternSpace::Ratchet_DampSmooth &Rat_DS,
//                         PatternSpace::Mode mode,
//                         PatternSpace::Motor_Data &Motor_Data, IdPID &idPID,
//                         IqPID &iqPID, RatchetPID &ratchetPID) {

//   // 将Q15格式的电流转换为实际物理电流值（安培）
//   float actual_Iq = q15_to_base(f.Iq_q15, BASE_CURRENT);
//   Rat_DS.actual_torque = Actual_Torque(Motor_Data, actual_Iq); //
//   计算实际力矩

//   int32_t mechanical_angle_q15 = mt6816sensor.get_raw_value(); //
//   获取机械角度 f.mechanical_angle_q15 = mechanical_angle_q15 << 1; //
//   转换为Q15格式 Rat_DS.target_torque = Target_Torque(Rat_DS, mode,
//   mt6816sensor.get_angle());

//   // 力矩环使用标幺值计算
//   f.Iq_target = ratchetPID.calculate(
//       float_to_base(Rat_DS.actual_torque, BASE_TORQUE),
//       float_to_base(Rat_DS.target_torque, BASE_TORQUE), 1.0f); // 标幺化限幅

//   foc.Mechanical_to_Electrical(f);
//   foc.Clark(f);
//   foc.Park(f);

//   // 电流环使用物理量计算
//   float Ud_float =
//       idPID.calculate(q15_to_float(f.Id_q15) * BASE_CURRENT, //
//       转换为物理电流
//                       f.Id_target,                           //
//                       物理电流目标值 BASE_CURRENT); // 电流限幅

//   float Uq_float =
//       iqPID.calculate(q15_to_float(f.Iq_q15) * BASE_CURRENT, //
//       转换为物理电流
//                       f.Iq_target,                           //
//                       物理电流目标值 BASE_CURRENT); // 电流限幅

//   f.Ud_q15 = float_to_q15(Ud_float);
//   f.Uq_q15 = float_to_q15(Uq_float);

//   foc.Mechanical_to_Electrical(f);
//   foc.InversePark(f);
//   foc.SVPWM(f);
//   foc.Setpwm(f, RATIO);
// }
// void DampingMode(FOC &foc, PatternSpace::FOCData &f,
//                  Communication::MT6816Sensor &mt6816sensor,
//                  PatternSpace::Ratchet_DampSmooth &Rat_DS,
//                  PatternSpace::Mode mode, PatternSpace::Motor_Data
//                  &Motor_Data, IdPID &idPID, IqPID &iqPID, DampingPID
//                  &dampingPID) {

//   int16_t mechanical_angle_q15 = mt6816sensor.get_raw_value();
//   f.mechanical_angle_q15 = mechanical_angle_q15 << 1;
//   f.Speed = f.speed_filter.lowPassFilter(mt6816sensor.get_speed(f.Ts),
//                                          0.3f); // TODO: 替换为传感器速度

//   Rat_DS.actual_torque =
//       Actual_Torque(Motor_Data, q15_to_base(f.Iq_q15, BASE_CURRENT));
//   Rat_DS.target_torque = Target_Torque(Rat_DS, mode, f.Speed);

//   f.Iq_target = dampingPID.calculate(
//       float_to_base(Rat_DS.actual_torque, BASE_TORQUE),
//       float_to_base(Rat_DS.target_torque, BASE_TORQUE), 1.0f);

//   foc.Mechanical_to_Electrical(f);
//   foc.Clark(f);
//   foc.Park(f);
//   float Ud_float = idPID.calculate(q15_to_float(f.Id_q15),
//                                    float_to_base(f.Id_target, BASE_CURRENT),
//                                    1.0f); // 标幺化计算pid
//   float Uq_float = iqPID.calculate(q15_to_float(f.Iq_q15),
//                                    float_to_base(f.Iq_target, BASE_CURRENT),
//                                    1.0f); // 标幺化计算pid
//   f.Ud_q15 = float_to_q15(Ud_float);
//   f.Uq_q15 = float_to_q15(Uq_float);
//   foc.Mechanical_to_Electrical(f);
//   foc.InversePark(f);
//   foc.SVPWM(f);
//   foc.Setpwm(f, RATIO);
// }

} // namespace FOCControl

/**
 * @brief 初始化位置轨迹规划器
 * @param current_pos_rad 当前实际位置（弧度）
 * @param target_pos_rad  目标位置（弧度，可为 NaN 表示仅初始化当前位置）
 */
void FOCControl::initPositionPlanner(float current_pos_rad,
                                     float target_pos_rad) {
  position_planner.setCurrentPosition(current_pos_rad);
  // 如果提供了目标位置，立即规划（最短路径）
  if (!__builtin_isnan(target_pos_rad)) {
    position_planner.setTarget(target_pos_rad);
  }
}

using FOCControl::PatternSpace::foc_data;

// 全局变量：当前电机ID（与System.cpp的注册ID一致）
static uint16_t g_motor_id = SystemConfig::MOTOR_CAN_RX_ID;

static void SyncRuntimeMotorCanId() {
  g_motor_id = MotorComm::Slave::getCurrentRxID();
}

// -------------------- CAN命令处理 --------------------
/**
 * @brief 处理收到的 CAN 控制命令并更新模式/目标值
 */
void ProcessCANCommand() {
  if (FOC_IsLocalControlActive() != 0U) {
    return;
  }

  MotorComm::MotorDataFloat cmd_data;
  SyncRuntimeMotorCanId();

  // 检查是否有新的CAN命令
  if (MotorComm::Slave::getMotorCommandFloat(g_motor_id, cmd_data)) {
    FOC_UseCanControl();
    // 根据使能状态决定是否执行命令
    if (cmd_data.enable_status == 1) {
      FOCControl::TimerManager::TIM_StartPWM();
      FOC_SetControlOutputArmed(1U);
      foc_data.enable_status = true;
      // 根据控制模式设置目标值
      switch (cmd_data.mode_status) {
      case 0: // 位置模式：目标值由 G4 内部梯形规划器缓启动执行
        FOCControl::PatternSpace::MODE = POSITION_LOOP_MODE;
        foc_data.Position_target = cmd_data.position;
        foc_data.Speed_target = 0.0f;

        break;

      case 1: // 速度模式
        FOCControl::PatternSpace::MODE = SPEED_LOOP_MODE;
        foc_data.Speed_target = cmd_data.velocity; // ✅ 直接使用RPM，不转换
        break;

      case 2: // 扭矩模式
        FOCControl::PatternSpace::MODE = TORQUE_MODE;
        foc_data.Torque_target = cmd_data.torque_current;
        break;

      case 3: // 电流模式
        FOCControl::PatternSpace::MODE = CURRENT_LOOP_MODE;
        foc_data.Iq_target = cmd_data.torque_current; // 直接使用电流值
        foc_data.Id_target = 0.0f;
        break;

      default:
        // 未知模式，保持当前模式
        break;
      }
    } else {
      // 禁用时，设置目标为0（保持当前模式但目标为0）
      foc_data.Speed_target = 0.0f;
      foc_data.Torque_target = 0.0f;
      foc_data.Iq_target = 0.0f;
      foc_data.Id_target = 0.0f;
      foc_data.enable_status = false;
      FOC_SetControlOutputArmed(0U);
      FOCControl::TimerManager::TIM_StopPWM();
    }
  }
}

/**
 * @brief 主循环模式调度（非中断分支）
 * @note 速度/位置/扭矩主逻辑已迁移到 TIM1 中断，这里保留开环/校准/电流环路径
 */
void Running() {
  switch (FOCControl::PatternSpace::MODE) {
  case OPEN_LOOP_MODE:
    if (foc_data.music_playing) {
      OpenLoopSVPWM_WithMusic(FOCControl::foc, foc_data);
    } else {
      OpenLoopSVPWM(FOCControl::foc, foc_data); // 原始开环
    }
    break;
  case CALIBRATION_MODE:
    save_flag =
        CalibrateZeroPoint(FOCControl::foc, foc_data, calib_data,
                           FOCControl::PatternSpace::calib_State, mt6816sensor);
    if (save_flag) {
      // 校准完成，保存零点到Flash
      save_flag = false;
      FOC_mech_zero_u16 = foc_data.Mech_Zero_u16;
      FOC_save_zero_flag = 1;
    }
    break;
  case CURRENT_LOOP_MODE:
    CurrentLoop(FOCControl::foc, foc_data, IdPID, IqPID);
    break;

  default:
    break;
  }
}

// -------------------- ADC --------------------
// 注入转换完成回调
/**
 * @brief ADC 注入组转换完成回调
 * @note 采样三相电流，做偏置校正和滤波后写入 foc_data（Q15）
 */
CCMRAM_FUNC void FOC_OnPhaseAdc(uint8_t trigger_channel,
                                const AdcSample *samples, uint8_t count,
                                void *arg) {
  (void)trigger_channel;
  (void)arg;
  if ((samples == nullptr) || (count < 3U)) {
    return;
  }
    // 读取ADC值
    // DWT_StartTiming(); // 开始计时
    int32_t IA = samples[0].value;
    int32_t IB = samples[1].value;
    int32_t IC = samples[2].value;
    // 获取偏置值
    float ia_bias = 0.0f, ib_bias = 0.0f, ic_bias = 0.0f;
    if (FOCControl::PatternSpace::adc_calculator != nullptr) {
      ADConverter::AdcBias bias =
          FOCControl::PatternSpace::adc_calculator->getBias();
      ia_bias = bias.iaBias;
      ib_bias = bias.ibBias;
      ic_bias = bias.icBias;
    }

    // 减去偏置
    int32_t IA_corrected = IA - (int32_t)ia_bias;
    int16_t IB_corrected = IB - (int16_t)ib_bias;
    int16_t IC_corrected = IC - (int16_t)ic_bias;

    g_adc_debug_ia = IA_corrected;
    g_adc_debug_ib = IB_corrected;
    g_adc_debug_ic = IC_corrected;

    // 使用结构体内的滤波器处理数据
    int32_t ia_filtered =
        FOCControl::PatternSpace::foc_data.ia_filter.lowPassFilter(IA_corrected,
                                                                   0.3f);
    int32_t ib_filtered =
        FOCControl::PatternSpace::foc_data.ib_filter.lowPassFilter(IB_corrected,
                                                                   0.3f);
    int32_t ic_filtered =
        FOCControl::PatternSpace::foc_data.ic_filter.lowPassFilter(IC_corrected,
                                                                   0.3f);

    // 转换为实际物理值
    // if (FOCControl::PatternSpace::adc_calculator != nullptr) {
    //   FOCControl::PatternSpace::foc_data.Ia_A =
    //       FOCControl::PatternSpace::adc_calculator->calculateCurrent(
    //           ia_filtered);
    //   FOCControl::PatternSpace::foc_data.Ib_A =
    //       FOCControl::PatternSpace::adc_calculator->calculateCurrent(
    //           ib_filtered);
    //   FOCControl::PatternSpace::foc_data.Ic_A =
    //       FOCControl::PatternSpace::adc_calculator->calculateCurrent(
    //           ic_filtered);
    // }

    // ✅ 转换为Q15格式：左移4位（×16），范围从±2048扩展到±32768

    FOCControl::PatternSpace::foc_data.Ib_q15 = -(int32_t)(ia_filtered << 4);
    FOCControl::PatternSpace::foc_data.Ic_q15 = -(int32_t)(ib_filtered << 4);
    FOCControl::PatternSpace::foc_data.Ia_q15 = -(int32_t)(ic_filtered << 4);
#ifdef GB4310_MUSIC_TEST
    if (FOCControl::PatternSpace::adc_calculator != nullptr)
        music_adc_sequence.fetch_add(1, std::memory_order_relaxed);
#endif
    FOC_QueueVofaRawFrameFromIsr(FOCControl::PatternSpace::foc_data.Ia_q15,
                                 FOCControl::PatternSpace::foc_data.Ib_q15,
                                 FOCControl::PatternSpace::foc_data.Ic_q15);
    // vofa_JustFloat_output(FOCControl::PatternSpace::foc_data.Ia_q15,
    //                       FOCControl::PatternSpace::foc_data.Ib_q15,
    //                       FOCControl::PatternSpace::foc_data.Ic_q15,
    //                       FOCControl::PatternSpace::foc_data.Udc);

    // adc_execution_cycles = DWT_StopTiming();
    // adc_execution_us = DWT_CyclesToUs(adc_execution_cycles);

    // // 更新最大执行时间
    // if (adc_execution_us > max_adc_us) {
    //   max_adc_cycles = adc_execution_cycles;
    //   max_adc_us = adc_execution_us;
    // }
}
// -------------------- 中断 --------------------
// -------------------- 中断 --------------------
uint8_t flag = 0;

// -------------------- CAN反馈数据更新 --------------------
/**
 * @brief 组装并发送电机状态反馈（CAN + CDC）
 */
void UpdateCANFeedback() { // Timebase 中断（1ms）

  // ✅ 相位锚定（2026-10-01）：把发送相位钉在"最近一次收到点名自己那条命令"的时刻。
  //
  //    为什么这样就确定性错开 ——
  //      `feedback_counter` 是**每块板各自的 static**，从上电起自由跑，6 块板相位
  //      互不相干。老做法（写死 kSendOffsets={0,2,3,5,7,8}）只能保证"每节点每
  //      10ms 发一次"，**不保证两节点不撞进同一毫秒**：6 个相位均匀随机时，
  //      每个 10ms 窗口平均有 ≈1.3 对重叠。撞上只是仲裁排先后、不丢数据，
  //      但**延迟不确定**，而且相位差不便复现。
  //      现在改成以命令为锚点后，相位 = 锚点时刻 mod 10ms。而 H7 是
  //      **5ms round-robin 逐个点名**（`kH7CommandPeriodMs=5U`，顺序 0..5），
  //      所以 6 块板"收到自己命令"的时刻**天然依次相差 5ms** ——
  //      这是同一个总线事件，与各板上电时刻无关。
  //      ⇒ 节点 i 的相位 = (5·i + kSendOffsets[i]) mod 10
  //      取 offset = i/2 得相位 {0, 5, 1, 6, 2, 7} —— 两两不同，窗口内不再撞车。
  //
  //    ⚠️ 强耦合，改 H7 时必须同步复核：kSendOffsets 是按
  //       「H7 以 5ms 轮询 6 个节点、顺序 0..5」推出来的。
  //       10ms 周期 ÷ 5ms 点名间隔 = 2 个同余类，每类只能塞 3 个互不重叠的相位，
  //       所以 offset 必须取 {0,0,1,1,2,2} 这种"每两个节点共用一档"的形状。
  //       若改 `kH7CommandPeriodMs` / 节点数 / 点名顺序，这里**必须重算**，
  //       否则相位重新重叠，最坏退化成原来的"6 节点同刻齐发"。
  //
  //    ⚠️ 另一个副作用（是特性不是 bug）：它天然实现了"主机掉线就不发" ——
  //       下面那道闸门在主机静默 >200ms 时直接停发并从机侧省掉 21% 总线占用。
  //
  //    稳态下复位不产生相位漂移：命令周期 30ms 是反馈周期 10ms 的整数倍，
  //    所以每一次"新锚点"到达时 counter 本来就该是 0，复位等于是空操作；
  //    它的真正作用只是把上电后的**自由相位一次性钉到命令到达时刻**。
  //    掉一两条命令（60ms/90ms）同理，仍是 10 的整数倍，不会错相位。
  static uint32_t feedback_counter = 0;
  static uint32_t last_anchor_ms = 0;

  const uint8_t motor_index = static_cast<uint8_t>(
      SystemConfig::MOTOR_CAN_TX_ID - 0x101); // 0x101→0 ... 0x106→5
  if (motor_index >= 6U) { // 理论不可达：节点 ID 已限 1..6
    return;
  }
  static constexpr uint32_t kFeedbackPeriodTicks = 10U; // 1ms × 10 = 10ms → 100Hz
  static constexpr uint8_t kSendOffsets[6] = {0U, 0U, 1U, 1U, 2U, 2U};

  // ---- 锚点维护 & "主机在线"闸门（合并成一道）----
  // `getLastRxTimestamp()` 只在**收到发给自己的合法命令**时被刷新
  // （Communication.cpp:682 `handleReceivedCommandFloat` 内，已过 ID 校验），
  // 所以它天然就是我们要的锚点，不需要新加全局量。
  const uint32_t anchor_ms = MotorComm::Slave::getLastRxTimestamp();
  if (anchor_ms == 0U || !MotorComm::Slave::isCANConnected()) {
    // 上电后还没收到过命令，或主机已静默 >200ms（CAN_TIMEOUT_MS）
    // → 不发，并把相位复位，等下一次点名重新锚定。
    feedback_counter = 0U;
    last_anchor_ms = 0U;
    return;
  }
  if (anchor_ms != last_anchor_ms) {
    last_anchor_ms = anchor_ms;
    feedback_counter = 0U; // 新锚点 → 相位归位（稳态下本就是 0，见上方注释）
  }

  const bool send_now = (feedback_counter == kSendOffsets[motor_index]);
  // ⚠️ 计数器必须"每拍都自增、包含发送那一拍"。若像原注释那样在发送时归零就
  //    不再自增，偏移为 0 的节点会在归零后立刻再次命中 → 变成每拍都发。
  if (++feedback_counter >= kFeedbackPeriodTicks) {
    feedback_counter = 0U;
  }
  if (!send_now) {
    return;
  }

  // 到达本节点时隙，执行发送

  // 获取当前FOC状态
  float machine_position =
      mt6816sensor.get_angle_absolute_rad(foc_data.Mech_Zero);
  float current_position =
      FOCControl::MachineToUserPosition(machine_position);

  // ⚠️ 原写法是 mt6816sensor.get_speed(0.01f)。而 FOC_OnPwmReload 里的速度环
  //    （2kHz）也在调同一个 get_speed(dt)，dt = 10/20000 = 0.5ms。
  //    MT6816Sensor::get_speed 的内部状态 m_last_angle_speed / m_speed_filtered_prev
  //    是成员变量、两个上下文共用 —— 谁先调谁就把这段位移"吃掉"并抹掉，
  //    下一次调用只能拿到剩下的。于是这里的 delta 实际只对应约 0.5ms 的转动，
  //    却除以 10ms → 上报速度严重失真；而这个 velocity 经 CAN 传到 H7 后会被
  //    换算成 dphi1/dphi4 喂给平衡控制器的关节阻尼项，直接影响稳定性。
  //    改为直接复用 2kHz 更新、且已在下方 armed 提前 return 之前刷新过的
  //    foc_data.real_speed（单位同样是 RPM），彻底消除双上下文竞态。
  float current_velocity = foc_data.real_speed; // ✅ 复用 2kHz 速度环结果（RPM）

  // ✅ 反馈实际电流（从ADC测量+Park变换得到）
  float Iq_actual = foc_data.Iq_q15 / 32768.0f *
                    BASE_CURRENT;   // Q15 → 物理电流（Q15归一化因子是32768）
  float current_torque = Iq_actual; // 反馈实际测量电流

  uint8_t error_code =
      foc_data.driver_fault ? 0x01 : 0; // bit0: driver fault (nFAULT)

  /* ★★★ 2026-10-06 修复「温度全程低 50℃」—— 这里漏了协议要求的 +50 ★★★
   *
   * 协议（`Communication.hpp:79`）明确写着：
   *     int8_t temperature;   // 电机温度 (°C-50) (1字节)
   * 也就是要把【摄氏度 + 50】放进这个字节，接收端再 −50 还原。
   *
   * 而这里是 `(int8_t)ntc_temperature` —— **直接强转，没有 +50**。
   * `Communication.cpp:643` 的 `sendMotorFeedback()` 也是原样拷贝，同样不加。
   * ⇒ 整个工程【没有任何一处】在做这个 +50 ⇒ 上报值恒定低 50℃。
   *
   * 实测证据（`g431_vs_h7_temp.py`，把链路两端同时读出来对照）：
   *     ADC2->DR = 1378        ⇒ 反推 NTC = 5.07kΩ ⇒ +41.0℃
   *     foc_data.ntc_temperature = 40.70℃      ← 固件算得对
   *     CAN 帧 +17 字节          = 42 (0x2A)     ← 应该是 40+50 = 90
   *     H7 上报                  = −8℃           ← 42−50
   * ⇒ 传感器、ADC、β 公式换算【全部正确】，只差这一句偏移。
   *
   * 影响：现场"电机烫手（六七十度）却上报 −8/−2℃"，
   *   导致任何基于上报温度的过热保护都【永远不会触发】——
   *   这是最危险的一类故障（保护形同虚设且无人察觉）。
   *
   * ⚠️ 加 +50 后要【同时】确认 H7 侧确实会 −50 还原。
   *    注意 H7 的 `MotorComm.cpp:119` 是 `rx_data.temperature =
   *    raw_data.temperature;`（单纯拷贝），
   *    真正做 −50 的是【显示/上报】那一层（`h7read.py` / `h7temp.py` 里的
   *    `temp_byte - 50`）。⇒ 两侧现在终于对齐了。
   *
   * ⚠️ 限幅：+50 后范围是 50~305，超出 int8_t(±127) 会溢出。
   *    正常工况 0~100℃ ⇒ 50~150，仍在 int8_t 内；但为安全起见把
   *    原始温度先钳到 [−50, +77]，保证 +50 后不越界 int8_t。 */
  float temp_c = FOCControl::PatternSpace::foc_data.ntc_temperature;
  if (temp_c < -50.0f) temp_c = -50.0f;
  if (temp_c > 77.0f) temp_c = 77.0f;   /* 77+50 = 127，int8_t 上限 */
  int8_t temperature = (int8_t)(temp_c + 50.0f);

  // ✅ 修复：将内部MODE枚举转换为FDCAN协议定义的mode值
  uint8_t mode_status;
  switch (FOCControl::PatternSpace::MODE) {
  case FOCControl::PatternSpace::POSITION_LOOP_MODE:
    mode_status = 0; // 协议：POSITION_MODE
    break;
  case FOCControl::PatternSpace::SPEED_LOOP_MODE:
    mode_status = 1; // 协议：VELOCITY_MODE
    break;
  case FOCControl::PatternSpace::TORQUE_MODE:
    mode_status = 2; // 协议：TORQUE_MODE
    break;
  case FOCControl::PatternSpace::CURRENT_LOOP_MODE:
    mode_status = 3; // 协议：CURRENT_MODE
    break;
  case FOCControl::PatternSpace::MIT_MODE:
    mode_status = 4; // 协议：MIT_MODE
    break;
  default:
    mode_status = 0; // 其他模式默认为位置模式
    break;
  }

  uint8_t enable_status =
      FOCControl::PatternSpace::foc_data.enable_status; // 使能状态

  // 发送反馈数据到CAN（✅ velocity直接为RPM）
  MotorComm::Slave::sendMotorFeedback(
      MotorComm::Slave::getCurrentTxID(), current_position, current_velocity,
      current_torque,
      error_code, temperature, mode_status, enable_status,
      CurrentEncoderRawForStatus());

  // 更新CDC协议的电机状态（用于上位机监控）
  CDCProtocol::MotorStatus motor_status;
  motor_status.position = current_position;
  motor_status.velocity = current_velocity; // ✅ 直接为RPM
  motor_status.torque = current_torque;

  // 如果foc_data的电流都是0，使用一些非零测试值（调试）
  if (foc_data.Ia_q15 == 0 && foc_data.Ib_q15 == 0 && foc_data.Ic_q15 == 0) {
    // 电流数据无效，可能是ADC没有采集或电机没连接
    motor_status.ia = 0.0f;
    motor_status.ib = 0.0f;
    motor_status.ic = 0.0f;
  } else {
    motor_status.ia =
        foc_data.Ia_q15 / 32768.0f * BASE_CURRENT; // ✅ Q15归一化因子是32768
    motor_status.ib = foc_data.Ib_q15 / 32768.0f * BASE_CURRENT;
    motor_status.ic = foc_data.Ic_q15 / 32768.0f * BASE_CURRENT;
  }

  motor_status.vbus = foc_data.Udc;
  motor_status.temperature = temperature;
  motor_status.mode = static_cast<uint8_t>(FOCControl::PatternSpace::MODE);
  motor_status.error_code = error_code;
  motor_status.enable_status = enable_status;
  motor_status.encoder_raw = CurrentEncoderRawForStatus();

  CDCProtocol::UpdateMotorStatus(&motor_status);
}

/**
 * @brief 定时器中断主入口
 * TIM1：20kHz 控制主循环（位置/速度/扭矩外环 + 统一电流环）
 * TIM2：周期反馈任务（CAN 状态上报）
 */
CCMRAM_FUNC void FOC_OnPwmReload(uint32_t event_mask, void *arg) {
  (void)arg;
  if ((event_mask & BSP_PWM_EVENT_RELOAD) == 0U) {
    return;
  }
    DWT_StartTiming();

    // ✅ 周期性维护FDCAN（每次定时器中断调用）
    MotorComm::Slave::periodicMaintenance();

    // ✅ 读取MP6539 nFAULT引脚（低=故障：OCP/OTP等）
    // nFAULT是open-drain，故障时拉低，正常时上拉为高
    static const Gpio fault_pin(GpioId::Fault);
    foc_data.driver_fault = !fault_pin.read();
#ifdef GB4310_MUSIC_TEST
    struct Output {
        enum { period = 4250 }; // Timer ARR, checked against the board configuration.
        void arm() { FOC_Start(); }
        void stop() { FOC_Stop(); }
        void compare(int a, int b, int c) {
            static const Pwm pwm(PwmId::Main);
            pwm.compareTicks(1U, a);
            pwm.compareTicks(2U, b);
            pwm.compareTicks(3U, c);
        }
    } output;
    static_assert(Output::period == PWM_PERIOD);
    static MusicBench::Player player;
    constexpr int limit = static_cast<int>(0.45f * 32768.0f / BASE_CURRENT);
    const auto within_limit = [](int32_t current) { return current >= -limit && current <= limit; };
    player.tick(music_command.exchange(MusicBench::Command::None),
                music_adc_sequence.load(std::memory_order_relaxed), foc_data.driver_fault,
                within_limit(foc_data.Ia_q15) && within_limit(foc_data.Ib_q15) &&
                within_limit(foc_data.Ic_q15), output);
    return;
#endif
    const uint16_t encoder_raw = mt6816sensor.get_raw_value();

    // ⚠️ 原实现只写了 FOC_SetControlOutputArmed(0U)，**没有关 PWM**。
    //    而本函数在下方 `if (g_control_output_armed == 0U) { ... return; }` 处会
    //    提前返回，SVPWM()/Setpwm() 位于那个 return **之后** —— 于是 TIM1 的
    //    CCR1/2/3 会冻结在最后一次算出的占空比上，而 TIM1 还在跑。电机看到的是
    //    一个**静止的定子电压矢量** → 持续通直流 → 堵转发热，直到复位为止。
    //    显式的 FOC_CanStop()（enable=0）本来是对的，只有"超时"这条路漏了。
    //    现改为复用 FOC_CanStop()：语义完全对应（armed=0、目标清零、
    //    enable_status=false、TIM_StopPWM 关输出），且这条路径已在显式失能时
    //    从本中断上下文调用过，是安全的。
    //    ⚠️⚠️ 2026-10-06 更正：原注释在这里写的是
    //        "注意 TIM_StopPWM() 只做 forceOff + 关互补输出，**不停计数器**，
    //          所以 TIM1 更新中断照常跑，pollReceivedFrames() 还在收帧，重连可自恢复。"
    //        —— **这段推理是错的，而且正是它掩盖了一个致命死锁。**
    //
    //    事实：`TIM_StopPWM()` → `Pwm::forceOff()` → `bsp_pwm_force_off()`
    //          → **`bsp_pwm_stop()`**，最后两句是
    //              HAL_TIM_Base_Stop_IT(handle);   // UIE = 0
    //              HAL_TIM_Base_Stop(handle);      // CEN = 0  ← 计数器真的被停
    //          （`Clight/bsp/port/stm32/bsp_pwm_stm32.cpp:683-719`）
    //
    //    ⇒ 超时走进下面这个 `FOC_CanStop()`，会把 20 kHz TIM1 更新中断**一起关掉**；
    //      而 `periodicMaintenance()`（唯一的 CAN 收帧路径）就住在那个中断里
    //      ⇒ **收帧通路自己把自己掐死**，主机恢复发送也永远收不到，
    //        板子只能断电重启 —— 所谓"重连可自恢复"根本不成立。
    //
    //    实机铁证（1 号板，ST-Link hotplug 读运行中的板子）：
    //        g_foc_armed_clear_reason = 1（=CAN超时）
    //        g_control_output_armed   = 0
    //        TIM1->CR1 = 0x000000A0（CEN=0）  TIM1->DIER = 0（UIE=0）
    //        g_rx_count = 21201（说明它没被复位过，是**运行中**被关掉的）
    //
    //    修复：已挪进 `TimerManager::TIM_StopPWM()` —— 关完输出后调 `main_pwm.start()`
    //    把计数器与更新中断重新开起来（`complementaryOutputs(false)` 已把
    //    `output_enabled[]/pair_enabled[]` 置 false，所以不会打开电机输出）。
    //    ⇒ 现在这条超时路径**真的**能做到"关输出但保留收帧"，重连可自恢复。
    //    详见 `FOCController.hpp` 里 `TIM_StopPWM()` 的长注释与
    //    `docs/G431_BOOT_INTERRUPT_DEADLOCK.md`。
    if (FOC_IsLocalControlActive() == 0U &&
        !MotorComm::Slave::isCANConnected()) {
      // 只在"仍处于武装状态"时执行一次，避免 20 kHz 反复空转
      if (FOC_IsControlOutputArmed() != 0U) {
        g_foc_last_timeout_now_ms = Time::millis();
        g_foc_last_timeout_rx_ms = MotorComm::Slave::getLastRxTimestamp();
        // 先把位置目标钉在当前角度：FOC_CanStop() 本身不清 Position_target，
        // 若不清，重连后位置环会朝那个陈旧目标猛冲。
        foc_data.Position_target = foc_data.Mech_Angle_rad;
        FOC_CanStop();
        // FOC_CanStop() 内部会写 2（= 显式停止），这里改回 1 保留"超时"诊断语义
        g_foc_armed_clear_reason = 1U;
      }
    }

    // 更新编码器角度（每个PWM周期都更新，保证数据新鲜）
    FOCControl::PatternSpace::foc_data.Mech_Angle_u16 =
        static_cast<uint16_t>(encoder_raw << 2);
    mt6816sensor.get_angle();

    // 🚀 分频控制：速度环2kHz，位置环500Hz
    static uint8_t speed_div_counter = 0;
    static uint8_t position_div_counter = 0;

    speed_div_counter++;
    position_div_counter++;

    // 速度环分频标志（2kHz）
    bool speed_loop_tick = (speed_div_counter >= s_speed_loop_divider); // 10次
    if (speed_loop_tick) {
      speed_div_counter = 0;
    }

    // 位置环分频标志（500Hz）
    bool position_loop_tick =
        (position_div_counter >= s_position_loop_divider); // 40次
    if (position_loop_tick) {
      position_div_counter = 0;
    }

    // ✅ 无论什么模式，都在速度环频率（2kHz）更新速度
    if (speed_loop_tick) {
      const float dt = s_speed_loop_divider / 20000.0f;
      float current_speed = mt6816sensor.get_speed(dt);
      foc_data.real_speed = current_speed;
    }

    // ✅ 分层执行：外环更新目标，最后统一执行电流环
    Mode current_mode = FOCControl::PatternSpace::MODE;
    bool need_current_loop = false; // 标志：是否需要执行电流环

    static Mode s_last_outer_mode = NULL_MODE;
    static float s_mit_ramp = 0.0f;
    static float s_mit_last_iq = 0.0f;
    static float s_mit_spring_iq = 0.0f;
    static float s_torque_last_iq = 0.0f;
    static uint8_t s_mit_last_armed = 0U;
    const uint8_t mit_armed = FOC_IsControlOutputArmed();
    if (mit_armed != 0U && s_mit_last_armed == 0U) {
      s_mit_ramp = 0.0f;
      s_mit_last_iq = 0.0f;
      s_mit_spring_iq = 0.0f;
      s_torque_last_iq = 0.0f;
    }
    s_mit_last_armed = mit_armed;
    if (current_mode != s_last_outer_mode) {
      s_mit_spring_iq = 0.0f;
      if (current_mode == MIT_MODE) {
        s_mit_ramp = 0.0f;
        s_mit_last_iq = 0.0f;
        foc_data.Iq_target = 0.0f;
        s_mit_trace_target_valid = false;
      }
      if (current_mode == TORQUE_MODE) {
        s_torque_last_iq = 0.0f;
        foc_data.Iq_target = 0.0f;
      }
      s_last_outer_mode = current_mode;
    }

    // ✅ 绝对值编码器：直接用绝对角度减零点，无累积误差
    if (position_loop_tick || current_mode == MIT_MODE) {
      foc_data.Mech_Angle_rad =
          mt6816sensor.get_angle_absolute_rad(foc_data.Mech_Zero);
    }
    FOC_UpdateEncoderStatusSnapshot(encoder_raw, foc_data.Mech_Angle_rad);

    /* ★★ 2026-10-06 位置环「使能软启动」—— 防"上电/使能瞬间哐一声"的保险 ★★
     *
     * 为什么需要：这六个电机是**空载自由电机**，惯量极小。
     *   实测放大关系：0.45 A ⇒ 加速度 ≈ 10400 rad/s²
     *   ⇒ 哪怕只有 10 ms 的异常电流脉冲，转速就能冲到 ~103 rad/s（984 RPM）
     *   ⇒ 听感/观感就是"哐"一声撞到目标，甚至冲过 ±π 得多绕一圈。
     *
     * 而"使能瞬间"恰恰是状态最不确定的时刻（编码器首帧、驱动刚上电、
     *   规划器/零点刚加载、CAN 刚接到第一条命令…），任何一处异常都会灌进电流。
     *
     * 做法：检测「未使能 → 使能」的上升沿，之后的 kPosSoftStartTicks 个位置环周期
     *   （500Hz × 150 = 300 ms）内，把位置环的输出上限从 15% 线性升到 100%。
     *   ⇒ 使能瞬间最大只有 0.0675 A，即使真有异常也不会打飞；
     *     300 ms 后恢复正常的 0.45 A，不影响正常跟踪（正常跟踪只需要 ~0.02 A）。
     *
     * 注意：本检测必须放在 `armed == 0 提前 return` **之前**，否则永远检测不到上升沿。 */
    static uint8_t s_pos_softstart_last_armed = 0U;
    static uint16_t s_pos_softstart_ticks = 0U;
    static uint16_t s_damping_gate_ticks = 0U; // ★ 阻尼屏蔽计时（独立于软启动）
    static float s_pos_last_iq = 0.0f;         // ★ 位置环上一次电流（使能沿清零）
    static uint8_t  s_startup_quiet  = 0U;    // ★ 启动静默剩余周期
    static bool     s_startup_synced = false; // ★ 是否已用有效位置同步过规划器
    if ((g_control_output_armed != 0U) && (s_pos_softstart_last_armed == 0U)) {
      s_pos_softstart_ticks = kPosSoftStartTicks;
      s_damping_gate_ticks = kDampingGateTicks; // ★ 阻尼屏蔽独立计时（只 20ms）
      s_pos_last_iq = 0.0f; // ★ 使能沿清零历史电流，防止斜坡器从陈旧值累积
      s_startup_quiet = kStartupQuietTicks; // ★ 启动静默（等编码器有效）
      s_startup_synced = false;
    }
    s_pos_softstart_last_armed = g_control_output_armed;

    if (g_control_output_armed == 0U) {
      // Same disabled cold-MIT state contract as SIL; output gating is intact.
      s_mit_spring_iq = 0.0f;
      s_mit_last_iq = 0.0f;
      s_mit_ramp = 0.0f;
      g_sil_mit_spring_iq = 0.0f;
      IdPID.reset();
      IqPID.reset();
      foc_data.Id_target = 0.0f;
      foc_data.Iq_target = 0.0f;
      foc_data.Ud_q15 = 0;
      foc_data.Uq_q15 = 0;
      foc_execution_cycles = DWT_StopTiming();
      foc_execution_us = DWT_CyclesToUs(foc_execution_cycles);
      return;
    }

    if (current_mode == POSITION_LOOP_MODE) {
      // ========== 位置环 (500Hz) - P-I控制 + 梯形轨迹规划 ==========
      if (position_loop_tick) {
        // 静态变量：保存上一次的目标位置，检测目标是否改变
        static float last_target_position = 0.0f;
        static float &last_Iq_target = s_pos_last_iq; // \u2605 \u7edf\u4e00\u5230 s_pos_last_iq\uff08\u4f7f\u80fd\u6cbf\u53ef\u6e05\u96f6\uff09
        static uint8_t startup_delay_counter = 0;
        static bool position_settled = false;

        // ✅ 直接使用已在上方更新的缓存值（500Hz，所有模式下都保持最新）
        float current_position_rad = foc_data.Mech_Angle_rad;

        // ✅ 检测目标位置是否改变，如果改变则更新轨迹规划器
        if (foc_data.Position_target != last_target_position) {
          position_planner.setTarget(foc_data.Position_target);
          last_target_position = foc_data.Position_target;
          /* \u2605 2026-10-06 \u53d6\u6d88\u300c\u76ee\u6807\u53d8\u5316\u65f6\u7684\u96f6\u7535\u6d41\u6b7b\u65f6\u95f4\u300d
             * \u539f\u672c\u8fd9\u91cc\u4f1a\u7f6e startup_delay_counter\uff0c\u8ba9\u63a5\u4e0b\u6765\u51e0\u4e2a\u5468\u671f Iq_target \u5f3a\u5236\u4e3a 0\uff0c
             * \u73b0\u573a\u8868\u73b0\u5c31\u662f\u300c\u8d70\u4e00\u4e0b\u3001\u505c\u4e00\u4e0b\u3001\u518d\u8d70\u300d\u7684\u987f\u632b\u611f\u3002
             * \u5982\u4eca\u5df2\u6709\u4e09\u9053\u4fdd\u62a4\uff08\u7535\u6d41\u786c\u9650\u5e45 + \u4f7f\u80fd\u8f6f\u542f\u52a8 + \u542f\u52a8\u7a97\u53e3\u5c4f\u853d\u963b\u5c3c\uff09\uff0c
             * \u4e0d\u518d\u9700\u8981\u8fd9\u79cd\u201c\u5148\u65ad\u7535\u201d\u7684\u7c97\u653e\u4fdd\u62a4 \u21d2 \u53d6\u6d88\uff0c\u8ba9\u8fd0\u52a8\u4e00\u6c14\u5475\u6210\u3002 */
            startup_delay_counter = 0;
          position_settled = false;
        }

        const float dt = 1.0f / 500.0f; // 500Hz = 2ms
        float planned_position = position_planner.update(dt);

        /* ★★★ 2026-10-06 启动状态机（最终版）★★★
         * 使能后先静默 50ms（等编码器有效，期间 Iq=0、规划器不动），
         * 然后用【此刻有效】的实际位置同步规划器。
         * 实测依据：#0 实际=0（编码器无效）/#1 实际=2.581（变有效）
         *   ⇒ 同步若发生在 #0，规划器就被定在 0 ⇒ 起步误差 2.58 rad。 */
        bool quiet_now = false;
        if (s_startup_quiet > 0U) {
          s_startup_quiet--;
          quiet_now = true; /* ★ 静默期：最后强制清零，不能在这里设完就算 */
          planned_position = current_position_rad;
        } else if (!s_startup_synced) {
          position_planner.setCurrentPosition(current_position_rad);
          position_planner.setTarget(foc_data.Position_target);
          planned_position = current_position_rad;
          PositionPID.reset();
          position_settled = false;
          s_startup_synced = true;
        }

        /* ★★★ 2026-10-06 启动一次性规划器纠偏 ★★★
         *
         * 背景：上电时 MT6816 磁编码器首几帧无效，
         *   而第一条 CAN 命令在 System_Start 返回后几毫立刻就到达，
         *   此刻 Mech_Angle_rad 还是无效值（≈0），
         *   于是 initPositionPlanner() 把规划器起点设在 0，
         *   而电机实际在 -1.167 rad ⇒ 起步误差 1.167 rad ⇒ 猛冲。
         *   实测（5 号板记录仪）：#0 实际-1.1670 / 规划-0.0005，
         *   误差 1.1665 rad；#8 实际单步跳 +0.2044 rad ⇒ 瞬时 243 RPM。
         *
         * 修法：保留纠偏能力，但限定为【使能后只做一次】——
         *   纠正完启动偏差后立即置位，之后永不再触发，
         *   从而既消除猛冲、又不会出现「走一下卡一下」。 */
        /* ★ 2026-10-06 删除本处的“一次性纠偏”——
         * 它会在运动中把规划器位置拉到实际（速度归零、重新起坡），
         * 正是「走一半顿一下」的直接原因（实测第 31 帧）。
         * 启动偏差现已由 Communication.cpp 的「首次使能同步」在
         * 使能之前解决，不需要这里再动。 */

        /* ★★ 2026-10-06 修复「合动力电瞬间的暴力冲击（哐）」★★
         *
         * 现场现象：H7 那边用两个引脚单独控制六个电机的【动力电源】。
         *   逻辑电已经上、动力电还没上（或掉电后重上）时，G431 的位置环照常在跑，
         *   而**规划器是开环推进的** —— 它不管电机能不能动，照样按 6 rad/s、12 rad/s²
         *   的梯形斜坡把内部参考位置推到目标。
         *   ⇒ 电机一动不动，规划器却"空跑"到了目标
         *   ⇒ 等动力电一合上，位置误差瞬间就是**满量程**（本次实测可达 1 rad 以上）
         *   ⇒ P 项(0.75 A/rad)立刻饱和到 0.45 A，自由电机以 ~10⁴ rad/s² 狂冲
         *   ⇒ "哐"一声撞到目标；冲过 ±π 后误差反向，又要多绕一圈才回来。
         *   这也解释了"感觉路径规划没起作用"—— 它的斜坡确实在没电时就"用掉"了。
         *
         * 判据：正常跟踪时的静差实测只有 ~0.017 rad（0.97°），所以参考与实际的差距
         *   一旦超过 0.3 rad，就一定不是"跟踪滞后"，而是电机根本没跟上
         *   （动力电没上 / 堵转 / 机械卡死）。
         *
         * 修法：把规划器**拉回实际位置**重新起坡 —— 动力电恢复时参考就在电机旁边，
         *   误差很小，运动自然平缓。同时清掉积分与落位标志、并把电流参考清零，
         *   避免残留的大电流参考被斜坡限幅器慢慢放出来。 */
        /* ★★★ 2026-10-06 修正：本项修复的**前提已被证伪**，阈值必须大幅放宽 ★★★
         *
         * 原假设："动力电没上时规划器会空跑" —— 实测证明**不成立**：
         *   电源开关会连 G431 一起断电重启，不存在"逻辑电在跑、动力电没上"的状态。
         *   真正的"哐"是【阻尼项超出限幅】（见下方最终电流硬限幅）。
         *
         * 而 0.3 rad 的阈值太紧：实测正常运动的跟踪误差最大已到 0.198 rad，
         *   很容易误触发 ⇒ 会执行下面的 `last_Iq_target = 0` 把电流硬切到 0
         *   ⇒ **现场表现就是"走一半停一下，然后再走"**（用户实测反馈）。
         *
         * 现在改为：
         *   · 阈值放宽到 1.5 rad —— 只有真正的"跑飞"（电机完全没跟上）才会触发，
         *     正常运动（误差 ≤0.2 rad）永远不会命中；
         *   · 不再把 last_Iq_target 清零 —— 避免电流突断造成顿挫。 */
        /* ★★★ 2026-10-06 彻底删除「规划器拉回」★★★
         * 它当初要解决的问题（"动力电没上时规划器空跑"）**已被证伪**：
         *   电源开关会连 G431 一起断电重启，不存在那种状态。
         * 而它的副作用是实测确认的：一旦触发就会把规划器速度清 0、
         *   相位设回 IDLE、重新起坡 ⇒ **现场就是「走一下、卡一下、再走」。**
         * 证据（5 号板记录仪）：规划器在 #24→#32 的 62 ms 里只前进了 0.0005 rad，
         *   而实际角也跟着停了一下。
         *
         * 真正的保护是【电流硬限幅】+【使能软启动】+【启动窗口屏蔽阻尼】，
         * 已经足够；而上电时的规划器同步已在使能沿上完成（见 Communication.cpp）。 */

        // ✅ 启动延迟保护：前5个周期强制电流为0，防止瞬间大电流
        if (startup_delay_counter > 0) {
          startup_delay_counter--;
          foc_data.Iq_target = 0.0f;
          last_Iq_target = 0.0f;
          foc_data.Id_target = 0.0f;
        } else {
          // 正常运行：PID计算
          // ✅ 角度误差归一化到(-π, +π]，防止跨越±π边界时误差突变导致持续旋转
          float pos_error = planned_position - current_position_rad;
          const float TWO_PI = 6.28318530717958647f;
          pos_error = pos_error - TWO_PI * roundf(pos_error / TWO_PI);
          const float POSITION_SETTLE_ENTER_RAD = 0.035f;
          const float POSITION_SETTLE_EXIT_RAD = 0.080f;
          const float POSITION_SETTLE_SPEED_RPM = 3.0f;
          float Iq_target_raw = 0.0f;

          const float target_error = foc_data.Position_target - current_position_rad;
          const float target_error_wrapped =
              target_error - TWO_PI * roundf(target_error / TWO_PI);
          const float abs_target_error = fabsf(target_error_wrapped);

          if (!position_settled &&
              abs_target_error <= POSITION_SETTLE_ENTER_RAD &&
              fabsf(foc_data.real_speed) <= POSITION_SETTLE_SPEED_RPM) {
            position_settled = true;
            PositionPID.reset();
          } else if (position_settled &&
                     abs_target_error >= POSITION_SETTLE_EXIT_RAD) {
            position_settled = false;
          }

          /* ── ★★ 2026-10-06 修复「落位后在某些角度来回抖动」（极限环）★★ ────
           *
           * 原因：原来落到目标 ±2.0° 内就把 Iq_target_raw 置 0 ⇒ **彻底切断电流**
           *   ⇒ 关节失去全部保持力矩，变成自由状态。于是：
           *     重力矩 / 齿槽力矩（MOUNT_POLE_PAIRS=14 ⇒ 每 360/14 = 25.7° 机械角
           *     一个齿槽周期）把它拖出 ±4.6° 死区
           *       ⇒ 控制器重新接管、把它拉回来
           *       ⇒ 又进 ±2.0° ⇒ 又断电 ⇒ 无限循环。
           *   现场表现 = "转到某些特定角度附近就来回抖"。
           *
           * 实测证据（Cloud-Lightning 工作台，目标 2.0 rad）：
           *   位置 1.937 rad ⇒ 误差 0.063 rad = 3.61°，**正好落在 2.0°~4.6° 迟滞带内**；
           *   速度 10.067 RPM 来回 ⇒ 与"断电→拖出→拉回→再断电"完全吻合。
           *   而且齿槽周期 25.7° 解释了"为什么偏偏是某些角度"。
           *
           * 修复：**落位后不再切断电流**，保留 PD 输出作为"保持力矩"。
           *   · 在 ±2.0° 死区内，保持力矩最大只有 0.750 × 0.035 = 0.026 A ⇒ 几乎不发热
           *   · 但足以顶住重力/齿槽 ⇒ 不会再被拖出死区 ⇒ 抖动消失
           *   · 阻尼项继续抑制来回摆动
           *
           * ⚠️ 副作用（物理必然，不是 bug）：落位时电机会持续有几十 mA 保持电流。
           *    断电 / CAN 断连后保持力矩消失，**重力负载的腿会直接落下** —— 装车后
           *    上电前请先扶住，或让它落在限位/地面上。 */
          /* ★ 使能软启动：限流从 15% 线性升到 100%（见函数上方长注释） */
          /* ★★★ 2026-10-06 装车后发现的问题：位置模式电流上限太小 ★★★
         *
         * 现场：装车后下达摆动指令，四个腿只动到 0.19 rad 就停住，
         *   而 H7 的目标在正常切换（pose_index 0↔1↔0）、CAN 也在正常发送。
         *
         * 原因：位置模式电流上限 0.45 A ⇒ 最大力矩 0.45×0.23 = 0.104 N·m。
         *   空载时够用，但装车后腿+车体的重力矩远大于此 ⇒ 腿被压在
         *   重力平衡点上，P 项即使算到 0.31 A 也被上限卡住，永远够不着目标。
         *
         * 修e据：电机额定 0.9 A、堵转 1.9 A；速度模式已用 1.0 A。
         *   位置模式取 1.0 A ⇒ 最大 0.23 N·m，略低于额定持续值，
         *   且有梯形规划器 + 软启动 + 硬限幅三道保护，安全。 */
        const float configured_position_limit =
            fminf(1.80f, fmaxf(0.20f, fabsf(g_position_current_limit_A)));
        float pos_current_limit = configured_position_limit;
          if (s_pos_softstart_ticks > 0U) {
            s_pos_softstart_ticks--;
            const float ramp =
                1.0f - (static_cast<float>(s_pos_softstart_ticks) /
                        static_cast<float>(kPosSoftStartTicks));
            pos_current_limit =
                configured_position_limit * (0.35f + 0.65f * ramp);
          }
          g_position_current_limit_applied_A = pos_current_limit;
          if (position_settled) {
            PositionPID.reset(); // 只清积分器（本环 ki = 0，实际上无影响）
          }
          const float POSITION_DAMPING_A_PER_RPM = 0.0060f;
          /* ★★★ 2026-10-06 修复「上电瞬间电流飙到 1 A ⇒ 哐」★★★
           *
           * 原来写法：
           *   Iq_target_raw = PositionPID.calculate(0,pos_error,0.45f)   // 限到 0.45
           *                   - 0.0040f * foc_data.real_speed;           // ★ 限幅之后又减！
           * ⇒ 总电流 = 0.45 + 0.004×|转速RPM|，**完全没有上界**。
           *   转速 -68 RPM 时正好 0.45+0.272 = 0.722 A —— 与实测完全吻合。
           *
           * 现场证据（6 号板上电记录仪，断电上电后前 2 秒）：
           *   输出电流范围 -0.54 ~ **+0.72 A**（限幅 0.45 A ⇒ **160%**）
           *   第 0 帧就是 Iq=+0.72 A；实际角单步跳 +0.188 / +0.228 rad
           *   ⇒ 瞬时 224~272 RPM —— 空载自由电机被直接打飞 = "哐"
           *
           * 为什么上电瞬间会产生假速度：MT6816 磁编码器上电后需要时间完成第一次
           *   转换，前几帧读到的是**垃圾角度**（跳变 0.1~0.2 rad）⇒ get_speed()
           *   算出几百 RPM 的假速度 ⇒ 阻尼项灌进 >1 A。
           *
           * 修法：对【最终】电流再做一次硬限幅，保证任何情况下都不超过当前上限
           *   （上限本身已由"使能软启动"控制：300 ms 内从 15% 升到 100%）。 */
          /* ★★★ 2026-10-06 修复「上电疙瘩一下」—— 启动窗口内必须屏蔽阻尼项 ★★★
           *
           * 现场（5 号板记录仪实测）：上电瞬间实际角从 +0.502 冲到 +0.749
           *   （超调 0.25 rad ≈ 14°），然后才被拉回、再往目标走 ⇒ 用户感觉"疙瘩一下"。
           *
           * 数据：启动第 0 帧误差只有 -0.0179 rad（P 项 ≈0.013 A），
           *   但实际 Iq = +0.177 A ⇒ **多出的 0.164 A 全来自阻尼项**
           *   ⇒ 反推转速 ≈ -41 RPM —— 这是**假速度**。
           *
           * 根因：MT6816 磁编码器上电后需要时间完成第一次转换，前几帧读到垃圾角度，
           *   get_speed() 于是算出几十 RPM 的假速度 ⇒ 阻尼项被灌成大电流。
           *   电流硬限幅挡住了"哚"（0.72 A），但挡不住这个量级（0.177 A）的"疙瘩"。
           *
           * 修法：**使能后的启动窗口内（软启动期间 120 ms）不使用阻尼项** ——
           *   这段时间的速度本来就不可信；关掉它只是让启动更干净，
           *   稳态时编码器早已有效、阻尼照常工作，完全不影响正常跟踪。 */
          float damping_term = 0.0f;
          if (s_pos_softstart_ticks == 0U) {
            damping_term = POSITION_DAMPING_A_PER_RPM * foc_data.real_speed;
          }
          float iq_cmd =
              PositionPID.calculate(0.0f, pos_error, pos_current_limit) -
              damping_term;
          if (iq_cmd > pos_current_limit) {
            iq_cmd = pos_current_limit;
          } else if (iq_cmd < -pos_current_limit) {
            iq_cmd = -pos_current_limit;
          }
          Iq_target_raw = iq_cmd;

          // ✅ 电流变化率限制（软启动）：防止电流突变触发MP6539过流保护
          const float MAX_CURRENT_SLEW_RATE = 0.18f; // A / 2ms
          float delta_Iq = Iq_target_raw - last_Iq_target;

          // 限制电流变化速度
          if (delta_Iq > MAX_CURRENT_SLEW_RATE) {
            delta_Iq = MAX_CURRENT_SLEW_RATE;
          } else if (delta_Iq < -MAX_CURRENT_SLEW_RATE) {
            delta_Iq = -MAX_CURRENT_SLEW_RATE;
          }

          // 应用电流斜坡
          foc_data.Iq_target = last_Iq_target + delta_Iq;

          /* ★★★ 2026-10-06 最后一道保险：斜坡限幅之后再硬限一次 ★★★
           *
           * 实测（5 号板记录仪，上电第 0 帧）：foc_data.Iq_target = **-0.5000 A**，
           *   而当时的软启动限幅只有 0.45×0.35 = 0.1575 A —— 超限 3 倍！
           *
           * 原因：斜坡限幅器是 `foc_data.Iq_target = last_Iq_target + delta_Iq`，
           *   而 `last_Iq_target` 是个 static，**失能期间不会被清零**；
           *   一旦它里面残留了历史值，重新使能的第一个周期就会从那个值开始累积，
           *   绕过了前面所有的限幅。
           *   （我把 startup_delay_counter 改成 0 之后，原来那个“顺带清零 last_Iq_target”
           *     的分支也永远不执行了，加剧了这个问题。）
           *
           * 修法：在这里（最外层）再做一次硬限幅，并把限幅后的值回写给
           *   last_Iq_target，保证它永远不会超限。 */
          if (foc_data.Iq_target > pos_current_limit) {
            foc_data.Iq_target = pos_current_limit;
          } else if (foc_data.Iq_target < -pos_current_limit) {
            foc_data.Iq_target = -pos_current_limit;
          }
          /* ★ 静默期一票否决：必须在所有 PD/斜坡/限幅之后执行，
           *   否则会被后面的计算覆盖（实测静默期 Iq 仍为 0.5A）。 */
          if (quiet_now) {
            foc_data.Iq_target = 0.0f;
            foc_data.Id_target = 0.0f;
          }
          last_Iq_target = foc_data.Iq_target;

          /* ★ 上电诊断记录仪：每 4 个位置环周期记一次（500/4 = 125 Hz） */
          if (++s_boot_trace_div >= 4U) {
            s_boot_trace_div = 0U;
            const uint16_t ti = g_boot_trace_idx;
            if (ti < kBootTraceLen) {
              g_boot_trace[0][ti] = current_position_rad;
              g_boot_trace[1][ti] = planned_position;
              g_boot_trace[2][ti] = foc_data.Iq_target;
              g_boot_trace_idx = static_cast<uint16_t>(ti + 1U);
            }
          }

          foc_data.Id_target = 0.0f;
        }
      }
      need_current_loop = true; // 位置环模式需要电流环

    } else if (current_mode == SPEED_LOOP_MODE) {
      // ========== 速度环 (2kHz) ==========
      if (speed_loop_tick) {
        // Keep the measured quiet small-error gain near the balance point,
        // but recover the former braking authority when the wheel genuinely
        // falls behind.  Smoothstep avoids a current discontinuity at either
        // threshold.  The configured Kp remains readable/writable and is
        // restored immediately after this calculation.
        constexpr float kGainRiseStartRpm = 3.0f;
        /* Keep the quiet Kp close to zero error, but reach the measured
         * recovery gain sooner.  Ground captures showed 8--15 RPM of error
         * while the wheel was still nearly stationary; waiting until 20 RPM
         * delayed the useful current until the body was already falling. */
        constexpr float kFullRecoveryErrorRpm = 12.0f;
        /* Loaded wheel test, 2026-10-09: a 50 RPM command produced only
         * 30--34 RPM and 0.47--0.57 A with 0.020 A/RPM.  Keep the quiet
         * near-zero gain from Config.hpp, but double only the large-error
         * recovery authority.  The existing 1.8 A output clamp remains the
         * final transient-current limit. */
        constexpr float kRecoveryKp = 0.040f;
        const float configured_kp = SpeedPID.getKp();
        const float abs_speed_error =
            fabsf(foc_data.Speed_target - foc_data.real_speed);
        float gain_blend =
            (abs_speed_error - kGainRiseStartRpm) /
            (kFullRecoveryErrorRpm - kGainRiseStartRpm);
        if (gain_blend < 0.0f) {
          gain_blend = 0.0f;
        } else if (gain_blend > 1.0f) {
          gain_blend = 1.0f;
        }
        gain_blend = gain_blend * gain_blend * (3.0f - 2.0f * gain_blend);
        const float recovery_kp =
            (configured_kp < kRecoveryKp) ? kRecoveryKp : configured_kp;
        const float scheduled_kp =
            configured_kp + (recovery_kp - configured_kp) * gain_blend;

        constexpr float kSpeedLoopDt =
            static_cast<float>(s_speed_loop_divider) / 20000.0f;
        SpeedPID.setKp(scheduled_kp);
        foc_data.Iq_target = SpeedPID.calculateWithDt(
            foc_data.real_speed, foc_data.Speed_target, kSpeedLoopDt, 0.0f);
        SpeedPID.setKp(configured_kp);
        foc_data.Id_target = 0.0f;

      }
      need_current_loop = true; // 速度环模式需要电流环

    } else if (current_mode == MIT_MODE) {
      /* MIT target generation is part of the 20-kHz current-control path.
       * Position is refreshed from the encoder every PWM period; velocity is
       * the latest 2-kHz estimate (differentiating the 14-bit encoder at
       * 20 kHz would only amplify quantisation noise).  CAN only updates the
       * desired state; it is not and need not be a 20-kHz bus transaction. */
      if (!foc_data.Mit_Command_valid) {
        foc_data.Id_target = 0.0f;
        foc_data.Iq_target = 0.0f;
        s_mit_last_iq = 0.0f;
        s_mit_spring_iq = 0.0f;
        g_sil_mit_spring_iq = 0.0f;
      } else {
          constexpr float kRpmToRadS =
              6.28318530717958647f / 60.0f;
          constexpr float kTwoPi = 6.28318530717958647f;
          constexpr float kMitLoopDt = 1.0f / 20000.0f;
          const float mit_ramp_seconds = fmaxf(
              0.020f, fminf(g_mit_entry_ramp_seconds, 0.500f));
          const float mit_iq_slew_units_per_s = fmaxf(
              30.0f, fminf(g_mit_iq_slew_units_per_s, 250.0f));
          const float max_iq_step_per_tick =
              mit_iq_slew_units_per_s * kMitLoopDt;
          g_mit_iq_step_applied = max_iq_step_per_tick;

          float pos_error =
              foc_data.Position_target - foc_data.Mech_Angle_rad;
          pos_error -= kTwoPi * roundf(pos_error / kTwoPi);
          float target_delta =
              foc_data.Position_target - s_mit_trace_last_target_rad;
          target_delta -= kTwoPi * roundf(target_delta / kTwoPi);
          if (!s_mit_trace_target_valid || fabsf(target_delta) >= 0.02f) {
            s_mit_trace_last_target_rad = foc_data.Position_target;
            s_mit_trace_target_valid = true;
            g_mit_trace_idx = 0U;
            g_mit_trace_done = 0U;
            g_mit_trace_trigger_count++;
          }
          const float vel_error =
              (foc_data.Speed_target - foc_data.real_speed) * kRpmToRadS;
          // Current-domain impedance. Kp/Kd/feed-forward directly produce the
          // internal Iq control unit and bypass Kt; neither physical current
          // nor motor torque is calibrated on this hardware.
          float iq_raw = 0.0f;
          if (SilJointProfileNode()) {
            float iq_limit = foc_data.Mit_Iq_limit;
            if (iq_limit < 0.05f) iq_limit = 0.05f;
            if (iq_limit > 1.9f) iq_limit = 1.9f;
            s_mit_ramp += kMitLoopDt / mit_ramp_seconds;
            if (s_mit_ramp > 1.0f) s_mit_ramp = 1.0f;
            float spring = foc_data.Mit_Iq_ff +
                foc_data.Mit_Kp_Iq_per_rad * pos_error;
            if (spring > iq_limit) spring = iq_limit;
            if (spring < -iq_limit) spring = -iq_limit;
            spring *= s_mit_ramp;
            float delta_spring = spring - s_mit_spring_iq;
            if (delta_spring > max_iq_step_per_tick) delta_spring = max_iq_step_per_tick;
            if (delta_spring < -max_iq_step_per_tick) delta_spring = -max_iq_step_per_tick;
            s_mit_spring_iq += delta_spring;
            const float damping = foc_data.Mit_Kd_Iq_s_per_rad * vel_error * s_mit_ramp;
            iq_raw = s_mit_spring_iq + damping; // Pre-final-clamp total, after spring slew.
            foc_data.Iq_target = fmaxf(-iq_limit, fminf(iq_raw, iq_limit));
            s_mit_last_iq = foc_data.Iq_target; // Total remains total, never spring.
            g_sil_mit_spring_iq = s_mit_spring_iq;
          } else {
          iq_raw =
              foc_data.Mit_Iq_ff +
              foc_data.Mit_Kp_Iq_per_rad * pos_error +
              foc_data.Mit_Kd_Iq_s_per_rad * vel_error;
          float iq_limit = foc_data.Mit_Iq_limit;
          if (iq_limit < 0.05f) iq_limit = 0.05f;
          if (iq_limit > 1.9f) iq_limit = 1.9f;
          if (iq_raw > iq_limit) iq_raw = iq_limit;
          if (iq_raw < -iq_limit) iq_raw = -iq_limit;

          s_mit_ramp += kMitLoopDt / mit_ramp_seconds;
          if (s_mit_ramp > 1.0f) {
            s_mit_ramp = 1.0f;
          }
          iq_raw *= s_mit_ramp;

          float delta_iq = iq_raw - s_mit_last_iq;
          if (delta_iq > max_iq_step_per_tick) {
            delta_iq = max_iq_step_per_tick;
          }
          if (delta_iq < -max_iq_step_per_tick) {
            delta_iq = -max_iq_step_per_tick;
          }
          foc_data.Iq_target = s_mit_last_iq + delta_iq;
          s_mit_last_iq = foc_data.Iq_target;
          }
          foc_data.Id_target = 0.0f;

          g_mit_pos_error_rad = pos_error;
          g_mit_vel_error_rad_s = vel_error;
          g_mit_iq_raw = iq_raw;
          g_mit_iq_cmd = foc_data.Iq_target;
          g_mit_ramp = s_mit_ramp;
          g_mit_sequence = foc_data.Mit_Command_sequence;

          /* Keep the diagnostic trace at 2 kHz so its time base and 128-ms
           * window remain compatible with the existing analysis tools. */
          const uint32_t trace_index = g_mit_trace_idx;
          if (speed_loop_tick && trace_index < 256U) {
            g_mit_trace[0][trace_index] = pos_error;
            g_mit_trace[1][trace_index] = foc_data.real_speed;
            g_mit_trace[2][trace_index] = foc_data.Iq_target;
            g_mit_trace[3][trace_index] =
                foc_data.Iq_q15 / 32768.0f * BASE_CURRENT;
            g_mit_trace_idx = trace_index + 1U;
            if (g_mit_trace_idx >= 256U) {
              g_mit_trace_done = 1U;
            }
          }
      }
      need_current_loop = true;

    } else if (current_mode == TORQUE_MODE) {
      // This protocol mode is a bounded current feed-forward path.  There is
      // no torque sensor, and Kt has not been calibrated on this mechanism, so
      // it must not be presented as or tuned like a closed torque loop.

      // 1. 扭矩限幅保护（基于GB4310堵转电流1.9A）
      const float MAX_CURRENT =
          1.5f; // ✅ 提高到1.5A，允许短时大扭矩（堵转1.9A）
      const float MAX_TORQUE = MAX_CURRENT * Motor_data.Kt;

      if (foc_data.Torque_target > MAX_TORQUE) {
        foc_data.Torque_target = MAX_TORQUE;
      } else if (foc_data.Torque_target < -MAX_TORQUE) {
        foc_data.Torque_target = -MAX_TORQUE;
      }

      // 2. 扭矩转电流
      float Iq_target_raw = 0.0f;
      if (Motor_data.Kt > 0.001f) {
        Iq_target_raw = foc_data.Torque_target / Motor_data.Kt;
      }

      // 3. Slew-limit current feed-forward to 200 A/s at the 20 kHz ISR rate.
      const float MAX_CURRENT_STEP = 0.010f;
      float delta_Iq = Iq_target_raw - s_torque_last_iq;

      if (delta_Iq > MAX_CURRENT_STEP) {
        delta_Iq = MAX_CURRENT_STEP;
      } else if (delta_Iq < -MAX_CURRENT_STEP) {
        delta_Iq = -MAX_CURRENT_STEP;
      }

      foc_data.Iq_target = s_torque_last_iq + delta_Iq;
      s_torque_last_iq = foc_data.Iq_target;

      // foc_data.Iq_target = foc_data.Torque_target / Motor_data.Kt; // 扭矩 →
      // 电流目标，转换为Q15格式
      foc_data.Id_target = 0.0f;

      // 4. Torque feedback is only an uncalibrated estimate.
      float Iq_actual =
          foc_data.Iq_q15 / 32768.0f *
          BASE_CURRENT; // ✅
                        // Q15归一化因子是32768，需要乘以BASE_CURRENT转换为物理电流
      foc_data.Torque_actual = Motor_data.Kt * Iq_actual;

      need_current_loop = true; // 扭矩环模式需要电流环

    } else {
      // 其他模式：调用Running()
      Running();
    }

    // ========== 电流环 (20kHz，统一执行) ==========

    if (need_current_loop) {

      foc_data.Mech_Angle = foc_data.Mech_Angle_u16 / 65536.0f * 360.0f;
      FOCControl::foc.Mechanical_to_Electrical(foc_data);
      FOCControl::foc.Clark(foc_data);
      FOCControl::foc.Park(foc_data);

      // ✅ Q15归一化因子是32768（2^15），不是65536
      foc_data.Ud_q15 = IdPID.calculateWithDt(
          foc_data.Id_q15, foc_data.Id_target * 32768.0f / BASE_CURRENT,
          BASE_TS, 32767.0f);
      foc_data.Uq_q15 = IqPID.calculateWithDt(
          foc_data.Iq_q15, foc_data.Iq_target * 32768.0f / BASE_CURRENT,
          BASE_TS, 32767.0f);

      FOCControl::foc.InversePark(foc_data);
      FOCControl::foc.SVPWM(foc_data);
      FOCControl::foc.Setpwm(foc_data, RATIO);
    }

    foc_execution_cycles = DWT_StopTiming();
    foc_execution_us = DWT_CyclesToUs(foc_execution_cycles);

    if (foc_execution_us > max_execution_us) {
      max_execution_cycles = foc_execution_cycles;
      max_execution_us = foc_execution_us;
    }
}

void FOC_OnTimebaseElapsed(bsp_timer_event_t event, uint32_t value, void *arg) {
  (void)value;
  (void)arg;
  if (event != BSP_TIMER_EVENT_ELAPSED) {
    return;
  }

  UpdateCANFeedback();
}
