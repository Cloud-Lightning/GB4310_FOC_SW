#include "Communication.hpp"
#ifdef GB4310_MUSIC_TEST
#include "music_command.hpp"
#endif
#include "BuildInfo.hpp"
#include "Can.hpp"
#include "CDCProtocol.hpp"
#include "Config.hpp"
#include "FOCController.hpp" // ✅ 需要访问Motor_data
#include "Time.hpp"
#include "bsp_usb.h"
#include "fdcan.h" // ✅ 需要 hfdcan1 / FDCAN1（修复 Bus-Off 永久假死，见 initCanBus）
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <stdint.h>

// 将热路径函数放在CCM SRAM（零等待状态，G431 "Routine booster"）
#define CCMRAM_FUNC __attribute__((section(".ccmram"), noinline))

namespace Communication {

MT6816Sensor::MT6816Sensor(SPI_HandleTypeDef &hspi1, GPIO_TypeDef *cs_port,
                           uint16_t cs_pin)
    : m_spi(hspi1), m_cs_port(cs_port), m_cs_pin(cs_pin) {}

CCMRAM_FUNC uint16_t MT6816Sensor::get_raw_value() {
  uint16_t rx[2] = {0};
  if (!(m_spi.Instance->CR1 & SPI_CR1_SPE)) {
    m_spi.Instance->CR1 |= SPI_CR1_SPE;
  }
  // 拉低 CS
  m_cs_port->BSRR = (uint32_t)m_cs_pin << 16; // 复位位 (拉低)
  // 等待发送缓冲区空
  uint32_t timeout = 200; // 超时计数器
  // 发送第一个命令 (0x83) - 读取高位
  m_spi.Instance->DR = 0x8300;
  while (!(m_spi.Instance->SR & SPI_SR_RXNE) && timeout--) {
    if (timeout == 0) {
      m_cs_port->BSRR = m_cs_pin;
      return 0;
    }
  }
  rx[0] = m_spi.Instance->DR;
  m_cs_port->BSRR = m_cs_pin;
  // 拉低 CS 进行第二次读取
  m_cs_port->BSRR = (uint32_t)m_cs_pin << 16;
  // 发送第二个命令 (0x84) - 读取低位
  m_spi.Instance->DR = 0x8400;
  // 等待接收数据就绪
  timeout = 200;
  while (!(m_spi.Instance->SR & SPI_SR_RXNE) && timeout--) {
    if (timeout == 0) {
      m_cs_port->BSRR = m_cs_pin;
      return 0;
    }
  }
  rx[1] = m_spi.Instance->DR;
  // 拉高 CS
  m_cs_port->BSRR = m_cs_pin;
  // 处理数据
  m_angle_data.raw_data = ((rx[0] & 0x00FF) << 8) | (rx[1] & 0x00FF);
  m_angle_data.raw_value = m_angle_data.raw_data >> 2;
  return m_angle_data.raw_value;
}

CCMRAM_FUNC void MT6816Sensor::get_angle() {
  m_angle_data.current_angle = (m_angle_data.raw_value * COUNTS_TO_DEG);
}

bool MT6816Sensor::ValidateData() const {
  uint8_t h_count = 0;
  for (uint8_t j = 0; j < 16; j++)
    if (m_angle_data.raw_data & (0x0001 << j))
      h_count++;
  return (h_count & 0x01) == 0;
}

float MT6816Sensor::get_speed(float dt) {           // 返回RPM
  const float current_angle = get_current_angle();  // 0-360度
  if (!m_speed_initialized || dt <= 0.0f) {
    m_last_angle_speed = current_angle;
    m_speed_filtered_prev = 0.0f;
    m_speed_delta_sum = 0.0f;
    m_speed_delta_index = 0U;
    m_speed_delta_count = 0U;
    for (uint8_t i = 0U; i < SPEED_AVG_SAMPLES; ++i) {
      m_speed_delta_history[i] = 0.0f;
    }
    m_speed_initialized = true;
    return 0.0f;
  }

  float delta = current_angle - m_last_angle_speed;
  if (delta > 180.0f)
    delta -= 360.0f;
  else if (delta < -180.0f)
    delta += 360.0f;

  m_last_angle_speed = current_angle;
  m_speed_delta_sum -= m_speed_delta_history[m_speed_delta_index];
  m_speed_delta_history[m_speed_delta_index] = delta;
  m_speed_delta_sum += delta;
  // Isolated SIL profile: joint two-increment/1-ms window, same 2-kHz cache.
  // Keep the original four-slot layout; wheels retain the archived estimator.
  const uint8_t node_id = MotorComm::GetLocalMotorId();
  const bool sil_joint = node_id >= 1U && node_id <= 4U;
  const float window_sum = sil_joint
      ? delta + m_speed_delta_history[(m_speed_delta_index + 3U) % SPEED_AVG_SAMPLES]
      : m_speed_delta_sum;
  m_speed_delta_index =
      static_cast<uint8_t>((m_speed_delta_index + 1U) % SPEED_AVG_SAMPLES);
  if (m_speed_delta_count < SPEED_AVG_SAMPLES) {
    ++m_speed_delta_count;
  }

  // Four samples keep the wheel-speed loop responsive, but one MT6816 count
  // over this 2 ms window is still about 1.83 RPM.  With a fixed alpha=0.5,
  // standstill count jitter was measured as 0.63 RPM RMS and made the speed PI
  // produce an audible 87-108 Hz current buzz.  Use a lower bandwidth only at
  // low speed, then smoothly recover the original bandwidth as the wheel
  // starts moving.  The low-speed pole is about 16 Hz at the 2 kHz update rate;
  // the high-speed path is unchanged.
  const uint8_t window_count = sil_joint && m_speed_delta_count > 2U
      ? 2U : m_speed_delta_count;
  const float window_dt = dt * static_cast<float>(window_count);
  const float speed_rpm = window_sum / window_dt / 6.0f;
  // Matched to the offline 56-90-56 mm filter candidate.
  // Only joint nodes 1..4 change; wheel nodes keep the original pole.
  const float kSlowAlpha = (node_id >= 1U && node_id <= 4U) ? 0.15f : 0.05f;
  // Wheel-only noise candidate: keep the joint estimator unchanged.
  // Slower moving-wheel pole has been checked offline; acoustic effect awaits
  // a physical A/B test. Do not infer calibrated torque from internal Iq.
  const float kFastAlpha = (node_id == 5U || node_id == 6U) ? 0.25f : 0.50f;
  constexpr float kBlendStartRpm = 3.0f;
  constexpr float kBlendEndRpm = 12.0f;
  float activity_rpm = fabsf(speed_rpm);
  if (fabsf(m_speed_filtered_prev) > activity_rpm) {
    activity_rpm = fabsf(m_speed_filtered_prev);
  }
  float blend = (activity_rpm - kBlendStartRpm) /
                (kBlendEndRpm - kBlendStartRpm);
  if (blend < 0.0f) {
    blend = 0.0f;
  } else if (blend > 1.0f) {
    blend = 1.0f;
  }
  // The fixed SIL override bypassed the joint low-speed filter above. One
  // encoder count then produced a 2.747 RPM pulse in the MIT damping input.
  // Keep the same estimator window and high-speed pole; use the declared
  // low-speed blend. The native predictor/bank must match before deployment.
  const float alpha = kSlowAlpha + (kFastAlpha - kSlowAlpha) * blend;
  m_speed_filtered_prev += alpha * (speed_rpm - m_speed_filtered_prev);

  return m_speed_filtered_prev;
}

// 确保 CalculateSpeed 函数已包含0/360边界处理
float MT6816Sensor::CalculateSpeed(float current_angle, float dt) {
  float delta = current_angle - m_last_angle_speed; // ✅ 使用独立的变量

  // 边界跳变修正
  if (delta > 180.0f)
    delta -= 360.0f;
  else if (delta < -180.0f)
    delta += 360.0f;

  // 计算转速 (RPM): 角度差(度) / 时间(秒) * (60秒/分) / (360度/圈)
  // 简化公式: delta / dt * (1/6.0)
  float speed_rpm = delta / dt / 6.0f;

  // (可选) 添加低通滤波
  // 例如:
  float fc = 200.0f;
  float alpha = 1.0f - expf(-2.0f * M_PI * fc * dt);
  m_speed_filtered_prev += alpha * (speed_rpm - m_speed_filtered_prev);

  return m_speed_filtered_prev;
}

float MT6816Sensor::get_angle_continuous_rad() {
  float current_angle = get_current_angle();             // 原始 0~360°
  float delta = current_angle - m_last_angle_continuous; // ✅ 使用独立的变量

  if (delta > 180.0f)
    delta -= 360.0f;
  else if (delta < -180.0f)
    delta += 360.0f;

  m_continuous_angle += delta;
  m_last_angle_continuous = current_angle; // ✅ 更新连续角度专用的last_angle

  return m_continuous_angle * M_PI / 180.0f; // 转为弧度
}

void MT6816Sensor::reset_continuous_angle() {
  m_last_angle_continuous = get_current_angle(); // ✅ 使用独立的变量
  m_continuous_angle = 0.0f;
}

// ✅ 新增：设置连续角度的初始偏移（用于零点校准）
void MT6816Sensor::set_continuous_angle_offset(float offset_deg) {
  m_last_angle_continuous = get_current_angle(); // ✅ 使用独立的变量
  m_continuous_angle = offset_deg;               // 设置初始偏移角度（度）
}

// ✅ 绝对值编码器专用：直接返回相对零点的角度（弧度），无累积误差
// 结果范围：(-π, π]，正方向对应MT6816正转方向
float MT6816Sensor::get_angle_absolute_rad(float zero_deg) const {
  float angle = get_current_angle() - zero_deg;
  // 归一化到 (-180, 180]
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle * M_PI / 180.0f;
}

} // namespace Communication

// ✅ 已移除 g_rx_buffer[64]：
//    1) 原写法 __attribute__((section(".data"))) 把它钉在 .data 段，而 .data 在
//       FLASH 里有 LMA 副本 —— 白白多占 64 B FLASH（改成 .bss 才能省掉，但
//       .bss/.data 都是 RAM，所谓"放 RAM 加速"并不成立）；
//    2) dispatchReceivedFrame() 里先 memcpy 进它、再 memcpy 进结构体，多一次
//       64 B 拷贝，属于纯冗余；
//    现改为直接把 bsp_fdcan_frame_t::data 传给处理函数。

uint32_t grcv_count = 0;       // 接收计数
uint32_t grcv_error_count = 0; // 接收错误计数

namespace MotorComm {
constexpr uint8_t MAX_MOTORS = 12; // 主站模式：最多监听 12 个节点（从机构建下整段被 --gc-sections 回收）
// ✅ G431 是单轴从机节点：只需登记"自己的" RX ID 一条，故从站表长固定为 1。
//    原与主站共用 MAX_MOTORS=12，白占 11×64=704 B SRAM（22 KB 中的 3%）。
//    若将来一个 MCU 要响应多个 RX ID，把这里调大即可。
constexpr uint8_t MAX_SLAVE_ENTRIES = 1U;
constexpr uint16_t MOTOR_RX_ID_BASE = 0x200;
constexpr uint16_t MOTOR_TX_ID_BASE = 0x100;

// ✅ 使用Config中的电机ID（每个电机需要配置不同的ID）
uint16_t CURRENT_MOTOR_RX_ID = SystemConfig::MOTOR_CAN_RX_ID; // 接收命令的ID
uint16_t CURRENT_MOTOR_TX_ID = SystemConfig::MOTOR_CAN_TX_ID; // 发送反馈的ID

// ✅ 调试用全局变量
volatile uint32_t g_rx_count = 0;       // 接收计数
volatile uint32_t g_rx_error_count = 0; // 接收错误计数

#if !defined(DEVICE_ROLE_MASTER) && !defined(DEVICE_ROLE_SLAVE)
#define DEVICE_ROLE_SLAVE
#endif

namespace Master {
void handleReceivedFeedback(const uint8_t *buffer);
}

namespace Slave {
  void handleReceivedCommandFloat(const uint8_t *buffer);
  void noteProtocolBadFrame(uint16_t frame_id);
void noteAnyRxFrame(const bsp_fdcan_frame_t &frame);
  void noteCommandFrame(uint16_t frame_id);
}

namespace {
constexpr uint8_t CAN_FRAME_BYTES = 64U;
constexpr uint8_t RX_DRAIN_LIMIT = 32U;

constexpr Can can_bus(CanId::Main);

/* ============================================================================
 *  ★★ 2026-10-06 修复「Bus-Off 后节点永久假死」—— 这是 6 号板"死掉"的真正原因
 * ============================================================================
 *  症状：某块板突然和 H7 完全不通（H7 侧 rx_count 恒为 0、age=0xFFFFFFFF），
 *        但 MCU 活着、固件在跑、节点 ID 正确、重烧后能好一阵子又死。
 *
 *  故障链：
 *    总线上出现错误风暴（反复插拔 / 接错线 / 换接口）
 *      → TEC 累加到 256 → M_CAN 硬件进入 Bus-Off
 *      → 硬件**自动置 CCCR.INIT = 1**，CAN 核完全退出总线（不发、不收、不 ACK）
 *      → 固件想自恢复：periodicMaintenance() 检测 bus_off 后调 initCanBus()
 *      → 但 initCanBus() 走的是 bsp 预编译库里的 ensure_initialized()：
 *            if (!map.initialized) { ...; HAL_FDCAN_Start(...); map.initialized = true; }
 *        Bus-Off 时 map.initialized **早就是 true** ⇒ 直接 return BSP_OK，
 *        **HAL_FDCAN_Start() 根本不会被调用** ⇒ INIT 永远清不掉
 *      → 节点永久假死。只有重烧/断电（= 硬件复位，map.initialized 归 false）才能恢复。
 *
 *  实测证据（6 号板，连续 3 次间隔 5 秒采样，寄存器完全冻结无一变化）：
 *    CCCR       = 0x00000301  → **INIT = 1（压根没在参与总线！）**
 *    TXBRP      = 0x00000000  → 连发送请求都没有，它没在尝试发
 *    TXBTO      = 0            → 自然为 0（不是"发失败"，是"没发"）
 *    ECR        = 0x001F00F8  → TEC=248 / REC=31（Bus-Off 那一刻留下的）
 *    TXFQS      = 全满（冻住）
 *    g_rx_count = 26 → 26 → 26 → 也不收了
 *  ⇒ 所以「一帧都收不到」**不能**推断收发器坏了 —— 是 CAN 核根本没启动。
 *    （重烧后它曾正常工作约 10 秒、成功发出 1031 帧反馈，证明收发器是好的。）
 *
 *  修复：init() 之后强制检查 INIT 位；若被置起，按 M_CAN 规范做一次干净的
 *        「进配置模式 → 取消挂起发送 → 退出配置 → 清 INIT」，
 *        让 CAN 核重新参与总线（之后等 129×11 个连续隐性位即可重新上线）。
 *
 *  ⚠️ 这个缺陷**所有 6 块板都有**：只要触发过一次 Bus-Off 就会永久假死。
 *     修好后建议 6 块板统一重刷。
 * ==========================================================================*/
bool initCanBus() {
  const bool ok = (can_bus.init(false) == Status::Ok);

  if ((hfdcan1.Instance != nullptr) &&
      ((hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT) != 0U)) {
    /* ① 保持 INIT 并置 CCE，进入配置模式（改配置寄存器/取消发送的前提） */
    hfdcan1.Instance->CCCR |= (FDCAN_CCCR_INIT | FDCAN_CCCR_CCE);
    /* ② 取消所有挂起的发送请求（3 个 TX 缓冲，写 1 取消） */
    hfdcan1.Instance->TXBCR = 0x7U;
    /* ③ 退出配置模式 */
    hfdcan1.Instance->CCCR &= ~FDCAN_CCCR_CCE;
    /* ④ 清 INIT ⇒ CAN 核退出 Bus-Off/初始化态，重新参与总线 */
    hfdcan1.Instance->CCCR &= ~FDCAN_CCCR_INIT;
  }
  return ok;
}

bool writeCanPayload(uint16_t id, const void *payload, size_t payload_size) {
  if ((payload == nullptr) || (payload_size > CAN_FRAME_BYTES)) {
    return false;
  }

  bsp_fdcan_frame_t frame{};
  frame.id = id;
  frame.dlc = CAN_FRAME_BYTES;
  frame.extended_id = false;
  frame.remote_frame = false;
  frame.fd_frame = true;
  frame.bitrate_switch = true;
  frame.error_state_indicator = false;
  memset(frame.data, 0, sizeof(frame.data));
  memcpy(frame.data, payload, payload_size);

  return can_bus.writeRaw(frame) == Status::Ok;
}

bool protocolFrameOk(const bsp_fdcan_frame_t &frame) {
  return (frame.dlc == CAN_FRAME_BYTES) && !frame.extended_id &&
         !frame.remote_frame && frame.fd_frame && frame.bitrate_switch;
}

void noteRxOk() {
  g_rx_count++;
  grcv_count = g_rx_count;
}

void noteRxError() {
  g_rx_error_count++;
  grcv_error_count = g_rx_error_count;
}

void dispatchReceivedFrame(const bsp_fdcan_frame_t &frame) {
  Slave::noteAnyRxFrame(frame);
  if (!protocolFrameOk(frame)) {
    Slave::noteProtocolBadFrame(frame.id);
    return;
  }

  // ✅ 直接转发帧内缓冲区，省掉 g_rx_buffer 中转拷贝
#ifdef DEVICE_ROLE_MASTER
  Master::handleReceivedFeedback(frame.data);
#elif defined(DEVICE_ROLE_SLAVE)
  if (frame.id == CURRENT_MOTOR_RX_ID) {
    Slave::noteCommandFrame(frame.id);
    Slave::handleReceivedCommandFloat(frame.data);
  }
#endif
}

void pollReceivedFrames() {
  for (uint8_t i = 0; i < RX_DRAIN_LIMIT; ++i) {
    bsp_fdcan_frame_t frame{};
    const Status status = can_bus.readRaw(frame);
    if (status == Status::Timeout) {
      break;
    }
    if (status != Status::Ok) {
      noteRxError();
      break;
    }

    noteRxOk();
    dispatchReceivedFrame(frame);
  }
}
} // namespace

extern "C" void MotorComm_SlavePeriodicMaintenance(void) {
  MotorComm::Slave::periodicMaintenance();
}

// ========== 主机实现 ==========
namespace Master {
static std::array<MotorRxData, MAX_MOTORS> motor_feedbacks;
static std::array<bool, MAX_MOTORS> new_feedback_flags;
static std::array<uint16_t, MAX_MOTORS> registered_ids;
static uint8_t registered_count = 0;
void init() {
  memset(motor_feedbacks.data(), 0, sizeof(motor_feedbacks));
  memset(new_feedback_flags.data(), 0, sizeof(new_feedback_flags));
  memset(registered_ids.data(), 0, sizeof(registered_ids));
  (void)initCanBus();
}
bool sendMotorCommand(uint16_t motor_id, float torque, float velocity,
                      float position, uint8_t enable, uint8_t mode) {
  MotorTxData tx_data{};
  tx_data.id = motor_id;
  tx_data.torque_current = floatToProtocol(torque);
  tx_data.velocity = floatToProtocol(velocity, 10.0f);
  tx_data.position = floatToProtocol(position);
  // ⚠️ P2-9：原实现末尾还有一个 `| 0x07`。该字节 = bit7-5 mode | bit4 enable |
  //    bit3-0 kp/kd，而本文件 :617-618 与 :683-684 两处 decode 均只取 >>5 / >>4，
  //    bit3-0 无任何消费者（H7 侧 MotorComm.cpp:309-310 同样只取 >>5 / >>4）。
  //    该 7 为历史遗留死数据，清零以保持与 H7 发送侧一致、且不改变已有行为。
  tx_data.mode_enable_kp_kd = ((mode & 0x07) << 5) | ((enable & 0x01) << 4);
  tx_data.reserved = 0;
  memset(tx_data.extended_data, 0, sizeof(tx_data.extended_data));
  return writeCanPayload(motor_id, &tx_data, sizeof(tx_data));
}
bool getMotorFeedback(uint16_t motor_id, MotorRxData &rx_data) {
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == motor_id && new_feedback_flags[i]) {
      rx_data = motor_feedbacks[i];
      new_feedback_flags[i] = false;
      return true;
    }
  }
  return false;
}
bool getMotorFeedbackFloat(uint16_t motor_id, MotorDataFloat &rx_data) {
  MotorRxData raw_data;
  if (getMotorFeedback(motor_id, raw_data)) {
    rx_data.id = raw_data.id;
    rx_data.position = protocolToFloat(raw_data.position);
    rx_data.velocity = protocolToFloat(raw_data.velocity, 10.0f);
    rx_data.torque_current = protocolToFloat(raw_data.torque_current);
    rx_data.error = raw_data.error;
    rx_data.temperature = raw_data.temperature;
    rx_data.mode_status = (raw_data.mode_status_enable_status >> 5) & 0x07;
    rx_data.enable_status = (raw_data.mode_status_enable_status >> 4) & 0x01;
    return true;
  }
  return false;
}
bool hasNewFeedback(uint16_t motor_id) {
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == motor_id)
      return new_feedback_flags[i];
  }
  return false;
}
void registerReceivedID(uint16_t motor_id) {
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == motor_id)
      return;
  }
  if (registered_count < MAX_MOTORS) {
    registered_ids[registered_count++] = motor_id;
  }
}
// 内部函数：处理接收到的反馈
void handleReceivedFeedback(const uint8_t *buffer) {
  MotorRxData feedback;
  memcpy(&feedback, buffer, sizeof(feedback));

  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == feedback.id) {
      motor_feedbacks[i] = feedback;
      new_feedback_flags[i] = true;
      break;
    }
  }
}
} // namespace Master
// ========== 从机实现 ==========
namespace Slave {
// ✅ 从站表按 MAX_SLAVE_ENTRIES 声明（G431 单轴只需 1 条）；
//    原来误用 MAX_MOTORS=12，多占 11×64 = 704 B SRAM
static std::array<MotorTxData, MAX_SLAVE_ENTRIES> motor_commands;
static std::array<bool, MAX_SLAVE_ENTRIES> new_command_flags;
static std::array<uint16_t, MAX_SLAVE_ENTRIES> registered_ids;
static uint8_t registered_count = 0;
void init() {
  memset(motor_commands.data(), 0, sizeof(motor_commands));
  memset(new_command_flags.data(), 0, sizeof(new_command_flags));
  memset(registered_ids.data(), 0, sizeof(registered_ids));
  (void)initCanBus();
}

// ✅ 新增：周期性维护函数，在主循环中调用
void periodicMaintenance() {
  static uint32_t counter = 0;
  pollReceivedFrames();
  counter++;

  // 每20000次调用（约1秒，假设20kHz定时器）检查一次总线状态并尝试恢复
  if (counter >= 20000) {
    counter = 0;
    bsp_fdcan_protocol_status_t status{};
    const bool bus_off =
        (can_bus.protocolStatus(status) == Status::Ok) && status.bus_off;
    /* ✅ 2026-10-06 补充：Bus-Off 后 M_CAN 硬件会置 CCCR.INIT=1 并退出总线。
     *    此时 PSR.BO 有可能已经不是 1，"只查 bus_off"会导致**恢复逻辑压根不触发**。
     *    所以这里同时直接检查 INIT 位 —— 只要 CAN 核没在参与总线就尝试恢复。*/
    const bool stuck_in_init = (hfdcan1.Instance != nullptr) &&
                               ((hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT) != 0U);
    if (bus_off || stuck_in_init) {
      (void)initCanBus();
    }
  }
}

// ✅ 调试计数器
volatile uint32_t g_send_attempt_count = 0;
volatile uint32_t g_send_success_count = 0;
volatile uint32_t g_send_fail_count = 0;
volatile uint32_t g_command_match_count = 0;
volatile uint32_t g_command_frame_count = 0;
volatile uint32_t g_bad_frame_count = 0;
volatile uint16_t g_last_rx_frame_id = 0;
volatile uint16_t g_last_bad_frame_id = 0;
volatile uint16_t g_recent_rx_frame_ids[4] = {0};
volatile uint8_t g_recent_rx_frame_index = 0;
volatile uint8_t g_last_rx_frame_dlc = 0;
volatile uint8_t g_last_rx_frame_flags = 0;

// ✅ FDCAN断线检测：记录最后一次收到命令的时间戳
volatile uint32_t g_last_rx_timestamp = 0;
constexpr uint32_t CAN_TIMEOUT_MS = 200; // 200ms无数据视为断线

bool isCANConnected() {
  return (Time::millis() - g_last_rx_timestamp) < CAN_TIMEOUT_MS;
}

void setNodeId(uint8_t node_id) {
  if (node_id < NODE_ID_MIN || node_id > NODE_ID_MAX) {
    node_id = NODE_ID_MIN;
  }

  CURRENT_MOTOR_RX_ID = MOTOR_RX_ID_BASE + node_id;
  CURRENT_MOTOR_TX_ID = MOTOR_TX_ID_BASE + node_id;
}

uint8_t getNodeId() {
  if (CURRENT_MOTOR_TX_ID <= MOTOR_TX_ID_BASE) {
    return NODE_ID_MIN;
  }

  const uint8_t node_id = (uint8_t)(CURRENT_MOTOR_TX_ID - MOTOR_TX_ID_BASE);
  if (node_id < NODE_ID_MIN || node_id > NODE_ID_MAX) {
    return NODE_ID_MIN;
  }
  return node_id;
}

bool reconfigureNodeId(uint8_t node_id) {
  if (node_id < NODE_ID_MIN || node_id > NODE_ID_MAX) {
    return false;
  }

  if (node_id == getNodeId()) {
    return true;
  }

  setNodeId(node_id);
  init();
  registerReceivedID(getCurrentRxID());
  g_last_rx_timestamp = 0U;
  return true;
}

uint16_t getCurrentRxID() { return CURRENT_MOTOR_RX_ID; }

uint16_t getCurrentTxID() { return CURRENT_MOTOR_TX_ID; }

uint32_t getRxCount() { return g_rx_count; }

uint32_t getCommandMatchCount() { return g_command_match_count; }

uint32_t getCommandFrameCount() { return g_command_frame_count; }

uint32_t getBadFrameCount() { return g_bad_frame_count; }

uint32_t getLastRxTimestamp() { return g_last_rx_timestamp; }

uint16_t getLastRxFrameId() { return g_last_rx_frame_id; }

uint16_t getLastBadFrameId() { return g_last_bad_frame_id; }

uint16_t getRecentRxFrameId(uint8_t index) {
  if (index >= 4U) {
    return 0U;
  }
  const uint8_t write_index = g_recent_rx_frame_index & 0x03U;
  const uint8_t read_index =
      static_cast<uint8_t>((write_index + 3U - index) & 0x03U);
  return g_recent_rx_frame_ids[read_index];
}

uint8_t getLastRxFrameDlc() { return g_last_rx_frame_dlc; }

uint8_t getLastRxFrameFlags() { return g_last_rx_frame_flags; }

bool getBusDiagnostics(uint32_t *tx_error, uint32_t *rx_error,
                       uint32_t *error_log, uint32_t *last_error,
                       uint32_t *data_last_error, uint8_t *error_passive,
                       uint8_t *bus_off) {
  bsp_fdcan_error_count_t count{};
  bsp_fdcan_protocol_status_t status{};
  bool ok = true;

  if (can_bus.errorCount(count) != Status::Ok) {
    ok = false;
  }
  if (can_bus.protocolStatus(status) != Status::Ok) {
    ok = false;
  }

  if (tx_error != nullptr) {
    *tx_error = count.tx_error_count;
  }
  if (rx_error != nullptr) {
    *rx_error = count.rx_error_count;
  }
  if (error_log != nullptr) {
    *error_log = count.error_logging_count;
  }
  if (last_error != nullptr) {
    *last_error = status.last_error_code;
  }
  if (data_last_error != nullptr) {
    *data_last_error = status.data_last_error_code;
  }
  if (error_passive != nullptr) {
    *error_passive = status.error_passive ? 1U : 0U;
  }
  if (bus_off != nullptr) {
    *bus_off = status.bus_off ? 1U : 0U;
  }

  return ok;
}

uint32_t getTxCount() { return g_send_success_count; }

uint32_t getErrorCount() { return g_rx_error_count + g_send_fail_count; }

void noteProtocolBadFrame(uint16_t frame_id) {
  g_bad_frame_count++;
  g_last_bad_frame_id = frame_id;
}

void noteAnyRxFrame(const bsp_fdcan_frame_t &frame) {
  g_last_rx_frame_id = static_cast<uint16_t>(frame.id);
  g_recent_rx_frame_ids[g_recent_rx_frame_index & 0x03U] =
      static_cast<uint16_t>(frame.id);
  g_recent_rx_frame_index = static_cast<uint8_t>(g_recent_rx_frame_index + 1U);
  g_last_rx_frame_dlc = frame.dlc;
  g_last_rx_frame_flags = (frame.extended_id ? 0x01U : 0U) |
                          (frame.remote_frame ? 0x02U : 0U) |
                          (frame.fd_frame ? 0x04U : 0U) |
                          (frame.bitrate_switch ? 0x08U : 0U) |
                          (frame.error_state_indicator ? 0x10U : 0U);
}

void noteCommandFrame(uint16_t frame_id) {
  g_command_frame_count++;
  g_last_rx_timestamp = Time::millis();
  g_last_rx_frame_id = frame_id;
}

} // namespace Slave

void SetLocalMotorId(uint8_t motor_id) {
  Slave::setNodeId(motor_id);
}

void ReinitLocalMotorId(uint8_t motor_id) {
  (void)Slave::reconfigureNodeId(motor_id);
}

uint8_t GetLocalMotorId(void) {
  return Slave::getNodeId();
}

namespace Slave {

bool sendMotorFeedback(uint16_t motor_id, float position, float velocity,
                       float torque, uint8_t error, int8_t temperature,
                       uint8_t mode_status, uint8_t enable_status,
                       uint16_t encoder_raw) {
  (void)motor_id;
  g_send_attempt_count++;

  MotorRxData feedback{};
  feedback.id = CURRENT_MOTOR_TX_ID;
  feedback.position = floatToProtocol(position);
  feedback.velocity = floatToProtocol(velocity, 10.0f);
  feedback.torque_current = floatToProtocol(torque);
  feedback.error = error;
  feedback.temperature = temperature;
  feedback.mode_status_enable_status =
      ((mode_status & 0x07) << 5) | ((enable_status & 0x01) << 4);
  feedback.encoder_raw = encoder_raw;

  memset(feedback.extended_feedback, 0, sizeof(feedback.extended_feedback));
  MotorCapabilityExtension capability{};
  capability.magic = MIT_PROTOCOL_MAGIC;
  capability.version = MIT_PROTOCOL_VERSION;
  capability.capability_flags = MIT_CAPABILITY_FLAG;
  memcpy(feedback.extended_feedback, &capability, sizeof(capability));
  if (writeCanPayload(CURRENT_MOTOR_TX_ID, &feedback, sizeof(feedback))) {
    g_send_success_count++;
    return true;
  }
  g_send_fail_count++;
  return false;
}

bool getMotorCommand(uint16_t motor_id, MotorTxData &tx_data) {
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == motor_id && new_command_flags[i]) {
      tx_data = motor_commands[i];
      new_command_flags[i] = false;
      return true;
    }
  }
  return false;
}

bool getMotorCommandFloat(uint16_t motor_id, MotorDataFloat &cmd_data) {
  MotorTxData raw_cmd;
  if (getMotorCommand(motor_id, raw_cmd)) {
    cmd_data.id = raw_cmd.id;
    cmd_data.position = protocolToFloat(raw_cmd.position); // rad*1000 → rad
    cmd_data.velocity =
        protocolToFloat(raw_cmd.velocity, 10.0f); // ✅ RPM*10 → RPM
    cmd_data.torque_current =
        protocolToFloat(raw_cmd.torque_current); // A*1000 → A
    cmd_data.mode_status = (raw_cmd.mode_enable_kp_kd >> 5) & 0x07;
    cmd_data.enable_status = (raw_cmd.mode_enable_kp_kd >> 4) & 0x01;
    return true;
  }
  return false;
}

bool hasNewCommand(uint16_t motor_id) {
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == motor_id)
      return new_command_flags[i];
  }
  return false;
}
void registerReceivedID(uint16_t motor_id) {
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == motor_id)
      return;
  }
  if (registered_count < MAX_SLAVE_ENTRIES) {
    registered_ids[registered_count++] = motor_id;
  }
}

// ✅ 修复：正确的解码方向和scale
void handleReceivedCommand(const uint8_t *buffer) {
  MotorTxData command;
  memcpy(&command, buffer, sizeof(command));

  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == command.id) {
      motor_commands[i] = command; // ✅ 保存原始命令到motor_commands
      new_command_flags[i] = true;
      break;
    }
  }
}

// ✅ 改为函数内局部变量：原为命名空间级全局 `MotorTxData command;`
//    （常驻 64 B .bss，且被多个调用路径共用、不可重入）
void handleReceivedCommandFloat(const uint8_t *buffer) {
  MotorTxData command;
  memcpy(&command, buffer, sizeof(command));
  command.id = CURRENT_MOTOR_RX_ID;

  // ✅ 验证motor_id是否匹配（必须先检查ID再处理命令）
  bool id_matched = false;
  for (uint8_t i = 0; i < registered_count; i++) {
    if (registered_ids[i] == CURRENT_MOTOR_RX_ID) {
      motor_commands[i] = command; // ✅ 保存到motor_commands数组
      new_command_flags[i] = true;
      id_matched = true;
      break;
    }
  }

  // ✅ 如果ID不匹配，直接返回（忽略此命令）
  if (!id_matched) {
    return;
  }

#ifdef GB4310_MUSIC_TEST
  if ((command.mode_enable_kp_kd & 0x10U) == 0U) music_bench_request(false);
  return; // The bench accepts a CAN stop, while only USB can start its short tone.
#endif
  g_command_match_count++;
  g_last_rx_timestamp = Time::millis();
  FOC_UseCanControl();

  // ✅ 解析mode_enable_kp_kd字节（bit7-5: mode, bit4: enable）
  uint8_t mode_status = (command.mode_enable_kp_kd >> 5) & 0x07; // bit7-5: mode
  uint8_t enable_status = (command.mode_enable_kp_kd >> 4) & 0x01; //
  static uint8_t last_enable_status = 0U;
  static uint8_t last_mode_status = 0xFFU;

  MitCommandExtension mit{};
  const bool mit_requested = (mode_status == 4U);
  if (mit_requested) {
    memcpy(&mit, command.extended_data, sizeof(mit));
  }
  const bool mit_valid =
      mit_requested && mit.magic == MIT_PROTOCOL_MAGIC &&
      mit.version == MIT_PROTOCOL_VERSION &&
      std::isfinite(mit.kp_iq_per_rad) &&
      std::isfinite(mit.kd_iq_s_per_rad) &&
      std::isfinite(mit.iq_limit) && mit.kp_iq_per_rad >= 0.0f &&
      mit.kp_iq_per_rad <= 20.0f && mit.kd_iq_s_per_rad >= 0.0f &&
      mit.kd_iq_s_per_rad <= 2.0f && mit.iq_limit >= 0.05f &&
      mit.iq_limit <= 1.9f;
  const bool known_mode = (mode_status <= 4U);
  if (enable_status == 1U && (!known_mode || (mit_requested && !mit_valid))) {
    FOCControl::PatternSpace::foc_data.Mit_Command_valid = false;
    FOC_CanStop();
    last_enable_status = 0U;
    last_mode_status = mode_status;
    return;
  }

  if (enable_status == 1) {
    const bool control_edge =
        (last_enable_status == 0U) || (last_mode_status != mode_status);
    /* ★★★ 2026-10-06 修复「上电第一下想冲过去」—— 顺序必须是「先同步规划器、再使能」 ★★★
     *
     * 原来顺序：① FOC_CanStart()（先使能）→ ② initPositionPlanner()（后同步）
     *   ⇒ ①② 之间的窗口里 ISR 已经输出电流，而规划器还停在【陈旧位置】
     *     （上电时用磁编码器无效首帧初始化的值）
     *   ⇒ 误差瞬间很大 ⇒ 一个电流脉冲 ⇒ "一开始想冲过去"
     *   ⇒ 紧接着②执行、误差归零 ⇒ 电流掉下去 ⇒ "停顿一下"
     *   ⇒ 之后规划器正常起坡 ⇒ "再慢慢走过去"
     *
     * 修法：把规划器同步提到使能之前。这样使能后的第一个 ISR 周期里，
     *   参考就已经等于实际位置，误差为 0 ⇒ 没有任何脉冲。 */
    /* ★★★ 2026-10-06 最终修正：规划器只在【开机后第一次使能】时同步 ★★★
     *
     * 实测证据（5 号板记录仪）：运动中的第 31 帧，规划器位置突然
     *   从 -1.50943 跳到 -1.63163（Δ=-0.1222 rad，等效 -15.3 rad/s），
     *   紧接着 Δ 变成 +0.00086 —— **速度归零、重新起坡**。
     *   这正是 initPositionPlanner() 里 setCurrentPosition()+setTarget() 的签名。
     *
     * 原因：control_edge = (last_enable_status==0) || (last_mode_status!=mode_status)。
     *   只要 H7 有任何一次 enable=0 或 mode 变化，下一条 ENABLED 就会在
     *   **运动过程中**把规划器位置强行拉到实际位置 ⇒ 现场就是「走一半顿一下」。
     *
     * 修法：规划器**只在开机后第一次使能时同步一次**；之后即使 control_edge
     *   重新触发，也只更新目标值，**绝不动规划器的位置**。
     *   （若真出现异常大偏差，由下方 FOCController 里的一次性纠偏兑底。） */
    static bool s_planner_inited = false;
    if (control_edge && (mode_status == 0U)) {
      const float pre_target =
          FOCControl::UserToMachinePosition(command.position / 1000.0f);
      FOCControl::PatternSpace::foc_data.Position_target = pre_target;
      if (!s_planner_inited) {
        FOCControl::initPositionPlanner(
            FOCControl::PatternSpace::foc_data.Mech_Angle_rad, pre_target);
        FOCControl::PatternSpace::foc_data.Iq_target = 0.0f;
        s_planner_inited = true;
      }
    }
    if (control_edge) {
      FOC_CanStart();
    } else {
      FOC_UseCanControl();
    }
    if (FOCControl::PatternSpace::foc_data.enable_status == false ||
        FOC_IsControlOutputArmed() == 0U) {
      FOC_CanStart();
    }
    FOCControl::PatternSpace::foc_data.enable_status = true;

    switch (mode_status) {
    case 0: {
      FOCControl::PatternSpace::foc_data.Mit_Command_valid = false;
      FOCControl::PatternSpace::MODE =
          FOCControl::PatternSpace::POSITION_LOOP_MODE;
      const float target_pos =
          FOCControl::UserToMachinePosition(command.position / 1000.0f);
      FOCControl::PatternSpace::foc_data.Position_target = target_pos;
      if (control_edge) {
        FOCControl::initPositionPlanner(
            FOCControl::PatternSpace::foc_data.Mech_Angle_rad, target_pos);
        FOCControl::PatternSpace::foc_data.Iq_target = 0.0f;
      }
      break;
    }

    case 1:
      FOCControl::PatternSpace::foc_data.Mit_Command_valid = false;
      FOCControl::PatternSpace::MODE =
          FOCControl::PatternSpace::SPEED_LOOP_MODE;
      FOCControl::PatternSpace::foc_data.Speed_target =
          command.velocity / 10.0f;
      break;

    case 2: {
      FOCControl::PatternSpace::foc_data.Mit_Command_valid = false;
      FOCControl::PatternSpace::MODE = FOCControl::PatternSpace::TORQUE_MODE;
      const float current_A = command.torque_current / 1000.0f;
      FOCControl::PatternSpace::foc_data.Torque_target =
          current_A * FOCControl::PatternSpace::Motor_data.Kt;
      break;
    }

    case 3:
      FOCControl::PatternSpace::foc_data.Mit_Command_valid = false;
      FOCControl::PatternSpace::MODE =
          FOCControl::PatternSpace::CURRENT_LOOP_MODE;
      {
        static float ramped_current_target = 0.0f;
        float requested_current = command.torque_current / 1000.0f;
        if (requested_current > 1.5f) requested_current = 1.5f;
        if (requested_current < -1.5f) requested_current = -1.5f;
        if (control_edge) ramped_current_target = 0.0f;
        float delta_current = requested_current - ramped_current_target;
        constexpr float kMaxCurrentStepPerCommand = 0.20f;
        if (delta_current > kMaxCurrentStepPerCommand) {
          delta_current = kMaxCurrentStepPerCommand;
        } else if (delta_current < -kMaxCurrentStepPerCommand) {
          delta_current = -kMaxCurrentStepPerCommand;
        }
        ramped_current_target += delta_current;
        FOCControl::PatternSpace::foc_data.Iq_target = ramped_current_target;
      }
      FOCControl::PatternSpace::foc_data.Id_target = 0.0f;
      break;

    case 4:
      FOCControl::PatternSpace::foc_data.Position_target =
          FOCControl::UserToMachinePosition(command.position / 1000.0f);
      FOCControl::PatternSpace::foc_data.Speed_target =
          command.velocity / 10.0f;
      // In current-domain MIT the legacy torque/current slot carries Iq_ff in
      // amperes.  Kt is deliberately not used because actual torque has not
      // been calibrated against a torque sensor.
      FOCControl::PatternSpace::foc_data.Mit_Iq_ff =
          command.torque_current / 1000.0f;
      FOCControl::PatternSpace::foc_data.Mit_Kp_Iq_per_rad =
          mit.kp_iq_per_rad;
      FOCControl::PatternSpace::foc_data.Mit_Kd_Iq_s_per_rad =
          mit.kd_iq_s_per_rad;
      FOCControl::PatternSpace::foc_data.Mit_Iq_limit = mit.iq_limit;
      FOCControl::PatternSpace::foc_data.Mit_Command_sequence = mit.sequence;
      FOCControl::PatternSpace::foc_data.Mit_Command_valid = true;
      FOCControl::PatternSpace::MODE = FOCControl::PatternSpace::MIT_MODE;
      break;

    default:
      FOC_CanStop();
      break;
    }
  } else {
    FOCControl::PatternSpace::foc_data.Position_target = 0.0f;
    FOCControl::PatternSpace::foc_data.Mit_Command_valid = false;
    FOC_CanStop();
  }
  last_enable_status = enable_status;
  last_mode_status = mode_status;

  // 断线检测时间戳已在 ID 匹配后更新。
}

} // namespace Slave
} // namespace MotorComm
void vofa_JustFloat_output(float dA, float dB, float dC, float Udc) {
  static uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7f};
  static uint8_t buffer[4 * sizeof(float) +
                        sizeof(tail)]; // 为浮点数和尾部数据分配足够的空间
  static float data[4];
  data[0] = dA;
  data[1] = dB;
  data[2] = dC;
  data[3] = Udc;
  memcpy(buffer, data, 4 * sizeof(float));
  memcpy(buffer + 4 * sizeof(float), tail, sizeof(tail));
  // HAL_UART_Transmit_DMA(&huart3, buffer, sizeof(buffer));
  // CDC_Transmit_FS(buffer, sizeof(buffer));
  if (bsp_usb_cdc_is_connected()) {
    (void)bsp_usb_cdc_write(buffer, sizeof(buffer));
  }
}

// ========== C Wrapper Functions ==========
extern "C" {

void MotorComm_Slave_Init(void) { MotorComm::Slave::init(); }

void MotorComm_Slave_RegisterReceivedID(uint16_t motor_id) {
  MotorComm::Slave::registerReceivedID(motor_id);
}

// CDC Protocol wrappers
void CDCProtocol_Init(void) { CDCProtocol::Init(); }

void CDCProtocol_Update(void) { CDCProtocol::Update(); }

void CDCProtocol_SetFirmwareInfo(void) {
  CDCProtocol::FirmwareInfo info;
  info.version = 0x01000000;  // v1.0.0
  info.build_date = BUILD_DATE_YYYYMMDD;
  info.build_time = BUILD_TIME_HHMMSS;
  strncpy(info.git_hash, BUILD_GIT_HASH, sizeof(info.git_hash) - 1U);
  info.git_hash[sizeof(info.git_hash) - 1U] = '\0';
  info.flash_size = 128 * 1024; // 128KB
  info.ram_size = 32 * 1024;    // 32KB

  CDCProtocol::SetFirmwareInfo(&info);
}

void CDCProtocol_ProcessCommand(const char *cmd_str, uint16_t len) {
  CDCProtocol::ProcessCommand(cmd_str, len);
}

void CDCProtocol_PeriodicUpdate(void) {
  CDCProtocol::PeriodicUpdate();
}

} // extern "C"
