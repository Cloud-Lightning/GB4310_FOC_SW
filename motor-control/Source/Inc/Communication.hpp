#pragma once

#include "gpio.h"
#include "spi.h"

#include <stdint.h>

namespace Communication {

class MT6816Sensor {
public:
  struct AngleData {
    uint16_t raw_data;
    uint16_t raw_value;
    float rad;
    bool check_flag;
    float current_angle;
  };

  MT6816Sensor(SPI_HandleTypeDef &spi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
  uint16_t get_raw_value();
  void get_angle();
  float get_speed(float dt);
  float get_angle_continuous_rad();
  void reset_continuous_angle();
  void set_continuous_angle_offset(
      float offset_deg); // ✅ 新增：设置连续角度的初始偏移
  // ✅ 绝对值编码器专用：直接返回相对零点的角度（弧度），无累积误差
  float get_angle_absolute_rad(float zero_deg) const;
  uint16_t return_encoder_raw() const { return m_angle_data.raw_value; }
  float get_current_angle() const { return m_angle_data.current_angle; }

private:
  SPI_HandleTypeDef &m_spi;
  GPIO_TypeDef *m_cs_port;
  uint16_t m_cs_pin;
  AngleData m_angle_data;
  float m_speed_filtered_prev = 0.0f;
  float m_last_angle_speed = 0.0f;      // ✅ 用于速度计算
  static constexpr uint8_t SPEED_AVG_SAMPLES = 4U;
  float m_speed_delta_history[SPEED_AVG_SAMPLES] = {};
  float m_speed_delta_sum = 0.0f;
  uint8_t m_speed_delta_index = 0U;
  uint8_t m_speed_delta_count = 0U;
  bool m_speed_initialized = false;
  float m_last_angle_continuous = 0.0f; // ✅ 用于连续角度计算

  static constexpr float COUNTS_TO_DEG = 0.0219726f;

  bool ValidateData() const;                           // 校验数据的函数
  float CalculateSpeed(float current_angle, float dt); // 计算速度的函数

  float m_continuous_angle = 0.0f; // 👈 存储连续角度
};

} // namespace Communication

namespace MotorComm {
inline constexpr uint8_t NODE_ID_MIN = 1U;
inline constexpr uint8_t NODE_ID_MAX = 6U;

// 设备角色枚举
enum class DeviceRole {
  MASTER, // 主机（发送控制命令，接收反馈）
  SLAVE   // 从机（接收控制命令，发送反馈）
};
// 电机控制命令数据结构体（主机->从机）
struct MotorTxData {
  uint16_t id;               // 电机ID (2字节)
  int16_t torque_current;    // 转矩电流 (A*1000) (2字节)
  int16_t velocity;          // 速度设定 (RPM*10) (2字节)
  int16_t position;          // 位置设定 (rad*1000) (2字节)
  uint8_t mode_enable_kp_kd; // 复合字段 (1字节)
  uint8_t reserved;          // 保留位 (1字节)
  uint8_t extended_data[54]; // 扩展数据
} __attribute__((packed));
// 电机反馈数据结构体（从机->主机）
// 电机反馈数据结构体（从机->主机）
struct MotorRxData {
  uint16_t id;                       // 电机ID (2字节)
  int16_t position;                  // 实际位置 (rad*1000) (2字节)
  int16_t velocity;                  // 实际速度 (RPM*10) ✅ 统一为RPM (2字节)
  int16_t torque_current;            // 实际转矩电流 (A*1000) (2字节)
  uint8_t error;                     // 错误码 (1字节)
  int8_t temperature;                // 电机温度 (°C-50) (1字节)
  uint8_t mode_status_enable_status; // 复合字段 (1字节)
  uint16_t encoder_raw;              // 编码器原始数据
  uint8_t extended_feedback[51];     // 扩展反馈
} __attribute__((packed));

inline constexpr uint16_t MIT_PROTOCOL_MAGIC = 0x4D49U; // "MI"
inline constexpr uint8_t MIT_PROTOCOL_VERSION = 1U;
inline constexpr uint32_t MIT_CAPABILITY_FLAG = 1UL << 0;

struct MitCommandExtension {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  float kp_iq_per_rad;
  float kd_iq_s_per_rad;
  float iq_limit;
  uint32_t sequence;
} __attribute__((packed));

struct MotorCapabilityExtension {
  uint16_t magic;
  uint8_t version;
  uint8_t reserved;
  uint32_t capability_flags;
} __attribute__((packed));

static_assert(sizeof(MotorTxData) == 64U, "MotorTxData wire size changed");
static_assert(sizeof(MotorRxData) == 64U, "MotorRxData wire size changed");
static_assert(sizeof(MitCommandExtension) <= sizeof(MotorTxData::extended_data),
              "MIT command extension does not fit CAN-FD frame");
static_assert(sizeof(MotorCapabilityExtension) <=
                  sizeof(MotorRxData::extended_feedback),
              "motor capability extension does not fit CAN-FD frame");

// 浮点数据结构（方便使用）✅ 统一为RPM
struct MotorDataFloat {
  uint16_t id;
  float position;       // rad
  float velocity;       // RPM ✅ 统一为RPM
  float torque_current; // A
  uint8_t error;
  int8_t temperature;
  uint8_t mode_status;
  uint8_t enable_status;
  float encoder_rad; // 新增：编码器角度（弧度）
};

struct MotorStatus {
  float position;        // rad
  float velocity;        // rad/s
  float torque;          // A
  float ia;              // A
  float ib;              // A
  float ic;              // A
  float vbus;            // V
  int8_t temperature;    // °C
  uint8_t mode;          // 当前模式
  uint8_t error_code;    // 错误码
  uint8_t enable_status; // 使能状态
};

enum Mode_status {
  POSITION_LOOP_MODE = 0,
  SPEED_LOOP_MODE = 1,
  TORQUE_MODE = 2,
  CURRENT_LOOP_MODE = 3,
  MIT_MODE = 4
};

// 辅助函数：数据转换
inline int16_t floatToProtocol(float value, float scale = 1000.0f) {
  return static_cast<int16_t>(value * scale);
}
inline float protocolToFloat(int16_t value, float scale = 1000.0f) {
  return static_cast<float>(value) / scale;
}
// ========== 主机（A设备）接口 ==========
namespace Master {
void init();

// 发送控制命令
bool sendMotorCommand(uint16_t motor_id, float torque, float velocity,
                      float position, uint8_t enable, uint8_t mode);

// 获取电机反馈
bool getMotorFeedback(uint16_t motor_id, MotorRxData &rx_data);
bool getMotorFeedbackFloat(uint16_t motor_id, MotorDataFloat &rx_data);

// 检查是否有新反馈
bool hasNewFeedback(uint16_t motor_id);

// 注册监听的电机ID
void registerReceivedID(uint16_t motor_id);
} // namespace Master
// ========== 从机（B设备）接口 ==========
namespace Slave {
void init();

// 发送电机反馈
bool sendMotorFeedback(uint16_t motor_id, float position, float velocity,
                       float torque, uint8_t error, int8_t temperature,
                       uint8_t mode_status, uint8_t enable_status,
                       uint16_t encoder_raw);

// 获取接收到的控制命令
bool getMotorCommand(uint16_t motor_id, MotorTxData &tx_data);
bool getMotorCommandFloat(uint16_t motor_id, MotorDataFloat &cmd_data);

// 检查是否有新命令
bool hasNewCommand(uint16_t motor_id);

// 注册监听的电机ID
void registerReceivedID(uint16_t motor_id);

// ✅ 周期性维护函数（在主循环中调用）
void periodicMaintenance();

// ✅ FDCAN断线检测：返回true表示总线连接正常
bool isCANConnected();

void setNodeId(uint8_t node_id);
uint8_t getNodeId();
bool reconfigureNodeId(uint8_t node_id);
uint16_t getCurrentRxID();
uint16_t getCurrentTxID();
uint32_t getRxCount();
uint32_t getCommandMatchCount();
uint32_t getCommandFrameCount();
uint32_t getBadFrameCount();
uint32_t getLastRxTimestamp();
uint16_t getLastRxFrameId();
uint16_t getLastBadFrameId();
uint16_t getRecentRxFrameId(uint8_t index);
uint8_t getLastRxFrameDlc();
uint8_t getLastRxFrameFlags();
bool getBusDiagnostics(uint32_t *tx_error, uint32_t *rx_error,
                       uint32_t *error_log, uint32_t *last_error,
                       uint32_t *data_last_error, uint8_t *error_passive,
                       uint8_t *bus_off);
uint32_t getTxCount();
uint32_t getErrorCount();
} // namespace Slave

// Runtime local motor CAN ID helpers.
void SetLocalMotorId(uint8_t motor_id);
void ReinitLocalMotorId(uint8_t motor_id);
uint8_t GetLocalMotorId(void);
} // namespace MotorComm

void vofa_JustFloat_output(float dA, float dB, float dC, float Udc);
