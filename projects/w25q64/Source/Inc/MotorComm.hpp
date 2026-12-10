#pragma once
#ifndef MOTORCOMM_HPP
#define MOTORCOMM_HPP

#include "fdcan.h"
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

namespace MotorComm {

// 设备角色枚举
enum class DeviceRole {
  MASTER,  // 主机（发送控制命令，接收反馈）
  SLAVE    // 从机（接收控制命令，发送反馈）
};

// 电机控制命令数据结构体（主机->从机）
struct MotorTxData {
  uint16_t id;            // 电机ID (2字节)
  int16_t torque_current; // 转矩电流 (A*1000) (2字节)
  int16_t velocity;       // 速度设定 (rad/s*1000) (2字节)
  int16_t position;       // 位置设定 (rad*1000) (2字节)
  uint8_t mode_enable_kp_kd; // 复合字段 (1字节)
  uint8_t reserved;       // 保留位 (1字节)
  uint8_t extended_data[54];  // 扩展数据
} __attribute__((packed));

// 电机反馈数据结构体（从机->主机）
struct MotorRxData {
  uint16_t id;               // 电机ID (2字节)
  int16_t position;          // 实际位置 (rad*1000) (2字节)
  int16_t velocity;          // 实际速度 (rad/s*1000) (2字节)
  int16_t torque_current;    // 实际转矩电流 (A*1000) (2字节)
  uint8_t error;             // 错误码 (1字节)
  int8_t temperature;        // 电机温度 (°C-50) (1字节)
  uint8_t mode_status_enable_status; // 复合字段 (1字节)
  uint8_t extended_feedback[53];  // 扩展反馈
} __attribute__((packed));

// 浮点数据结构（方便使用）
struct MotorDataFloat {
  uint16_t id;
  float position;          // rad
  float velocity;          // rad/s
  float torque_current;    // A
  uint8_t error;
  int8_t temperature;
  uint8_t mode_status;
  uint8_t enable_status;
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
  void registerMotorID(uint16_t motor_id);
}

// ========== 从机（B设备）接口 ==========
namespace Slave {
  void init();
  
  // 发送电机反馈
  bool sendMotorFeedback(uint16_t motor_id, float position, float velocity,
                         float torque, uint8_t error, int8_t temperature,
                         uint8_t mode_status, uint8_t enable_status);
  
  // 获取接收到的控制命令
  bool getMotorCommand(uint16_t motor_id, MotorTxData &tx_data);
  bool getMotorCommandFloat(uint16_t motor_id, MotorDataFloat &cmd_data);
  
  // 检查是否有新命令
  bool hasNewCommand(uint16_t motor_id);
  
  // 注册监听的电机ID
  void registerMotorID(uint16_t motor_id);
}

} // namespace MotorComm

#endif // MOTORCOMM_HPP
