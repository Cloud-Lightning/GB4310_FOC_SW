    #include "MotorComm.hpp"
#include <algorithm>
#include <array>
#include <string.h>

// 全局变量（用于中断回调）
FDCAN_RxHeaderTypeDef g_rx_header;
uint8_t g_rx_buffer[64];

namespace MotorComm {

constexpr uint8_t MAX_MOTORS = 12;
constexpr uint16_t MOTOR_ID_BASE = 0x100;
constexpr uint16_t MOTOR_ID_MASK = 0x7F0;

// ========== 主机实现 ==========
namespace Master {
  static std::array<MotorRxData, MAX_MOTORS> motor_feedbacks;
  static std::array<bool, MAX_MOTORS> new_feedback_flags;
  static std::array<uint16_t, MAX_MOTORS> registered_ids;
  static uint8_t registered_count = 0;

  static FDCAN_TxHeaderTypeDef tx_header = {
      0, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_64,
      FDCAN_ESI_ACTIVE, FDCAN_BRS_ON, FDCAN_FD_CAN,
      FDCAN_NO_TX_EVENTS, 0
  };

  void init() {
    memset(motor_feedbacks.data(), 0, sizeof(motor_feedbacks));
    memset(new_feedback_flags.data(), 0, sizeof(new_feedback_flags));
    memset(registered_ids.data(), 0, sizeof(registered_ids));

    FDCAN_FilterTypeDef sFilterConfig;
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = MOTOR_ID_BASE;
    sFilterConfig.FilterID2 = MOTOR_ID_MASK;

    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, 1);
    
    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan1,
                                   FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
  }

  bool sendMotorCommand(uint16_t motor_id, float torque, float velocity,
                        float position, uint8_t enable, uint8_t mode) {
    MotorTxData tx_data;
    tx_data.id = motor_id;
    tx_data.torque_current = floatToProtocol(torque);
    tx_data.velocity = floatToProtocol(velocity);
    tx_data.position = floatToProtocol(position);
    tx_data.mode_enable_kp_kd = ((mode & 0x07) << 5) | ((enable & 0x01) << 4) | 0x77;
    tx_data.reserved = 0;
    memset(tx_data.extended_data, 0, sizeof(tx_data.extended_data));

    tx_header.Identifier = motor_id;
    uint8_t tx_buffer[64];
    memcpy(tx_buffer, &tx_data, sizeof(tx_data));

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_buffer) == HAL_OK;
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
      rx_data.velocity = protocolToFloat(raw_data.velocity);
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
      if (registered_ids[i] == motor_id) return new_feedback_flags[i];
    }
    return false;
  }

  void registerMotorID(uint16_t motor_id) {
    for (uint8_t i = 0; i < registered_count; i++) {
      if (registered_ids[i] == motor_id) return;
    }
    if (registered_count < MAX_MOTORS) {
      registered_ids[registered_count++] = motor_id;
    }
  }

  // 内部函数：处理接收到的反馈
      MotorRxData feedback;
  void handleReceivedFeedback(const uint8_t *buffer) {

    memcpy(&feedback, buffer, sizeof(feedback));
    
    for (uint8_t i = 0; i < registered_count; i++) {
      if (registered_ids[i] == feedback.id) {
        motor_feedbacks[i] = feedback;
        new_feedback_flags[i] = true;
        break;
      }
    }
  }
}

// ========== 从机实现 ==========
namespace Slave {
  static std::array<MotorTxData, MAX_MOTORS> motor_commands;
  static std::array<bool, MAX_MOTORS> new_command_flags;
  static std::array<uint16_t, MAX_MOTORS> registered_ids;
  static uint8_t registered_count = 0;

  static FDCAN_TxHeaderTypeDef tx_header = {
      0, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_64,
      FDCAN_ESI_ACTIVE, FDCAN_BRS_ON, FDCAN_FD_CAN,
      FDCAN_NO_TX_EVENTS, 0
  };

  void init() {
    memset(motor_commands.data(), 0, sizeof(motor_commands));
    memset(new_command_flags.data(), 0, sizeof(new_command_flags));
    memset(registered_ids.data(), 0, sizeof(registered_ids));

    FDCAN_FilterTypeDef sFilterConfig;
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = MOTOR_ID_BASE;
    sFilterConfig.FilterID2 = MOTOR_ID_MASK;

    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, 1);
    
    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan1,
                                   FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
  }

  bool sendMotorFeedback(uint16_t motor_id, float position, float velocity,
                         float torque, uint8_t error, int8_t temperature,
                         uint8_t mode_status, uint8_t enable_status) {
    MotorRxData feedback;
    feedback.id = motor_id;
    feedback.position = floatToProtocol(position);
    feedback.velocity = floatToProtocol(velocity);
    feedback.torque_current = floatToProtocol(torque);
    feedback.error = error;
    feedback.temperature = temperature;
    feedback.mode_status_enable_status = ((mode_status & 0x07) << 5) | 
                                         ((enable_status & 0x01) << 4);
    memset(feedback.extended_feedback, 0, sizeof(feedback.extended_feedback));

    tx_header.Identifier = motor_id;
    uint8_t tx_buffer[64];
    memcpy(tx_buffer, &feedback, sizeof(feedback));

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_buffer) == HAL_OK;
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
      cmd_data.position = protocolToFloat(raw_cmd.position);
      cmd_data.velocity = protocolToFloat(raw_cmd.velocity);
      cmd_data.torque_current = protocolToFloat(raw_cmd.torque_current);
      cmd_data.mode_status = (raw_cmd.mode_enable_kp_kd >> 5) & 0x07;
      cmd_data.enable_status = (raw_cmd.mode_enable_kp_kd >> 4) & 0x01;
      return true;
    }
    return false;
  }

  bool hasNewCommand(uint16_t motor_id) {
    for (uint8_t i = 0; i < registered_count; i++) {
      if (registered_ids[i] == motor_id) return new_command_flags[i];
    }
    return false;
  }

  void registerMotorID(uint16_t motor_id) {
    for (uint8_t i = 0; i < registered_count; i++) {
      if (registered_ids[i] == motor_id) return;
    }
    if (registered_count < MAX_MOTORS) {
      registered_ids[registered_count++] = motor_id;
    }
  }

  // 内部函数：处理接收到的命令
  MotorTxData command;
  void handleReceivedCommand(const uint8_t *buffer) {

    memcpy(&command, buffer, sizeof(command));
    
    for (uint8_t i = 0; i < registered_count; i++) {
      if (registered_ids[i] == command.id) {
        motor_commands[i] = command;
        new_command_flags[i] = true;
        break;
      }
    }
  }
}

} // namespace MotorComm

// ========== 中断回调（根据设备角色调用不同处理函数）==========
// MotorComm.cpp
#define DEVICE_ROLE_SLAVE  // 或 DEVICE_ROLE_SLAVE，根据设备选择

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, 
                                          uint32_t RxFifo0ITs) {
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET) {
    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, 
                                  &g_rx_header, g_rx_buffer) == HAL_OK) {
      if (g_rx_header.DataLength == FDCAN_DLC_BYTES_64) {
        #ifdef DEVICE_ROLE_MASTER
          MotorComm::Master::handleReceivedFeedback(g_rx_buffer);
        #elif defined(DEVICE_ROLE_SLAVE)
          MotorComm::Slave::handleReceivedCommand(g_rx_buffer);
        #endif
      }
    }
  }
}
