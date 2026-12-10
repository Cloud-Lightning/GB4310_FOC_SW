/**
 * @file CDCProtocol.hpp
 * @brief CDC Protocol for Motor Monitoring and Control
 */

#ifndef CDCPROTOCOL_HPP
#define CDCPROTOCOL_HPP

#include <cstdint>

namespace CDCProtocol {

// ============================================================================
// Structures
// ============================================================================

struct FirmwareInfo {
    uint32_t version;      // Version number (0xMMmmppbb)
    uint32_t build_date;   // Build date (YYYYMMDD)
    uint32_t build_time;   // Build time (HHMMSS)
    char git_hash[16];     // Git hash
    uint32_t flash_size;   // Flash size in bytes
    uint32_t ram_size;     // RAM size in bytes
} __attribute__((packed));

struct MotorStatus {
    float position;
    float velocity;
    float current;
    float voltage;
    float temperature;
    float torque;
    float ia, ib, ic;
    float vbus;
    uint8_t mode;
    uint8_t state;
    uint8_t error_code;
    uint8_t enable_status;
    uint16_t error_flags;
    uint16_t encoder_raw;

    // 接收到的H7控制命令
    uint16_t cmd_motor_id;
    int16_t cmd_torque_current;  // A*1000
    int16_t cmd_velocity;         // rad/s*1000
    int16_t cmd_position;         // rad*1000
} __attribute__((packed));

void Init();
void Update();
void ProcessCommand(const char* cmd, uint16_t len);
void PeriodicUpdate();
void SetMotorStatus(const MotorStatus* status);
void UpdateMotorStatus(const MotorStatus* status);  // Alias for SetMotorStatus
void SetMonitoringEnabled(bool enable);
bool IsMonitoringEnabled();
void SendMotorStatus();
void SetFirmwareInfo(const FirmwareInfo* info);

}

#endif
