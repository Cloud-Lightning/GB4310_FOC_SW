#ifndef CONFIG_MANAGER_HPP
#define CONFIG_MANAGER_HPP

#include "main.h"
#include <cstdint>

namespace ConfigManager {

// STM32G4 Flash programming is doubleword aligned. This page also carries the
// OTA flag, so every config save must preserve DW0 offset 0..3.
constexpr uint32_t CONFIG_BASE_ADDR = 0x0801F800;
constexpr uint32_t CONFIG_PAGE_NUM = 63;

// Doubleword 0 (offset 0..7)
constexpr uint32_t DW0_OFFSET = 0;
constexpr uint32_t OTA_FLAG_OFFSET = 0;
constexpr uint32_t CAN_ID_BYTE_OFFSET = 4;
constexpr uint32_t FOC_MODE_BYTE_OFFSET = 5;

// Doubleword 1 (offset 8..15): electrical/mechanical commutation zero.
constexpr uint32_t DW1_OFFSET = 8;
constexpr uint32_t ZERO_POINT_OFFSET = 8;
constexpr uint32_t ZERO_VALID_OFFSET = 10;

// Doubleword 2 (offset 16..23): user coordinate zero.
constexpr uint32_t DW2_OFFSET = 16;
constexpr uint32_t USER_ZERO_POINT_OFFSET = 16;
constexpr uint32_t USER_ZERO_VALID_OFFSET = 18;

constexpr uint16_t ZERO_VALID_FLAG = 0xA5A5;
constexpr uint16_t ZERO_INVALID_FLAG = 0xFFFF;
constexpr uint16_t USER_ZERO_VALID_FLAG = 0x5A5A;

struct ConfigData {
  uint16_t mech_zero;
  bool zero_valid;
  uint16_t user_zero;
  bool user_zero_valid;
  uint8_t foc_mode;
  uint8_t can_id;
} __attribute__((packed));

void Init();

bool LoadConfig(ConfigData *config);

bool SaveZeroPoint(uint16_t zero_point);
bool LoadZeroPoint(uint16_t *zero_point);

bool SaveUserZero(uint16_t user_zero);
bool LoadUserZero(uint16_t *user_zero);

bool SaveFOCMode(uint8_t mode);
bool LoadFOCMode(uint8_t *mode);

bool EraseConfig();

bool SaveCANID(uint8_t can_id);
bool LoadCANID(uint8_t *can_id);

} // namespace ConfigManager

#endif // CONFIG_MANAGER_HPP
