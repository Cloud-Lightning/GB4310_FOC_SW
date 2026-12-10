#include "ConfigManager.hpp"
#include "bsp_flash.h"
#include "bsp_time.h"

namespace ConfigManager {

static uint8_t ReadUint8(uint32_t address) {
  return *reinterpret_cast<volatile uint8_t *>(address);
}

static uint16_t ReadUint16(uint32_t address) {
  return *reinterpret_cast<volatile uint16_t *>(address);
}

static uint32_t ReadUint32(uint32_t address) {
  return *reinterpret_cast<volatile uint32_t *>(address);
}

static bool IsValidCANID(uint8_t can_id) {
  return can_id >= 1U && can_id <= 6U;
}

static uint8_t StoredCANIDOrEmpty(uint8_t can_id) {
  return IsValidCANID(can_id) ? can_id : 0xFFU;
}

static bool EraseConfigPage() {
  __disable_irq();
  const bool ok =
      (bsp_flash_erase_page(CONFIG_BASE_ADDR + DW0_OFFSET) == BSP_OK);
  __enable_irq();
  if (ok) {
    bsp_time_delay_ms(1);
  }
  return ok;
}

static bool ProgramDoubleword(uint32_t address, uint64_t data) {
  __disable_irq();
  const bool ok = (bsp_flash_program_doubleword(address, data) == BSP_OK);
  __enable_irq();
  if (ok) {
    bsp_time_delay_ms(1);
  }
  return ok;
}

static bool WriteConfigPage(uint32_t ota_flag, const ConfigData &config) {
  if (!EraseConfigPage()) {
    return false;
  }

  const uint8_t stored_can_id = StoredCANIDOrEmpty(config.can_id);
  const uint64_t dw0 = static_cast<uint64_t>(ota_flag) |
                       (static_cast<uint64_t>(stored_can_id) << 32) |
                       (static_cast<uint64_t>(config.foc_mode) << 40) |
                       (0xFFFFULL << 48);
  if (!ProgramDoubleword(CONFIG_BASE_ADDR + DW0_OFFSET, dw0)) {
    return false;
  }

  if (config.zero_valid) {
    const uint64_t dw1 =
        static_cast<uint64_t>(config.mech_zero) |
        (static_cast<uint64_t>(ZERO_VALID_FLAG) << 16) |
        (0xFFFFFFFFULL << 32);
    if (!ProgramDoubleword(CONFIG_BASE_ADDR + DW1_OFFSET, dw1)) {
      return false;
    }
  }

  if (config.user_zero_valid) {
    const uint64_t dw2 =
        static_cast<uint64_t>(config.user_zero) |
        (static_cast<uint64_t>(USER_ZERO_VALID_FLAG) << 16) |
        (0xFFFFFFFFULL << 32);
    if (!ProgramDoubleword(CONFIG_BASE_ADDR + DW2_OFFSET, dw2)) {
      return false;
    }
  }

  return true;
}

void Init() {}

bool LoadConfig(ConfigData *config) {
  if (config == nullptr) {
    return false;
  }

  config->can_id =
      StoredCANIDOrEmpty(ReadUint8(CONFIG_BASE_ADDR + CAN_ID_BYTE_OFFSET));
  config->foc_mode = ReadUint8(CONFIG_BASE_ADDR + FOC_MODE_BYTE_OFFSET);

  config->mech_zero = ReadUint16(CONFIG_BASE_ADDR + ZERO_POINT_OFFSET);
  config->zero_valid =
      (ReadUint16(CONFIG_BASE_ADDR + ZERO_VALID_OFFSET) == ZERO_VALID_FLAG);

  config->user_zero = ReadUint16(CONFIG_BASE_ADDR + USER_ZERO_POINT_OFFSET);
  config->user_zero_valid =
      (ReadUint16(CONFIG_BASE_ADDR + USER_ZERO_VALID_OFFSET) ==
       USER_ZERO_VALID_FLAG);

  return true;
}

bool SaveZeroPoint(uint16_t zero_point) {
  const uint32_t ota_flag = ReadUint32(CONFIG_BASE_ADDR + OTA_FLAG_OFFSET);
  ConfigData config{};
  (void)LoadConfig(&config);
  config.mech_zero = zero_point;
  config.zero_valid = true;
  return WriteConfigPage(ota_flag, config);
}

bool LoadZeroPoint(uint16_t *zero_point) {
  if (zero_point == nullptr) {
    return false;
  }
  if (ReadUint16(CONFIG_BASE_ADDR + ZERO_VALID_OFFSET) != ZERO_VALID_FLAG) {
    return false;
  }
  *zero_point = ReadUint16(CONFIG_BASE_ADDR + ZERO_POINT_OFFSET);
  return true;
}

bool SaveUserZero(uint16_t user_zero) {
  const uint32_t ota_flag = ReadUint32(CONFIG_BASE_ADDR + OTA_FLAG_OFFSET);
  ConfigData config{};
  (void)LoadConfig(&config);
  config.user_zero = user_zero;
  config.user_zero_valid = true;
  return WriteConfigPage(ota_flag, config);
}

bool LoadUserZero(uint16_t *user_zero) {
  if (user_zero == nullptr) {
    return false;
  }
  if (ReadUint16(CONFIG_BASE_ADDR + USER_ZERO_VALID_OFFSET) !=
      USER_ZERO_VALID_FLAG) {
    return false;
  }
  *user_zero = ReadUint16(CONFIG_BASE_ADDR + USER_ZERO_POINT_OFFSET);
  return true;
}

bool SaveFOCMode(uint8_t mode) {
  const uint32_t ota_flag = ReadUint32(CONFIG_BASE_ADDR + OTA_FLAG_OFFSET);
  ConfigData config{};
  (void)LoadConfig(&config);
  config.foc_mode = mode;
  return WriteConfigPage(ota_flag, config);
}

bool LoadFOCMode(uint8_t *mode) {
  if (mode == nullptr) {
    return false;
  }
  const uint8_t foc_mode = ReadUint8(CONFIG_BASE_ADDR + FOC_MODE_BYTE_OFFSET);
  if (foc_mode == 0xFFU) {
    return false;
  }
  *mode = foc_mode;
  return true;
}

bool EraseConfig() {
  const uint32_t ota_flag = ReadUint32(CONFIG_BASE_ADDR + OTA_FLAG_OFFSET);
  if (!EraseConfigPage()) {
    return false;
  }
  const uint64_t dw0 = static_cast<uint64_t>(ota_flag) | (0xFFULL << 32) |
                       (0xFFULL << 40) | (0xFFFFULL << 48);
  return ProgramDoubleword(CONFIG_BASE_ADDR + DW0_OFFSET, dw0);
}

bool SaveCANID(uint8_t can_id) {
  if (!IsValidCANID(can_id)) {
    return false;
  }
  const uint32_t ota_flag = ReadUint32(CONFIG_BASE_ADDR + OTA_FLAG_OFFSET);
  ConfigData config{};
  (void)LoadConfig(&config);
  config.can_id = can_id;
  return WriteConfigPage(ota_flag, config);
}

bool LoadCANID(uint8_t *can_id) {
  if (can_id == nullptr) {
    return false;
  }
  const uint8_t id = ReadUint8(CONFIG_BASE_ADDR + CAN_ID_BYTE_OFFSET);
  if (!IsValidCANID(id)) {
    return false;
  }
  *can_id = id;
  return true;
}

} // namespace ConfigManager

extern "C" {

volatile uint8_t FOC_save_zero_flag = 0;
uint16_t FOC_mech_zero_u16 = 0;

void ConfigManager_SaveZeroPoint(uint16_t zero_point) {
  (void)ConfigManager::SaveZeroPoint(zero_point);
}

bool ConfigManager_LoadCANID(uint8_t *can_id) {
  return ConfigManager::LoadCANID(can_id);
}

uint8_t ConfigManager_ReadRawCANID(void) {
  return *reinterpret_cast<volatile uint8_t *>(
      ConfigManager::CONFIG_BASE_ADDR + ConfigManager::CAN_ID_BYTE_OFFSET);
}

bool ConfigManager_SaveCANID(uint8_t can_id) {
  return ConfigManager::SaveCANID(can_id);
}

bool ConfigManager_SaveUserZero(uint16_t user_zero) {
  return ConfigManager::SaveUserZero(user_zero);
}

bool ConfigManager_LoadUserZero(uint16_t *user_zero) {
  return ConfigManager::LoadUserZero(user_zero);
}

} // extern "C"
