#pragma once

#include <cstdint>

namespace Bootloader {
namespace FlashLayout {
constexpr uint32_t INTERNAL_FLASH_BASE = 0x08000000;
constexpr uint32_t BOOTLOADER_START_ADDR = INTERNAL_FLASH_BASE;
constexpr uint32_t BOOTLOADER_SIZE = 24 * 1024;
constexpr uint32_t APP_START_ADDR = BOOTLOADER_START_ADDR + BOOTLOADER_SIZE;
constexpr uint32_t INTERNAL_FLASH_PAGE_SIZE = 2048;
constexpr uint32_t OTA_FLAG_PAGE = 63;
constexpr uint32_t OTA_FLAG_ADDR = INTERNAL_FLASH_BASE + OTA_FLAG_PAGE * INTERNAL_FLASH_PAGE_SIZE;
constexpr uint32_t APP_END_ADDR = OTA_FLAG_ADDR;
constexpr uint32_t APP_MAX_SIZE = APP_END_ADDR - APP_START_ADDR;
constexpr uint32_t EXT_FLASH_NEW_FW_ADDR = 0x000000;
constexpr uint32_t EXT_FLASH_NEW_FW_SIZE = 128 * 1024;
constexpr uint32_t EXT_FLASH_BACKUP_FW_ADDR = 0x020000;
constexpr uint32_t EXT_FLASH_BACKUP_FW_SIZE = 128 * 1024;
}

namespace OTAFlags {
constexpr uint32_t UPDATE_REQUEST = 0x5AA5F00D;
constexpr uint32_t ROLLBACK_REQUEST = 0xDEADBEEF;
constexpr uint32_t NONE = 0xFFFFFFFF;
}
}
