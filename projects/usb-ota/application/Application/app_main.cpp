/**
 * @file app_main.cpp
 * @brief APP Main Application Implementation
 * @author Claude Code
 *
 * Features:
 * - RGB LED status indication
 * - USB CDC firmware download
 * - OTA update trigger
 */

#include "app_main.h"
#include "BootloaderOTA.hpp"
#include "gpio.h" // For GPIO functions
#include "main.h"
#include "rgb.h"
#include "tim.h" // For htim4
#include "tusb.h"
#include "w25q64.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>


using namespace Bootloader;

// ============================================================================
// RGB LED Controller
// ============================================================================

namespace RGB {
enum class Status {
  RUNNING,       // Green slow blink (1Hz) - Normal operation
  USB_CONNECTED, // Blue solid - USB connected
  RECEIVING_FW,  // Yellow fast blink (5Hz) - Receiving firmware
  WRITING_FLASH, // Orange blink (2Hz) - Writing to flash
  PREPARING_OTA, // Purple fast blink - Preparing OTA update
  ERROR          // Red fast blink - Error state
};

static Status current_status = Status::RUNNING;
static uint32_t timer_counter = 0;
static bool led_state = false;

void Init() {
  // Start TIM4 base timer (required for PWM to work)
  HAL_TIM_Base_Start(&htim4);

  light_power = 1;
  all_rgb(NUM_END, NUM_START, BLACK);
  rgb_flush();
}

void SetStatus(Status status) {
  current_status = status;
  timer_counter = 0;
  led_state = false;
}

void Update() {
  timer_counter++;

  switch (current_status) {
  case Status::RUNNING:
    // YELLOW slow blink: 500ms on, 500ms off
    if (timer_counter >= 500) {
      timer_counter = 0;
      led_state = !led_state;
      set_onergb_color(led_state ? CRIMSON : BLACK, 0);
      rgb_flush();
    }
    break;

  case Status::USB_CONNECTED:
    // Blue solid - only set once when entering this state
    if (timer_counter == 0) {
      set_onergb_color(BLUE, 0);
      rgb_flush();
    }
    timer_counter++; // Keep counting to prevent re-entry
    break;

  case Status::RECEIVING_FW:
    // Yellow fast blink: 100ms on, 100ms off
    if (timer_counter >= 100) {
      timer_counter = 0;
      led_state = !led_state;
      set_onergb_color(led_state ? YELLOW : BLACK, 0);
      rgb_flush();
    }
    break;

  case Status::WRITING_FLASH:
    // Orange blink: 250ms on, 250ms off
    if (timer_counter >= 250) {
      timer_counter = 0;
      led_state = !led_state;
      set_onergb_color(led_state ? ORANGE : BLACK, 0);
      rgb_flush();
    }
    break;

  case Status::PREPARING_OTA:
    // Purple fast blink: 100ms on, 100ms off
    if (timer_counter >= 100) {
      timer_counter = 0;
      led_state = !led_state;
      set_onergb_color(led_state ? MAGENTA : BLACK, 0);
      rgb_flush();
    }
    break;

  case Status::ERROR:
    // Red fast blink: 100ms on, 100ms off
    if (timer_counter >= 100) {
      timer_counter = 0;
      led_state = !led_state;
      set_onergb_color(led_state ? RED : BLACK, 0);
      rgb_flush();
    }
    break;
  }
}
} // namespace RGB

// ============================================================================
// USB Firmware Update Handler
// ============================================================================

namespace FirmwareUpdate {
enum class State { IDLE, RECEIVING_DATA, VERIFYING, READY_TO_INSTALL };

static State state = State::IDLE;
static uint32_t firmware_size = 0;
static uint32_t firmware_version = 0;
static uint32_t bytes_received = 0;
static uint8_t write_buffer[256];
static uint16_t write_buffer_idx = 0;
static char cmd_buffer[128];
static uint16_t cmd_buffer_idx = 0;
static uint32_t last_progress_bytes = 0;

void SendUSBString(const char *str) {
  if (tud_cdc_connected()) {
    tud_cdc_write_str(str);
    tud_cdc_write_flush();
  }
}

void Reset() {
  state = State::IDLE;
  firmware_size = 0;
  firmware_version = 0;
  bytes_received = 0;
  write_buffer_idx = 0;
  cmd_buffer_idx = 0;
  last_progress_bytes = 0;
  RGB::SetStatus(RGB::Status::RUNNING);
}

void HandleCommand(const char *cmd) {
  if (strncmp(cmd, "FW_START", 8) == 0) {
    // Parse: FW_START <size> <version>
    uint32_t size = 0, version = 1;
    if (sscanf(cmd, "FW_START %lu %lu", &size, &version) >= 1) {
      if (size == 0 || size > FlashLayout::APP_MAX_SIZE) {
        SendUSBString("ERROR:Invalid firmware size\r\n");
        return;
      }

      // Erase external flash sectors
      RGB::SetStatus(RGB::Status::WRITING_FLASH);
      uint32_t sectors = (size + sizeof(FirmwareHeader) + 4095) / 4096;
      for (uint32_t i = 0; i < sectors; i++) {
        W25Q64::EraseSector(i * 4096); // Erase 4KB sector
      }

      firmware_size = size;
      firmware_version = version;
      bytes_received = 0;
      write_buffer_idx = 0;
      last_progress_bytes = 0;
      state = State::RECEIVING_DATA;

      RGB::SetStatus(RGB::Status::RECEIVING_FW);
      SendUSBString("OK\r\n");
    } else {
      SendUSBString("ERROR:Invalid format\r\n");
    }
  } else if (strcmp(cmd, "FW_VERIFY") == 0) {
    if (state == State::RECEIVING_DATA && bytes_received == firmware_size) {
      state = State::VERIFYING;
      RGB::SetStatus(RGB::Status::WRITING_FLASH);

      // Flush remaining buffer
      if (write_buffer_idx > 0) {
        uint32_t addr = FlashLayout::EXT_FLASH_NEW_FW_ADDR +
                        sizeof(FirmwareHeader) + bytes_received -
                        write_buffer_idx;
        // Write in 256-byte pages
        for (uint16_t i = 0; i < write_buffer_idx; i += 256) {
          uint16_t chunk =
              (write_buffer_idx - i) > 256 ? 256 : (write_buffer_idx - i);
          W25Q64::WritePage(addr + i, &write_buffer[i], chunk);
        }
        write_buffer_idx = 0;
      }

      // Calculate CRC32 by reading from external flash
      uint8_t temp_buffer[256];
      uint32_t calculated_crc = 0xFFFFFFFF;
      uint32_t addr =
          FlashLayout::EXT_FLASH_NEW_FW_ADDR + sizeof(FirmwareHeader);

      char debug_msg[128];
      snprintf(debug_msg, sizeof(debug_msg),
               "DEBUG:Calculating CRC for %lu bytes\r\n", firmware_size);
      SendUSBString(debug_msg);

      for (uint32_t i = 0; i < firmware_size; i += 256) {
        uint32_t chunk = (firmware_size - i) > 256 ? 256 : (firmware_size - i);
        W25Q64::ReadData(addr + i, temp_buffer, chunk);
        // Update CRC32 (simple implementation - should use proper CRC32 update)
        for (uint32_t j = 0; j < chunk; j++) {
          calculated_crc = calculated_crc ^ temp_buffer[j];
          for (int k = 0; k < 8; k++) {
            calculated_crc =
                (calculated_crc >> 1) ^ (0xEDB88320 & -(calculated_crc & 1));
          }
        }
      }
      calculated_crc = ~calculated_crc;

      snprintf(debug_msg, sizeof(debug_msg),
               "DEBUG:Calculated CRC32=0x%08lX\r\n", calculated_crc);
      SendUSBString(debug_msg);

      // Create and write firmware header
      FirmwareHeader header;
      header.magic = FIRMWARE_MAGIC;
      header.version = firmware_version;
      header.size = firmware_size;
      header.crc32 = calculated_crc;
      memset(header.reserved, 0, sizeof(header.reserved));

      W25Q64::WritePage(FlashLayout::EXT_FLASH_NEW_FW_ADDR, (uint8_t *)&header,
                        sizeof(header));

      // Verify written header
      FirmwareHeader verify_header;
      W25Q64::ReadData(FlashLayout::EXT_FLASH_NEW_FW_ADDR,
                       (uint8_t *)&verify_header, sizeof(verify_header));

      // Check verification
      bool verify_ok = (verify_header.magic == FIRMWARE_MAGIC &&
                        verify_header.crc32 == calculated_crc);

      // Send result immediately
      if (verify_ok) {
        state = State::READY_TO_INSTALL;
        RGB::SetStatus(RGB::Status::USB_CONNECTED);
        SendUSBString("VERIFY_OK\r\n");
      } else {
        // Send debug info only on failure
        snprintf(debug_msg, sizeof(debug_msg),
                 "DEBUG:Expected CRC=0x%08lX Got=0x%08lX\r\n", calculated_crc,
                 verify_header.crc32);
        SendUSBString(debug_msg);
        Reset();
        RGB::SetStatus(RGB::Status::ERROR);
        SendUSBString("VERIFY_FAILED\r\n");
      }
    } else {
      SendUSBString("ERROR:Not ready for verification\r\n");
    }
  } else if (strcmp(cmd, "FW_INSTALL") == 0) {
    if (state == State::READY_TO_INSTALL) {
      SendUSBString("INSTALLING\r\n");
      HAL_Delay(100);

      RGB::SetStatus(RGB::Status::PREPARING_OTA);
      HAL_Delay(500);

      // Trigger OTA update
      OTAManager::GetInstance().SetFlag(OTAFlags::UPDATE_REQUEST);
      HAL_Delay(100);

      // Software reset
      NVIC_SystemReset();
    } else {
      SendUSBString("ERROR:Firmware not ready\r\n");
    }
  } else if (strcmp(cmd, "FW_ABORT") == 0) {
    Reset();
    SendUSBString("ABORTED\r\n");
  } else {
    SendUSBString("ERROR:Unknown command\r\n");
  }
}

void ProcessData(const uint8_t *data, uint16_t len) {
  if (state == State::RECEIVING_DATA && bytes_received < firmware_size) {
    // Binary data mode - only when we haven't received all data yet
    for (uint16_t i = 0; i < len && bytes_received < firmware_size; i++) {
      write_buffer[write_buffer_idx++] = data[i];
      bytes_received++;

      // Flush buffer when full (256 bytes)
      if (write_buffer_idx >= 256) {
        uint32_t addr = FlashLayout::EXT_FLASH_NEW_FW_ADDR +
                        sizeof(FirmwareHeader) + bytes_received -
                        write_buffer_idx;

        // W25Q64 page write: must not cross 256-byte page boundary
        // Calculate how many bytes we can write to current page
        uint32_t page_offset = addr & 0xFF; // Offset within current page
        uint32_t bytes_to_page_end = 256 - page_offset;

        if (write_buffer_idx <= bytes_to_page_end) {
          // All data fits in current page
          W25Q64::WritePage(addr, write_buffer, write_buffer_idx);
        } else {
          // Need to split across page boundary
          // Write first part to current page
          W25Q64::WritePage(addr, write_buffer, bytes_to_page_end);
          // Write second part to next page
          W25Q64::WritePage(addr + bytes_to_page_end,
                            &write_buffer[bytes_to_page_end],
                            write_buffer_idx - bytes_to_page_end);
        }
        write_buffer_idx = 0;
      }

      // Send progress every 4KB
      if (bytes_received - last_progress_bytes >= 4096) {
        char progress[64];
        snprintf(progress, sizeof(progress), "PROGRESS:%lu/%lu\r\n",
                 bytes_received, firmware_size);
        SendUSBString(progress);
        last_progress_bytes = bytes_received;
      }
    }

    // Check if download complete
    if (bytes_received >= firmware_size) {
      SendUSBString("DOWNLOAD_COMPLETE\r\n");
    }
  } else {
    // Command mode - look for \r or \n
    for (uint16_t i = 0; i < len; i++) {
      char c = data[i];

      if (c == '\r' || c == '\n') {
        if (cmd_buffer_idx > 0) {
          cmd_buffer[cmd_buffer_idx] = '\0';
          HandleCommand(cmd_buffer);
          cmd_buffer_idx = 0;
        }
      } else if (cmd_buffer_idx < sizeof(cmd_buffer) - 1) {
        cmd_buffer[cmd_buffer_idx++] = c;
      }
    }
  }
}

void Update() {
  // Check USB connection
  static bool was_connected = false;
  bool is_connected = tud_cdc_connected();

  if (is_connected && !was_connected) {
    // USB just connected
    RGB::SetStatus(RGB::Status::USB_CONNECTED);
    SendUSBString("\r\n=== STM32G431 Firmware Update Ready ===\r\n");
    SendUSBString("Commands:\r\n");
    SendUSBString("  FW_START <size> <version> - Start firmware download\r\n");
    SendUSBString("  <binary data>             - Send firmware data\r\n");
    SendUSBString("  FW_VERIFY                 - Verify firmware\r\n");
    SendUSBString("  FW_INSTALL                - Install and reboot\r\n");
    SendUSBString("  FW_ABORT                  - Abort download\r\n");
  } else if (!is_connected && was_connected) {
    // USB disconnected
    if (state != State::READY_TO_INSTALL) {
      Reset();
    } else {
      RGB::SetStatus(RGB::Status::RUNNING);
    }
  }

  was_connected = is_connected;

  // Process incoming USB data
  if (tud_cdc_available()) {
    uint8_t buf[64];
    uint32_t count = tud_cdc_read(buf, sizeof(buf));
    if (count > 0) {
      ProcessData(buf, count);
    }
  }
}
} // namespace FirmwareUpdate

// ============================================================================
// Public APP Interface
// ============================================================================

bool APP_Init(void) {
  // Vector table offset is already set in main() before HAL_Init()
  // SCB->VTOR = 0x08006000;  // <-- Already done in main.c

  // Disable motor driver (nSLEEP pin)
  HAL_GPIO_WritePin(SLEEP_GPIO_Port, SLEEP_Pin, GPIO_PIN_RESET);

  // Initialize RGB LED
  RGB::Init();

  // Test RGB hardware: Flash RED 3 times
  for (int i = 0; i < 3; i++) {
    set_onergb_color(RED, 0);
    rgb_flush();
    HAL_Delay(200);
    set_onergb_color(BLACK, 0);
    rgb_flush();
    HAL_Delay(200);
  }

  // Initialize external Flash
  if (!W25Q64::Init()) {
    // Flash init failed - show ERROR status
    RGB::SetStatus(RGB::Status::ERROR);
    return false;
  }

  // Flash init OK - show YELLOW briefly then start normal operation
  set_onergb_color(YELLOW, 0);
  rgb_flush();
  HAL_Delay(500);

  // Start normal operation
  RGB::SetStatus(RGB::Status::RUNNING);

  return true;
}

void APP_Loop(void) {
  // Update USB firmware handler
  FirmwareUpdate::Update();
}

void APP_Tick_1ms(void) {
  // Update RGB LED
  RGB::Update();
}
