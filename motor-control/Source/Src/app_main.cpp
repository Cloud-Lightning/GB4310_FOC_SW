#ifdef GB4310_MUSIC_TEST
#include "music_command.hpp"
#endif
/**
 * @file app_main.cpp
 * @brief APP Main Application Implementation with OTA Support
 */

#include "app_main.h"

#include "BootloaderOTA.hpp"
#include "Communication.hpp"
#include "ConfigManager.hpp"
#include "Flash.hpp"
#include "Gpio.hpp"
#include "Reset.hpp"
#include "Time.hpp"
#include "Watchdog.hpp"
#include "bsp_time.h"
#include "bsp_usb.h"
#include "rgb.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

using namespace Bootloader;

extern "C" {
void CDCProtocol_ProcessCommand(const char *cmd_str, uint16_t len);
void CDCProtocol_PeriodicUpdate(void);
}

namespace AppDiag {
enum InitError : uint8_t {
  INIT_OK = 0,
  INIT_WATCHDOG_FAILED = 1,
  INIT_FLASH_FAILED = 2,
};

static bool init_ok = false;
static InitError init_error = INIT_OK;
} // namespace AppDiag

namespace RGB {
enum class Status {
  RUNNING,
  USB_CONNECTED,
  RECEIVING_FW,
  WRITING_FLASH,
  PREPARING_OTA,
  ERROR
};

static Status current_status = Status::RUNNING;
static uint32_t status_start_time = 0;
static bool last_led_on = false;
static Status last_rendered_status = Status::ERROR;

struct BlinkPattern {
  RGB_Color_TypeDef color;
  uint8_t pulses;
  uint16_t on_ms;
  uint16_t off_ms;
  uint16_t cycle_ms;
};

static uint8_t GetNodeIdPulseCount() {
  uint8_t node_id = MotorComm::Slave::getNodeId();
  if (node_id < MotorComm::NODE_ID_MIN || node_id > MotorComm::NODE_ID_MAX) {
    node_id = MotorComm::NODE_ID_MIN;
  }
  return node_id;
}

static BlinkPattern GetPattern(Status status) {
  switch (status) {
  case Status::RUNNING:
    return {GREEN, GetNodeIdPulseCount(), 120, 180, 2200};
  case Status::USB_CONNECTED:
    return {BLUE, GetNodeIdPulseCount(), 120, 180, 2200};
  case Status::RECEIVING_FW:
    return {BLUE, 2, 100, 150, 1000};
  case Status::WRITING_FLASH:
    return {BLUE, 3, 80, 120, 1000};
  case Status::PREPARING_OTA:
    return {GREEN, 3, 80, 120, 1000};
  case Status::ERROR:
  default:
    return {RED, 3, 80, 120, 1000};
  }
}

static bool PatternIsOn(const BlinkPattern &pattern, uint32_t elapsed_ms) {
  uint32_t t = elapsed_ms % pattern.cycle_ms;
  uint32_t pulse_span = pattern.on_ms + pattern.off_ms;

  if (t >= (uint32_t)pattern.pulses * pulse_span) {
    return false;
  }
  return (t % pulse_span) < pattern.on_ms;
}

void Init() {
  light_power = 1;
  set_onergb_color(BLACK, 0);
  rgb_flush();
  status_start_time = bsp_time_millis();
  last_led_on = false;
  last_rendered_status = Status::ERROR;
}

void SetStatus(Status status) {
  if (current_status == status) {
    return;
  }
  current_status = status;
  status_start_time = bsp_time_millis();
  last_rendered_status = Status::ERROR;
}

void Update() {
  BlinkPattern pattern = GetPattern(current_status);
  bool led_on = PatternIsOn(pattern, bsp_time_millis() - status_start_time);

  if (last_rendered_status != current_status || last_led_on != led_on) {
    set_onergb_color(led_on ? pattern.color : BLACK, 0);
    rgb_flush();
    last_led_on = led_on;
    last_rendered_status = current_status;
  }
}

uint8_t GetStatusCode() { return static_cast<uint8_t>(current_status); }
} // namespace RGB

namespace IndicatorUtil {
struct PulsePattern {
  RGB_Color_TypeDef color;
  uint8_t pulses;
  uint16_t on_ms;
  uint16_t off_ms;
  uint16_t pause_ms;
};

static void ShowColor(const RGB_Color_TypeDef &color) {
  set_onergb_color(color, 0);
  rgb_flush();
}

static bool RenderPulsePattern(const PulsePattern &pattern, uint32_t elapsed_ms,
                               bool repeat) {
  const uint32_t pulse_span_ms =
      (uint32_t)pattern.on_ms + (uint32_t)pattern.off_ms;
  const uint32_t active_ms = (uint32_t)pattern.pulses * pulse_span_ms;
  const uint32_t cycle_ms = active_ms + (uint32_t)pattern.pause_ms;

  if (cycle_ms == 0U) {
    ShowColor(BLACK);
    return false;
  }

  if (!repeat && elapsed_ms >= cycle_ms) {
    ShowColor(BLACK);
    return false;
  }

  const uint32_t t = repeat ? (elapsed_ms % cycle_ms) : elapsed_ms;
  const bool led_on = (t < active_ms) && ((t % pulse_span_ms) < pattern.on_ms);

  ShowColor(led_on ? pattern.color : BLACK);
  return true;
}
} // namespace IndicatorUtil

namespace CanIdConfig {
enum class State {
  IDLE,
  ENTRY_PROMPT,
  WAITING_FOR_CLICKS,
  SUCCESS,
  ERROR
};

enum class ErrorReason {
  NONE,
  INVALID_COUNT,
  SAVE_FAILED
};

struct KeyEvent {
  bool short_press = false;
  bool long_press = false;
  bool very_long_press = false;
};

static constexpr uint32_t DEBOUNCE_MS = 30U;
static constexpr uint32_t LONG_PRESS_MS = 1200U;
static constexpr uint32_t VERY_LONG_PRESS_MS = 6000U;
static constexpr uint32_t ENTRY_PROMPT_MS = 450U;
static constexpr uint32_t ENTRY_PROMPT_ON_MS = 180U;
static constexpr uint32_t CLICK_IDLE_COMMIT_MS = 1800U;
static constexpr uint32_t ENTRY_CANCEL_MS = 3000U;
static constexpr uint32_t SUCCESS_SOLID_MS = 1000U;
static constexpr uint32_t ERROR_BLINK_DURATION_MS = 1200U;

static State state = State::IDLE;
static uint8_t current_node_id = MotorComm::NODE_ID_MIN;
static uint8_t click_count = 0U;
static bool key_raw_pressed = false;
static bool key_stable_pressed = false;
static uint32_t key_last_change_ms = 0;
static uint32_t key_pressed_since_ms = 0;
static bool key_long_reported = false;
static bool key_very_long_reported = false;
static uint32_t state_start_ms = 0;
static uint32_t last_click_ms = 0;
static ErrorReason error_reason = ErrorReason::NONE;

static uint8_t NormalizeNodeId(uint8_t node_id) {
  if (node_id < MotorComm::NODE_ID_MIN || node_id > MotorComm::NODE_ID_MAX) {
    return MotorComm::NODE_ID_MIN;
  }
  return node_id;
}

static void ShowOff() { IndicatorUtil::ShowColor(BLACK); }

static bool IsKeyPressedRaw() {
  static const Gpio key(GpioId::Key);
  return !key.read();
}

static KeyEvent PollKey(uint32_t now_ms) {
  KeyEvent event;
  const bool raw_pressed = IsKeyPressedRaw();

  if (raw_pressed != key_raw_pressed) {
    key_raw_pressed = raw_pressed;
    key_last_change_ms = now_ms;
  }

  if ((now_ms - key_last_change_ms) >= DEBOUNCE_MS &&
      raw_pressed != key_stable_pressed) {
    key_stable_pressed = raw_pressed;
    if (key_stable_pressed) {
      key_pressed_since_ms = now_ms;
      key_long_reported = false;
      key_very_long_reported = false;
    } else if (!key_long_reported) {
      event.short_press = true;
    }
  }

  if (key_stable_pressed && !key_long_reported &&
      (now_ms - key_pressed_since_ms) >= LONG_PRESS_MS) {
    key_long_reported = true;
    event.long_press = true;
  }

  if (key_stable_pressed && !key_very_long_reported &&
      (now_ms - key_pressed_since_ms) >= VERY_LONG_PRESS_MS) {
    key_very_long_reported = true;
    event.very_long_press = true;
  }

  return event;
}

static void EnterEntryPrompt(uint32_t now_ms) {
  click_count = 0U;
  state = State::ENTRY_PROMPT;
  state_start_ms = now_ms;
  last_click_ms = now_ms;
  error_reason = ErrorReason::NONE;
  IndicatorUtil::ShowColor(BLUE);
}

static void EnterWaitingForClicks(uint32_t now_ms) {
  state = State::WAITING_FOR_CLICKS;
  state_start_ms = now_ms;
  last_click_ms = now_ms;
  ShowOff();
}

static void ShowErrorNow(uint32_t now_ms, ErrorReason reason) {
  state = State::ERROR;
  state_start_ms = now_ms;
  error_reason = reason;
  IndicatorUtil::ShowColor(RED);
}

static void EnterSuccess(uint32_t now_ms, uint8_t node_id) {
  current_node_id = NormalizeNodeId(node_id);
  rgb_set_motor_id(current_node_id);
  state = State::SUCCESS;
  state_start_ms = now_ms;
  IndicatorUtil::ShowColor(BLUE);
}

static void SaveClickCount(uint32_t now_ms) {
  if (click_count < MotorComm::NODE_ID_MIN ||
      click_count > MotorComm::NODE_ID_MAX) {
    ShowErrorNow(now_ms, ErrorReason::INVALID_COUNT);
    return;
  }

  if (click_count == current_node_id) {
    EnterSuccess(now_ms, click_count);
    return;
  }

  const bool flash_ok = ConfigManager::SaveCANID(click_count);
  const bool runtime_ok =
      flash_ok && MotorComm::Slave::reconfigureNodeId(click_count);

  if (flash_ok && runtime_ok) {
    EnterSuccess(now_ms, click_count);
    return;
  }

  ShowErrorNow(now_ms, ErrorReason::SAVE_FAILED);
}

void Init() {
  static const Gpio key(GpioId::Key);
  (void)key.initInput(GpioPull::Up);

  current_node_id = NormalizeNodeId(MotorComm::Slave::getNodeId());
  rgb_set_motor_id(current_node_id);

  const uint32_t now_ms = Time::millis();
  key_raw_pressed = IsKeyPressedRaw();
  key_stable_pressed = key_raw_pressed;
  key_last_change_ms = now_ms;
  key_pressed_since_ms = key_stable_pressed ? now_ms : 0U;
  key_long_reported = false;
  key_very_long_reported = false;
}

bool Update() {
  const uint32_t now_ms = Time::millis();
  const KeyEvent event = PollKey(now_ms);

  if (event.very_long_press) {
    IndicatorUtil::ShowColor(RED);
    Time::delayMs(50);
    (void)Reset::systemReset();
    return true;
  }

  if (state == State::IDLE) {
    current_node_id = NormalizeNodeId(MotorComm::Slave::getNodeId());

    if (event.long_press) {
      EnterEntryPrompt(now_ms);
      return true;
    }
    return false;
  }

  if (state == State::ENTRY_PROMPT) {
    if ((now_ms - state_start_ms) >= ENTRY_PROMPT_MS) {
      EnterWaitingForClicks(now_ms);
      return true;
    }

    if ((now_ms - state_start_ms) < ENTRY_PROMPT_ON_MS) {
      IndicatorUtil::ShowColor(BLUE);
    } else {
      ShowOff();
    }
    return true;
  }

  if (state == State::WAITING_FOR_CLICKS) {
    if (event.short_press) {
      if (click_count >= MotorComm::NODE_ID_MAX) {
        ShowErrorNow(now_ms, ErrorReason::INVALID_COUNT);
        return true;
      }

      click_count++;
      last_click_ms = now_ms;
    }

    if (click_count == 0U) {
      if ((now_ms - state_start_ms) >= ENTRY_CANCEL_MS) {
        state = State::IDLE;
        return false;
      }

      ShowOff();
      return true;
    }

    if ((now_ms - last_click_ms) >= CLICK_IDLE_COMMIT_MS) {
      SaveClickCount(now_ms);
      if (state != State::WAITING_FOR_CLICKS) {
        return true;
      }
    }

    ShowOff();
    return true;
  }

  if (state == State::SUCCESS) {
    if ((now_ms - state_start_ms) >= SUCCESS_SOLID_MS) {
      state = State::IDLE;
      return false;
    }

    IndicatorUtil::ShowColor(BLUE);
    return true;
  }

  if ((now_ms - state_start_ms) >= ERROR_BLINK_DURATION_MS) {
    if (error_reason == ErrorReason::INVALID_COUNT) {
      EnterWaitingForClicks(now_ms);
      return true;
    }

    state = State::IDLE;
    return false;
  }

  if (error_reason == ErrorReason::INVALID_COUNT) {
    IndicatorUtil::RenderPulsePattern({RED, 2U, 100U, 120U, 400U},
                                      now_ms - state_start_ms, true);
  } else {
    IndicatorUtil::RenderPulsePattern({RED, 5U, 80U, 100U, 300U},
                                      now_ms - state_start_ms, true);
  }

  return true;
}
} // namespace CanIdConfig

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
static bool firmware_erase_pending = false;
static uint32_t firmware_erase_sectors = 0;
static uint32_t firmware_erase_next_sector = 0;
static uint32_t firmware_erase_started_ms = 0;

static void SendUSBString(const char *str) {
  if (str == nullptr || !bsp_usb_cdc_is_connected()) {
    return;
  }
  size_t len = strlen(str);
  size_t offset = 0;
  uint32_t start = bsp_time_millis();
  while (offset < len) {
    uint16_t chunk =
        static_cast<uint16_t>(((len - offset) > 64U) ? 64U : (len - offset));
    if (bsp_usb_cdc_write(reinterpret_cast<const uint8_t *>(str + offset),
                          chunk) == BSP_OK) {
      offset += chunk;
      start = bsp_time_millis();
    } else {
      bsp_usb_cdc_poll();
      if ((bsp_time_millis() - start) > 20U) {
        return;
      }
    }
  }
}

static void PollFirmwareErase() {
  if (!firmware_erase_pending || state != State::RECEIVING_DATA) {
    return;
  }

  uint8_t erase_budget = 2U;
  while (firmware_erase_next_sector < firmware_erase_sectors &&
         erase_budget > 0U) {
    W25Q64::EraseSector(firmware_erase_next_sector * 4096U);
    firmware_erase_next_sector++;
    erase_budget--;
  }

  if (firmware_erase_next_sector >= firmware_erase_sectors) {
    firmware_erase_pending = false;
    SendUSBString("ERASE_DONE\r\n");
    RGB::SetStatus(RGB::Status::RECEIVING_FW);
  } else {
    char erase_msg[48];
    snprintf(erase_msg, sizeof(erase_msg), "ERASE_PROGRESS:%lu/%lu\r\n",
             firmware_erase_next_sector, firmware_erase_sectors);
    SendUSBString(erase_msg);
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
  firmware_erase_pending = false;
  firmware_erase_sectors = 0;
  firmware_erase_next_sector = 0;
  firmware_erase_started_ms = 0;
  RGB::SetStatus(RGB::Status::RUNNING);
}

/**
 * @brief 手写十进制无符号整数解析（替代 sscanf）
 *
 * 为什么不用 sscanf：newlib-nano 的 scanf 家族实测占 1,416 B
 *   __ssvfiscanf_r 748（≡ __ssvfscanf_r，别名，只算一次）
 * + _scanf_i       488
 * + _scanf_chars   180
 * 而本工程唯一的调用点就是下面 FW_START 那一行，只为解析两个纯十进制
 * 无符号整数 —— 完全不值得为它背整个 scanf 家族。
 * （注意 sscanf ≡ siscanf 也是别名对，统计体积时别重复累加。）
 *
 * 语义与 sscanf(cmd, "FW_START %lu %lu", &a, &b) 对齐：
 *   - 跳过所有非数字字符（等价于原格式串里的空格分隔）
 *   - 最多取 2 个字段，返回成功取到的字段个数（0 / 1 / 2）
 *   - 只有 1 个字段时第二个字段保持调用方给的默认值
 *   - 超出 uint32 时饱和到 0xFFFFFFFF（不回绕成小值，避免把超大 size
 *     截断成"看起来合法"的尺寸而误写 FLASH）
 */
static uint8_t ParseUnsignedFields(const char *s, uint32_t *first,
                                   uint32_t *second) {
  uint8_t count = 0U;
  if (s == nullptr) {
    return 0U;
  }
  while (*s != '\0' && count < 2U) {
    if (*s >= '0' && *s <= '9') {
      uint32_t v = 0U;
      do {
        if (v > 429496729U) {
          v = 0xFFFFFFFFU; // 饱和
        } else {
          v = v * 10U + static_cast<uint32_t>(*s - '0');
        }
        s++;
      } while (*s >= '0' && *s <= '9');

      if (count == 0U) {
        *first = v;
      } else {
        *second = v;
      }
      count++;
    } else {
      s++;
    }
  }
  return count;
}

#ifdef GB4310_MUSIC_TEST
#include "music_command.hpp"
#endif
void HandleCommand(const char *cmd) {
#ifdef GB4310_MUSIC_TEST
  if (strcmp(cmd, "MUSIC_PLAY") == 0) {
    music_bench_request(true);
    SendUSBString("OK:MUSIC_REQUESTED\r\n");
  } else if (strcmp(cmd, "MUSIC_STOP") == 0 || strcmp(cmd, "STOP_FOC") == 0) {
    music_bench_request(false);
    SendUSBString("OK:STOP_REQUESTED\r\n");
  } else {
    SendUSBString("Use MUSIC_PLAY or MUSIC_STOP\r\n");
  }
  return;
#endif
  if (strncmp(cmd, "GET_", 4) == 0 ||
      strncmp(cmd, "START_MONITOR", 13) == 0 ||
      strncmp(cmd, "STOP_MONITOR", 12) == 0 ||
      strncmp(cmd, "START_WAVE", 10) == 0 ||
      strncmp(cmd, "STOP_WAVE", 9) == 0 ||
      strncmp(cmd, "START_VOFA_RAW", 14) == 0 ||
      strncmp(cmd, "STOP_VOFA_RAW", 13) == 0 ||
      strncmp(cmd, "SET_MODE", 8) == 0 ||
      strncmp(cmd, "SET_PARAM", 9) == 0 ||
      strncmp(cmd, "START_FOC", 9) == 0 ||
      strncmp(cmd, "STOP_FOC", 8) == 0 ||
      strncmp(cmd, "TEST_STATUS", 11) == 0 ||
      strncmp(cmd, "SAVE_CAN_ID", 11) == 0 ||
      strncmp(cmd, "SAVE_USER_ZERO", 14) == 0 ||
      strncmp(cmd, "SAVE_ZERO", 9) == 0) {
    CDCProtocol_ProcessCommand(cmd, (uint16_t)strlen(cmd));
    return;
  }

  if (strncmp(cmd, "FW_START", 8) == 0) {
    uint32_t size = 0;
    uint32_t version = 1;
    // ✅ 原为 sscanf(cmd, "FW_START %lu %lu", &size, &version)：协议里两个字段
    //    都是纯十进制无符号整数，用手写解析即可，省掉整个 scanf 家族（1,984 B）。
    //    返回 >= 1 的语义与 sscanf 完全一致（含"只给了 size"这一情形）。
    if (ParseUnsignedFields(cmd + 8, &size, &version) >= 1U) {
      if (size > FlashLayout::APP_MAX_SIZE) {
        SendUSBString("ERROR:Firmware too large\r\n");
        return;
      }

      firmware_size = size;
      firmware_version = version;
      bytes_received = 0;
      write_buffer_idx = 0;
      last_progress_bytes = 0;
      firmware_erase_sectors = (size + sizeof(FirmwareHeader) + 4095U) / 4096U;
      firmware_erase_next_sector = 0;
      firmware_erase_started_ms = bsp_time_millis();
      firmware_erase_pending = true;
      state = State::RECEIVING_DATA;

      RGB::SetStatus(RGB::Status::WRITING_FLASH);
      SendUSBString("OK\r\n");
      SendUSBString("ERASE_BEGIN\r\n");
    } else {
      SendUSBString("ERROR:Invalid format\r\n");
    }
  } else if (strcmp(cmd, "FW_VERIFY") == 0) {
    if (state == State::RECEIVING_DATA && bytes_received == firmware_size) {
      state = State::VERIFYING;
      RGB::SetStatus(RGB::Status::WRITING_FLASH);

      if (write_buffer_idx > 0) {
        uint32_t addr = FlashLayout::EXT_FLASH_NEW_FW_ADDR +
                        sizeof(FirmwareHeader) + bytes_received -
                        write_buffer_idx;
        for (uint16_t i = 0; i < write_buffer_idx; i += 256U) {
          uint16_t chunk =
              (uint16_t)(((write_buffer_idx - i) > 256U) ? 256U
                                                         : (write_buffer_idx - i));
          W25Q64::WritePage(addr + i, &write_buffer[i], chunk);
        }
        write_buffer_idx = 0;
      }

      uint8_t temp_buffer[256];
      uint32_t calculated_crc = 0xFFFFFFFFU;
      uint32_t addr =
          FlashLayout::EXT_FLASH_NEW_FW_ADDR + sizeof(FirmwareHeader);

      for (uint32_t i = 0; i < firmware_size; i += 256U) {
        uint32_t chunk = ((firmware_size - i) > 256U) ? 256U : (firmware_size - i);
        W25Q64::ReadData(addr + i, temp_buffer, chunk);
        for (uint32_t j = 0; j < chunk; j++) {
          calculated_crc = calculated_crc ^ temp_buffer[j];
          for (int k = 0; k < 8; k++) {
            calculated_crc =
                (calculated_crc >> 1) ^ (0xEDB88320U & -(int32_t)(calculated_crc & 1U));
          }
        }
      }
      calculated_crc = ~calculated_crc;

      FirmwareHeader header;
      header.magic = FIRMWARE_MAGIC;
      header.version = firmware_version;
      header.size = firmware_size;
      header.crc32 = calculated_crc;
      memset(header.reserved, 0, sizeof(header.reserved));

      W25Q64::WritePage(FlashLayout::EXT_FLASH_NEW_FW_ADDR,
                        reinterpret_cast<uint8_t *>(&header), sizeof(header));

      FirmwareHeader verify_header;
      W25Q64::ReadData(FlashLayout::EXT_FLASH_NEW_FW_ADDR,
                       reinterpret_cast<uint8_t *>(&verify_header),
                       sizeof(verify_header));

      bool verify_ok = (verify_header.magic == FIRMWARE_MAGIC &&
                        verify_header.crc32 == calculated_crc);

      if (verify_ok) {
        state = State::READY_TO_INSTALL;
        RGB::SetStatus(RGB::Status::USB_CONNECTED);
        SendUSBString("VERIFY_OK\r\n");
      } else {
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
      bsp_time_delay_ms(100);

      RGB::SetStatus(RGB::Status::PREPARING_OTA);
      bsp_time_delay_ms(500);

      OTAManager::GetInstance().SetFlag(OTAFlags::UPDATE_REQUEST);
      bsp_time_delay_ms(100);

      (void)Reset::systemReset();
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
    for (uint16_t i = 0; i < len && bytes_received < firmware_size; i++) {
      write_buffer[write_buffer_idx++] = data[i];
      bytes_received++;

      if (write_buffer_idx >= 256U) {
        uint32_t addr = FlashLayout::EXT_FLASH_NEW_FW_ADDR +
                        sizeof(FirmwareHeader) + bytes_received -
                        write_buffer_idx;

        uint32_t page_offset = addr & 0xFFU;
        uint32_t bytes_to_page_end = 256U - page_offset;

        if (write_buffer_idx <= bytes_to_page_end) {
          W25Q64::WritePage(addr, write_buffer, write_buffer_idx);
        } else {
          W25Q64::WritePage(addr, write_buffer, (uint16_t)bytes_to_page_end);
          W25Q64::WritePage(addr + bytes_to_page_end,
                            &write_buffer[bytes_to_page_end],
                            (uint16_t)(write_buffer_idx - bytes_to_page_end));
        }
        write_buffer_idx = 0;
      }

      if (bytes_received - last_progress_bytes >= 4096U) {
        char progress[64];
        snprintf(progress, sizeof(progress), "PROGRESS:%lu/%lu\r\n",
                 bytes_received, firmware_size);
        SendUSBString(progress);
        last_progress_bytes = bytes_received;
      }
    }

    if (bytes_received >= firmware_size) {
      SendUSBString("DOWNLOAD_COMPLETE\r\n");
    }
  } else {
    for (uint16_t i = 0; i < len; i++) {
      char c = (char)data[i];

      if (c == '\r' || c == '\n') {
        if (cmd_buffer_idx > 0) {
          cmd_buffer[cmd_buffer_idx] = '\0';
          HandleCommand(cmd_buffer);
          cmd_buffer_idx = 0;
        }
      } else if (cmd_buffer_idx < sizeof(cmd_buffer) - 1U) {
        cmd_buffer[cmd_buffer_idx++] = c;
      }
    }
  }
}

void Update() {
  static bool was_connected = false;
  bool is_connected = bsp_usb_cdc_is_connected();

  if (is_connected && !was_connected) {
    RGB::SetStatus(RGB::Status::USB_CONNECTED);
    SendUSBString("\r\n=== STM32G431 FOC Firmware Update Ready ===\r\n");
    SendUSBString("Commands:\r\n");
    SendUSBString("  FW_START <size> <version> - Start firmware download\r\n");
    SendUSBString("  <binary data>             - Send firmware data\r\n");
    SendUSBString("  FW_VERIFY                 - Verify firmware\r\n");
    SendUSBString("  FW_INSTALL                - Install and reboot\r\n");
    SendUSBString("  FW_ABORT                  - Abort download\r\n");
  } else if (!is_connected && was_connected) {
    if (state != State::READY_TO_INSTALL) {
      Reset();
    } else {
      RGB::SetStatus(RGB::Status::RUNNING);
    }
  }

  was_connected = is_connected;

  if (firmware_erase_pending) {
    PollFirmwareErase();
    CDCProtocol_PeriodicUpdate();
    return;
  }

  uint32_t available = bsp_usb_cdc_available();
  if (available > 0U) {
    uint8_t buf[64];
    uint32_t count =
        bsp_usb_cdc_read(buf, (available > sizeof(buf)) ? sizeof(buf) : available);
    if (count > 0U) {
      ProcessData(buf, (uint16_t)count);
    }
  }

  CDCProtocol_PeriodicUpdate();
}
} // namespace FirmwareUpdate

bool APP_Init(void) {
  RGB::Init();
  CanIdConfig::Init();
  AppDiag::init_ok = false;
  AppDiag::init_error = AppDiag::INIT_OK;

  Watchdog watchdog(WatchdogId::Main);
  if (watchdog.init(10000U) != Status::Ok) {
    AppDiag::init_error = AppDiag::INIT_WATCHDOG_FAILED;
    RGB::SetStatus(RGB::Status::ERROR);
    return false;
  }

  if (!W25Q64::Init()) {
    AppDiag::init_error = AppDiag::INIT_FLASH_FAILED;
    RGB::SetStatus(RGB::Status::ERROR);
    return false;
  }

  AppDiag::init_ok = true;
  RGB::SetStatus(RGB::Status::RUNNING);
  return true;
}

void APP_Loop(void) {
  Watchdog watchdog(WatchdogId::Main);
  (void)watchdog.refresh();

  FirmwareUpdate::Update();
  if (!CanIdConfig::Update()) {
    RGB::Update();
  }
}

void APP_Tick_1ms(void) {
  if (!CanIdConfig::Update()) {
    RGB::Update();
  }
}

extern "C" {

bool APP_IsInitOk(void) { return AppDiag::init_ok; }

uint8_t APP_GetInitErrorCode(void) {
  return static_cast<uint8_t>(AppDiag::init_error);
}

uint8_t APP_GetRgbStatusCode(void) { return RGB::GetStatusCode(); }

uint32_t APP_ReadExternalFlashId(void) { return W25Q64::ReadID(); }

bool APP_IsKeyPressed(void) {
  static const Gpio key(GpioId::Key);
  return !key.read();
}

}
