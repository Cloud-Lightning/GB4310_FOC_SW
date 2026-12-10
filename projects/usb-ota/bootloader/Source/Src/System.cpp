#include "main.h"
#include "w25q64.h"
#include "rgb.h"
#include "BootloaderOTA.hpp"

using namespace Bootloader;

uint32_t g_flash_id = 0;
uint8_t g_write_buffer[256];
uint8_t g_read_buffer[256];
bool g_flash_test_ok = false;
uint8_t g_status_reg = 0;

namespace LED {
inline void Init() {
  light_power = 1;
  all_rgb(NUM_END, NUM_START, BLACK);
  rgb_flush();
}

inline void Show(RGB_Color_TypeDef color) {
  set_onergb_color(color, 0);
  rgb_flush();
}

inline void Off() {
  Show(BLACK);
}

void Blink(uint32_t times, uint32_t delay_ms, RGB_Color_TypeDef color) {
  for (uint32_t i = 0; i < times; i++) {
    Show(color);
    HAL_Delay(delay_ms);
    Off();
    HAL_Delay(delay_ms);
  }
}

void SelfTest() {
  Show(RED);
  HAL_Delay(160);
  Off();
  HAL_Delay(60);

  Show(GREEN);
  HAL_Delay(160);
  Off();
  HAL_Delay(60);

  Show(BLUE);
  HAL_Delay(160);
  Off();
  HAL_Delay(60);
}
} // namespace LED

namespace MotorDriver {
inline void Disable() {
  HAL_GPIO_WritePin(SLEEP_GPIO_Port, SLEEP_Pin, GPIO_PIN_RESET);
}
} // namespace MotorDriver

class OTAIndicator {
public:
  static void Updating() {
    LED::Blink(2, 120, BLUE);
    HAL_Delay(520);
  }

  static void Success() {
    LED::Blink(3, 100, GREEN);
  }

  static void Failed() {
    LED::Blink(3, 80, RED);
    HAL_Delay(400);
  }

  static void RollingBack() {
    LED::Blink(2, 120, RED);
    HAL_Delay(520);
  }

  static void AppInvalid() {
    while (true) {
      Failed();
    }
  }
};

constexpr uint32_t BOOT_TIMEOUT_MS = 1000;

static bool AppVectorLooksValid(uint32_t app_stack) {
  return app_stack != 0xFFFFFFFFU && app_stack != 0x00000000U &&
         (app_stack & 0xFFFE0000U) == 0x20000000U;
}

extern "C" void System_Start(void) {
  MotorDriver::Disable();

  LED::Init();
  LED::SelfTest();

  auto &ota = OTAManager::GetInstance();
  OTAResult result = ota.Init();

  if (result == OTAResult::OK) {
    uint32_t ota_flag = ota.GetFlag();

    if (ota_flag == OTAFlags::UPDATE_REQUEST) {
      OTAIndicator::Updating();
      result = ota.CheckAndUpdate();
      if (result == OTAResult::OK) {
        OTAIndicator::Success();
      } else {
        OTAIndicator::Failed();
      }
    } else if (ota_flag == OTAFlags::ROLLBACK_REQUEST) {
      OTAIndicator::RollingBack();
      result = ota.CheckAndUpdate();
      if (result == OTAResult::OK) {
        LED::Blink(2, 200, GREEN);
      } else {
        OTAIndicator::Failed();
      }
    } else {
      uint32_t timeout = HAL_GetTick() + BOOT_TIMEOUT_MS;
      while (HAL_GetTick() < timeout) {
      }
    }
  } else {
    OTAIndicator::Failed();
  }

  uint32_t app_stack = *((volatile uint32_t *)FlashLayout::APP_START_ADDR);
  if (!AppVectorLooksValid(app_stack)) {
    OTAIndicator::Failed();
    OTAIndicator::AppInvalid();
  }

  LED::Blink(2, 80, GREEN);

  HAL_DeInit();

  SysTick->CTRL = 0;
  SysTick->LOAD = 0;
  SysTick->VAL = 0;

  __disable_irq();
  ota.JumpToApp();

  OTAIndicator::AppInvalid();
}

extern "C" void App_Run(void) {
}
