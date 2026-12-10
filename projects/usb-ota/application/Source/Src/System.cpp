// System.cpp

#include "main.h"
#include "w25q64.h"
#include "rgb.h"  // WS2812B RGB LED驱动
#include <cmath>
#include "BootloaderOTA.hpp"

using namespace Bootloader;

// 测试用全局变量
uint32_t g_flash_id = 0;
uint8_t g_write_buffer[256];
uint8_t g_read_buffer[256];
bool g_flash_test_ok = false;
uint8_t g_status_reg = 0;  // 新增：用于调试

// RGB LED控制命名空间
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

    inline void Off() { Show(BLACK); }

    void Blink(uint32_t times, uint32_t delay_ms, RGB_Color_TypeDef color) {
        for (uint32_t i = 0; i < times; i++) {
            Show(color);
            HAL_Delay(delay_ms);
            Off();
            HAL_Delay(delay_ms);
        }
    }
}

// nSLEEP引脚控制
namespace MotorDriver {
    inline void Disable() {
        HAL_GPIO_WritePin(SLEEP_GPIO_Port, SLEEP_Pin, GPIO_PIN_RESET);
    }
}

// OTA状态指示
class OTAIndicator {
public:
    static void Updating() {
        LED::Blink(3, 300, BLUE);
    }

    static void Success() {
        LED::Blink(3, 100, GREEN);
    }

    static void Failed() {
        LED::Blink(10, 100, RED);
    }

    static void Rolling_back() {
        LED::Blink(5, 100, YELLOW);
    }

    static void AppInvalid() {
        while (true) {
            LED::Show(RED);
            HAL_Delay(50);
            LED::Off();
            HAL_Delay(50);
        }
    }
};

// 超时配置
constexpr uint32_t BOOT_TIMEOUT_MS = 1000;

extern "C" void System_Start(void) {
    // ========== 2. 关键硬件配置 ==========
    // 拉低nSLEEP引脚，禁用电机驱动器（防止误启动！）
    MotorDriver::Disable();

    // 初始化RGB LED
    LED::Init();

    // LED指示Bootloader启动 - 显示青色200ms
    LED::Show(CYAN);
    HAL_Delay(200);
    LED::Off();

    // ========== 3. 初始化OTA模块 ==========
    auto& ota = OTAManager::GetInstance();
    OTAResult result = ota.Init();

    // ========== 4. 检查OTA标志并执行更新 ==========
    if (result == OTAResult::OK) {
        // 外部Flash初始化成功，检查OTA标志
        uint32_t ota_flag = ota.GetFlag();

        if (ota_flag == OTAFlags::UPDATE_REQUEST) {
            // 固件更新请求
            OTAIndicator::Updating();

            result = ota.CheckAndUpdate();

            if (result == OTAResult::OK) {
                OTAIndicator::Success();
            } else {
                OTAIndicator::Failed();
                // 失败后仍尝试跳转APP（可能已恢复备份）
            }

        } else if (ota_flag == OTAFlags::ROLLBACK_REQUEST) {
            // 回滚请求
            OTAIndicator::Rolling_back();

            result = ota.CheckAndUpdate();  // 内部会调用恢复备份

            if (result == OTAResult::OK) {
                LED::Blink(2, 200, GREEN);
            } else {
                OTAIndicator::Failed();
            }

        } else {
            // 无OTA请求，正常启动
            // 可选：等待一小段时间，检查是否有按键强制进入更新模式
            uint32_t timeout = HAL_GetTick() + BOOT_TIMEOUT_MS;
            while (HAL_GetTick() < timeout) {
                // 可以在这里检查按键或其他触发条件
                // 例如：if (按键按下) { 进入特殊模式 }
            }
        }
    } else {
        // 外部Flash初始化失败，快速闪烁LED提示错误
        OTAIndicator::Failed();
        // 即使Flash失败也尝试跳转到APP
    }

    // ========== 5. 跳转到APP ==========
    // LED显示紫色100ms表示准备跳转
    LED::Show(MAGENTA);
    HAL_Delay(100);
    LED::Off();

    // 关闭HAL库（可选）
    HAL_DeInit();

    // 跳转到APP
    ota.JumpToApp();

    // ========== 6. 如果跳转失败，进入死循环 ==========
    // 如果执行到这里说明APP无效或跳转失败
    OTAIndicator::AppInvalid();

    // 永远不会执行到这里
}

extern "C" void App_Run(void) {
  // 这里可以放其他代码
}
