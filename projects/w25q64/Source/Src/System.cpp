// System.cpp
#include "MotorComm.hpp"
#include "main.h"
#include "w25q64.h"
#include <cmath>

// 测试用全局变量
uint32_t g_flash_id = 0;
uint8_t g_write_buffer[256];
uint8_t g_read_buffer[256];
bool g_flash_test_ok = false;
uint8_t g_status_reg = 0;  // 新增：用于调试

extern "C" void System_Start(void) {
  MotorComm::Slave::init();
  MotorComm::Slave::registerMotorID(0x101);
  MotorComm::Slave::registerMotorID(0x102);
  MotorComm::Slave::registerMotorID(0x103);

  // ========== W25Q64 Flash 测试代码 ==========
  HAL_Delay(100);  // 等待系统稳定
  
  // 1. 初始化Flash
  if (W25Q64::Init()) {
    g_flash_test_ok = true;
    
    // 2. 读取Flash ID
    g_flash_id = W25Q64::ReadID();
    // 正常应该读到: 0xEF4017 (EF=Winbond, 4017=W25Q64)
    
    // 2.5 读取状态寄存器（用于调试）
    g_status_reg = W25Q64::ReadStatusReg1();
    
    // 3. 准备测试数据
    for (int i = 0; i < 256; i++) {
      g_write_buffer[i] = i+1;  // 0, 1, 2, ..., 255
    }
    
    // 4. 擦除第一个扇区（地址0x000000）
    W25Q64::EraseSector(0x000000);
    
    // 5. 写入一页数据（256字节）
    W25Q64::WritePage(0x000000, g_write_buffer, 256);
    
    // 6. 读取数据
    W25Q64::ReadData(0x000000, g_read_buffer, 256);
    
    // 7. 验证数据
    bool verify_ok = true;
    for (int i = 0; i < 256; i++) {
      if (g_read_buffer[i] != g_write_buffer[i]) {
        verify_ok = false;
        break;
      }
    }
    
    if (verify_ok) {
      g_flash_test_ok = true;
    } else {
      g_flash_test_ok = false;
    }
  } else {
    g_flash_test_ok = false;
  }
  // ========== Flash 测试代码结束 ==========
}

extern "C" void App_Run(void) {
  // 这里可以放其他代码
}
