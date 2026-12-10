#ifndef W25Q64_H
#define W25Q64_H

#include "main.h"
#include "spi.h"

// W25Q64 指令集
#define W25Q64_WRITE_ENABLE 0x06      // 写使能指令
#define W25Q64_WRITE_DISABLE 0x04     // 写禁用指令
#define W25Q64_READ_STATUS_REG1 0x05  // 读取状态寄存器1指令
#define W25Q64_READ_STATUS_REG2 0x35  // 读取状态寄存器2指令
#define W25Q64_WRITE_STATUS_REG 0x01  // 写状态寄存器指令
#define W25Q64_PAGE_PROGRAM 0x02      // 页编程指令
#define W25Q64_QUAD_PAGE_PROGRAM 0x32 // 四路页编程指令
#define W25Q64_SECTOR_ERASE 0x20      // 扇区擦除指令（4KB）
#define W25Q64_BLOCK_ERASE_32K 0x52   // 块擦除指令（32KB）
#define W25Q64_BLOCK_ERASE_64K 0xD8   // 块擦除指令（64KB）
#define W25Q64_CHIP_ERASE 0xC7        // 整片擦除指令
#define W25Q64_READ_DATA 0x03         // 读数据指令
#define W25Q64_FAST_READ 0x0B         // 快速读数据指令
#define W25Q64_POWER_DOWN 0xB9        // 掉电模式指令
#define W25Q64_RELEASE_POWER_DOWN 0xAB // 退出掉电模式指令
#define W25Q64_DEVICE_ID 0x90         // 设备ID指令
#define W25Q64_JEDEC_ID 0x9F          // JEDEC ID指令

// Flash参数
#define W25Q64_PAGE_SIZE 256          // 页大小：256字节
#define W25Q64_SECTOR_SIZE 4096       // 扇区大小：4KB
#define W25Q64_BLOCK_SIZE_32K 32768   // 32KB块大小
#define W25Q64_BLOCK_SIZE_64K 65536   // 64KB块大小
#define W25Q64_TOTAL_SIZE (8 * 1024 * 1024) // 总容量：8MB

// OTA固件存储区域
#define OTA_FIRMWARE_START_ADDR 0x000000         // OTA固件起始地址
#define OTA_FIRMWARE_MAX_SIZE (1 * 1024 * 1024)  // OTA固件最大大小：1MB

// CS引脚控制 (根据你的硬件连接修改)
#define W25Q64_CS_LOW()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET)  // 片选信号拉低
#define W25Q64_CS_HIGH() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET)    // 片选信号拉高

/**
 * @brief W25Q64 Flash存储器操作类
 * 
 * 提供对W25Q64串行Flash存储器的基本操作接口，包括读写数据、擦除操作、
 * 以及OTA（空中下载）固件更新功能。
 */
class W25Q64 {
public:
  /**
   * @brief 初始化Flash存储器
   * @return true: 初始化成功, false: 初始化失败
   */
  static bool Init();
  
  /**
   * @brief 读取Flash的JEDEC ID
   * @return Flash的3字节ID值
   */
  static uint32_t ReadID();
  
  /**
   * @brief 从指定地址读取数据
   * @param addr 起始地址
   * @param buffer 存储读取数据的缓冲区
   * @param length 要读取的字节数
   */
  static void ReadData(uint32_t addr, uint8_t *buffer, uint32_t length);
  
  /**
   * @brief 写入一页数据（最多256字节）
   * @param addr 目标地址（必须是页边界对齐）
   * @param buffer 包含待写入数据的缓冲区
   * @param length 要写入的字节数（最大256）
   */
  static void WritePage(uint32_t addr, const uint8_t *buffer, uint16_t length);
  
  /**
   * @brief 擦除指定地址所在的扇区（4KB）
   * @param addr 扇区内的任意地址
   */
  static void EraseSector(uint32_t addr);
  
  /**
   * @brief 擦除指定地址所在的64KB块
   * @param addr 块内的任意地址
   */
  static void EraseBlock64K(uint32_t addr);
  
  /**
   * @brief 擦除整个Flash芯片
   */
  static void EraseChip();
  
  /**
   * @brief 检查Flash是否处于忙碌状态
   * @return true: 忙碌, false: 空闲
   */
  static bool IsBusy();
  
  /**
   * @brief 等待Flash完成当前操作
   */
  static void WaitBusy();

  // OTA专用接口
  /**
   * @brief 写入OTA固件数据
   * @param offset 在OTA存储区域的偏移量
   * @param data 要写入的数据
   * @param length 数据长度
   * @return true: 写入成功, false: 写入失败
   */
  static bool WriteOTAFirmware(uint32_t offset, const uint8_t *data,
                               uint32_t length);
  
  /**
   * @brief 从OTA存储区域读取固件数据
   * @param offset 在OTA存储区域的偏移量
   * @param data 用于存储读取数据的缓冲区
   * @param length 要读取的数据长度
   * @return true: 读取成功, false: 读取失败
   */
  static bool ReadOTAFirmware(uint32_t offset, uint8_t *data, uint32_t length);
  
  /**
   * @brief 擦除整个OTA存储区域
   * @return true: 擦除成功, false: 擦除失败
   */
  static bool EraseOTARegion();
  
  /**
   * @brief 写入单个字节到SPI总线
   * @param data 要写入的字节
   */
  static void WriteByte(uint8_t data);
  
  /**
   * @brief 读取状态寄存器1的值（用于调试）
   * @return 状态寄存器1的值
   */
  static uint8_t ReadStatusReg1();

private:
  /**
   * @brief 发送写使能指令
   */
  static void WriteEnable();
  
  /**
   * @brief 发送写禁用指令
   */
  static void WriteDisable();

  /**
   * @brief 从SPI总线读取单个字节
   * @return 读取到的字节
   */
  static uint8_t ReadByte();
};

#endif