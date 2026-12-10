#ifndef BOOTLOADER_OTA_HPP
#define BOOTLOADER_OTA_HPP

#include "main.h"
#include "Flash.hpp"
#include "bsp_flash.h"
#include <cstdint>
#include <cstring>

namespace Bootloader {

// ========== Flash分区定义 ==========
namespace FlashLayout {
    // 内部Flash分区
    constexpr uint32_t INTERNAL_FLASH_BASE = 0x08000000;
    constexpr uint32_t BOOTLOADER_START_ADDR = 0x08000000;
    constexpr uint32_t BOOTLOADER_SIZE = 24 * 1024;        // 24KB (支持Debug调试)
    constexpr uint32_t APP_START_ADDR = 0x08006000;        // Bootloader后面
    constexpr uint32_t APP_MAX_SIZE = 102 * 1024;          // 102KB (为配置区预留2KB)
    constexpr uint32_t APP_END_ADDR = 0x0801F800;          // APP结束于配置区之前
    constexpr uint32_t INTERNAL_FLASH_PAGE_SIZE = 2048;    // 2KB每页

    // OTA标志存储区（使用最后一页的前4字节）
    constexpr uint32_t OTA_FLAG_ADDR = 0x0801F800;          // 最后一页起始地址 (126KB)
    constexpr uint32_t OTA_FLAG_PAGE = 63;                  // 最后一页页号

    // 外部Flash (W25Q64) 分区
    constexpr uint32_t EXT_FLASH_NEW_FW_ADDR = 0x000000;       // 新固件暂存区：0-128KB
    constexpr uint32_t EXT_FLASH_NEW_FW_SIZE = 128 * 1024;
    constexpr uint32_t EXT_FLASH_BACKUP_FW_ADDR = 0x020000;    // 备份固件区：128KB-256KB
    constexpr uint32_t EXT_FLASH_BACKUP_FW_SIZE = 128 * 1024;
}

// ========== OTA状态定义 ==========
namespace OTAFlags {
    constexpr uint32_t UPDATE_REQUEST = 0x5AA5F00D;     // 请求更新固件
    constexpr uint32_t ROLLBACK_REQUEST = 0xDEADBEEF;   // 请求回滚
    constexpr uint32_t NONE = 0xFFFFFFFF;               // 无操作
}

// ========== 固件信息头 ==========
constexpr uint32_t FIRMWARE_MAGIC = 0x46574154;  // "FATW"

struct FirmwareHeader {
    uint32_t magic;             // 魔数：0x46574154 ("FATW")
    uint32_t version;           // 固件版本号
    uint32_t size;              // 固件大小（不含此头）
    uint32_t crc32;             // 固件CRC32校验值
    uint32_t reserved[4];       // 预留
} __attribute__((packed));

// ========== OTA结果枚举 ==========
enum class OTAResult {
    OK = 0,                     // 成功
    ERR_INVALID_FLAG,           // 无效的OTA标志
    ERR_FLASH_READ,             // 外部Flash读取失败
    ERR_FLASH_WRITE,            // 外部Flash写入失败
    ERR_FLASH_ERASE,            // Flash擦除失败
    ERR_CRC_MISMATCH,           // CRC校验失败
    ERR_INVALID_HEADER,         // 固件头无效
    ERR_SIZE_TOO_LARGE,         // 固件尺寸超出限制
    ERR_BACKUP_FAILED,          // 备份失败
    ERR_WRITE_APP_FAILED,       // 写入APP失败
    ERR_VERIFY_FAILED,          // 验证失败
};

// ========== CRC32工具类 ==========
class CRC32 {
public:
    // 计算数据的CRC32值
    static uint32_t Calculate(const uint8_t* data, uint32_t length);

    // 增量计算CRC32（用于分块计算）
    static uint32_t Update(uint32_t crc, const uint8_t* data, uint32_t length);

    // 完成CRC32计算（取反）
    static uint32_t Finalize(uint32_t crc) { return ~crc; }

    // 开始新的CRC32计算
    static uint32_t Begin() { return 0xFFFFFFFF; }

private:
    static const uint32_t table_[256];  // CRC32查找表
};

// ========== Flash锁管理类（RAII） ==========
class FlashLock {
public:
    FlashLock() = default;
    ~FlashLock() = default;

    // 禁止拷贝
    FlashLock(const FlashLock&) = delete;
    FlashLock& operator=(const FlashLock&) = delete;
};

// ========== OTA管理类 ==========
class OTAManager {
public:
    // 获取单例实例
    static OTAManager& GetInstance();

    // 初始化OTA模块（初始化外部Flash等）
    OTAResult Init();

    // 检查并执行OTA更新
    OTAResult CheckAndUpdate();

    // 跳转到APP
    void JumpToApp() noexcept;

    // 从外部Flash读取新固件并更新到内部Flash APP区
    OTAResult UpdateFirmware();

    // 备份当前APP到外部Flash备份区
    OTAResult BackupCurrentApp();

    // 从外部Flash备份区恢复APP到内部Flash
    OTAResult RestoreBackup();

    // 验证内部Flash APP区的固件
    bool VerifyAppFirmware(uint32_t expected_crc);

    // 擦除内部Flash APP区
    OTAResult EraseAppRegion();

    // 获取/设置OTA标志（存储在Flash最后一页）
    uint32_t GetFlag() const {
        // 从Flash读取OTA标志
        return *reinterpret_cast<volatile uint32_t*>(FlashLayout::OTA_FLAG_ADDR);
    }

    void SetFlag(uint32_t flag);  // 实现在.cpp中

    void ClearFlag() {
        SetFlag(OTAFlags::NONE);
    }

private:
    // 构造函数私有（单例模式）
    OTAManager() {}

    // 禁止拷贝和赋值
    OTAManager(const OTAManager&) = delete;
    OTAManager& operator=(const OTAManager&) = delete;

    // 从外部Flash读取固件头
    OTAResult ReadFirmwareHeader(uint32_t addr, FirmwareHeader& header);

    // 写入内部Flash（处理跨页写入）
    OTAResult WriteInternalFlash(uint32_t flash_addr, const uint8_t* data, uint32_t length);

    // 擦除单个Flash页
    bool ErasePage(uint32_t page_addr);

    // 缓冲区大小常量
    static constexpr uint32_t BUFFER_SIZE = 256;
};

} // namespace Bootloader

#endif // BOOTLOADER_OTA_HPP
