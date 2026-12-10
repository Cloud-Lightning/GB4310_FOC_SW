/**
 * @file BootloaderOTA.cpp
 * @brief Bootloader OTA 升级管理实现（外部 Flash 固件包 -> 内部 Flash APP 区）
 */

#include "BootloaderOTA.hpp"

namespace Bootloader {

// ============================================================================
// CRC32 查找表
// ============================================================================
const uint32_t CRC32::table_[256] = {
    0x00000000, 0x77073096, 0xEE0E612C, 0x990951BA, 0x076DC419, 0x706AF48F, 0xE963A535, 0x9E6495A3,
    0x0EDB8832, 0x79DCB8A4, 0xE0D5E91E, 0x97D2D988, 0x09B64C2B, 0x7EB17CBD, 0xE7B82D07, 0x90BF1D91,
    0x1DB71064, 0x6AB020F2, 0xF3B97148, 0x84BE41DE, 0x1ADAD47D, 0x6DDDE4EB, 0xF4D4B551, 0x83D385C7,
    0x136C9856, 0x646BA8C0, 0xFD62F97A, 0x8A65C9EC, 0x14015C4F, 0x63066CD9, 0xFA0F3D63, 0x8D080DF5,
    0x3B6E20C8, 0x4C69105E, 0xD56041E4, 0xA2677172, 0x3C03E4D1, 0x4B04D447, 0xD20D85FD, 0xA50AB56B,
    0x35B5A8FA, 0x42B2986C, 0xDBBBC9D6, 0xACBCF940, 0x32D86CE3, 0x45DF5C75, 0xDCD60DCF, 0xABD13D59,
    0x26D930AC, 0x51DE003A, 0xC8D75180, 0xBFD06116, 0x21B4F4B5, 0x56B3C423, 0xCFBA9599, 0xB8BDA50F,
    0x2802B89E, 0x5F058808, 0xC60CD9B2, 0xB10BE924, 0x2F6F7C87, 0x58684C11, 0xC1611DAB, 0xB6662D3D,
    0x76DC4190, 0x01DB7106, 0x98D220BC, 0xEFD5102A, 0x71B18589, 0x06B6B51F, 0x9FBFE4A5, 0xE8B8D433,
    0x7807C9A2, 0x0F00F934, 0x9609A88E, 0xE10E9818, 0x7F6A0DBB, 0x086D3D2D, 0x91646C97, 0xE6635C01,
    0x6B6B51F4, 0x1C6C6162, 0x856530D8, 0xF262004E, 0x6C0695ED, 0x1B01A57B, 0x8208F4C1, 0xF50FC457,
    0x65B0D9C6, 0x12B7E950, 0x8BBEB8EA, 0xFCB9887C, 0x62DD1DDF, 0x15DA2D49, 0x8CD37CF3, 0xFBD44C65,
    0x4DB26158, 0x3AB551CE, 0xA3BC0074, 0xD4BB30E2, 0x4ADFA541, 0x3DD895D7, 0xA4D1C46D, 0xD3D6F4FB,
    0x4369E96A, 0x346ED9FC, 0xAD678846, 0xDA60B8D0, 0x44042D73, 0x33031DE5, 0xAA0A4C5F, 0xDD0D7CC9,
    0x5005713C, 0x270241AA, 0xBE0B1010, 0xC90C2086, 0x5768B525, 0x206F85B3, 0xB966D409, 0xCE61E49F,
    0x5EDEF90E, 0x29D9C998, 0xB0D09822, 0xC7D7A8B4, 0x59B33D17, 0x2EB40D81, 0xB7BD5C3B, 0xC0BA6CAD,
    0xEDB88320, 0x9ABFB3B6, 0x03B6E20C, 0x74B1D29A, 0xEAD54739, 0x9DD277AF, 0x04DB2615, 0x73DC1683,
    0xE3630B12, 0x94643B84, 0x0D6D6A3E, 0x7A6A5AA8, 0xE40ECF0B, 0x9309FF9D, 0x0A00AE27, 0x7D079EB1,
    0xF00F9344, 0x8708A3D2, 0x1E01F268, 0x6906C2FE, 0xF762575D, 0x806567CB, 0x196C3671, 0x6E6B06E7,
    0xFED41B76, 0x89D32BE0, 0x10DA7A5A, 0x67DD4ACC, 0xF9B9DF6F, 0x8EBEEFF9, 0x17B7BE43, 0x60B08ED5,
    0xD6D6A3E8, 0xA1D1937E, 0x38D8C2C4, 0x4FDFF252, 0xD1BB67F1, 0xA6BC5767, 0x3FB506DD, 0x48B2364B,
    0xD80D2BDA, 0xAF0A1B4C, 0x36034AF6, 0x41047A60, 0xDF60EFC3, 0xA867DF55, 0x316E8EEF, 0x4669BE79,
    0xCB61B38C, 0xBC66831A, 0x256FD2A0, 0x5268E236, 0xCC0C7795, 0xBB0B4703, 0x220216B9, 0x5505262F,
    0xC5BA3BBE, 0xB2BD0B28, 0x2BB45A92, 0x5CB36A04, 0xC2D7FFA7, 0xB5D0CF31, 0x2CD99E8B, 0x5BDEAE1D,
    0x9B64C2B0, 0xEC63F226, 0x756AA39C, 0x026D930A, 0x9C0906A9, 0xEB0E363F, 0x72076785, 0x05005713,
    0x95BF4A82, 0xE2B87A14, 0x7BB12BAE, 0x0CB61B38, 0x92D28E9B, 0xE5D5BE0D, 0x7CDCEFB7, 0x0BDBDF21,
    0x86D3D2D4, 0xF1D4E242, 0x68DDB3F8, 0x1FDA836E, 0x81BE16CD, 0xF6B9265B, 0x6FB077E1, 0x18B74777,
    0x88085AE6, 0xFF0F6A70, 0x66063BCA, 0x11010B5C, 0x8F659EFF, 0xF862AE69, 0x616BFFD3, 0x166CCF45,
    0xA00AE278, 0xD70DD2EE, 0x4E048354, 0x3903B3C2, 0xA7672661, 0xD06016F7, 0x4969474D, 0x3E6E77DB,
    0xAED16A4A, 0xD9D65ADC, 0x40DF0B66, 0x37D83BF0, 0xA9BCAE53, 0xDEBB9EC5, 0x47B2CF7F, 0x30B5FFE9,
    0xBDBDF21C, 0xCABAC28A, 0x53B39330, 0x24B4A3A6, 0xBAD03605, 0xCDD70693, 0x54DE5729, 0x23D967BF,
    0xB3667A2E, 0xC4614AB8, 0x5D681B02, 0x2A6F2B94, 0xB40BBE37, 0xC30C8EA1, 0x5A05DF1B, 0x2D02EF8D
};

// ============================================================================
// CRC32 实现
// ============================================================================

/**
 * @brief 一次性计算整段数据的 CRC32
 */
uint32_t CRC32::Calculate(const uint8_t* data, uint32_t length) {
    uint32_t crc = Begin();
    crc = Update(crc, data, length);
    return Finalize(crc);
}

/**
 * @brief 增量更新 CRC32（适合分块计算）
 */
uint32_t CRC32::Update(uint32_t crc, const uint8_t* data, uint32_t length) {
    for (uint32_t i = 0; i < length; i++) {
        crc = table_[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    }
    return crc;
}

// ============================================================================
// OTAManager 单例
// ============================================================================
OTAManager& OTAManager::GetInstance() {
    static OTAManager instance;
    return instance;
}

// ============================================================================
// OTAManager 实现
// ============================================================================

/**
 * @brief 初始化 OTA 模块（主要是外部 W25Q64 Flash）
 */
OTAResult OTAManager::Init() {
    // 初始化外部Flash
    if (!W25Q64::Init()) {
        return OTAResult::ERR_FLASH_READ;
    }
    return OTAResult::OK;
}

/**
 * @brief 检查 OTA 标志并执行动作：升级 / 回滚 / 无操作
 */
OTAResult OTAManager::CheckAndUpdate() {
    uint32_t flag = GetFlag();

    if (flag == OTAFlags::UPDATE_REQUEST) {
        // 执行固件更新
        OTAResult result = UpdateFirmware();
        ClearFlag();
        return result;

    } else if (flag == OTAFlags::ROLLBACK_REQUEST) {
        // 执行回滚
        OTAResult result = RestoreBackup();
        ClearFlag();
        return result;

    } else {
        // 无更新请求，直接跳转APP
        return OTAResult::OK;
    }
}

/**
 * @brief 执行升级主流程
 * 1) 读并校验固件头
 * 2) 如有旧 APP 则先备份
 * 3) 擦除 APP 区
 * 4) 分块搬运新固件到内部 Flash
 * 5) CRC 校验，失败则回滚
 */
OTAResult OTAManager::UpdateFirmware() {
    FirmwareHeader header;

    // 1. 读取外部Flash新固件区的固件头
    auto result = ReadFirmwareHeader(FlashLayout::EXT_FLASH_NEW_FW_ADDR, header);
    if (result != OTAResult::OK) {
        return result;
    }

    // 2. 验证固件头
    if (header.magic != FIRMWARE_MAGIC) {
        return OTAResult::ERR_INVALID_HEADER;
    }
    if (header.size > FlashLayout::APP_MAX_SIZE) {
        return OTAResult::ERR_SIZE_TOO_LARGE;
    }

    // 3. 备份当前APP（如果首次更新或当前APP为空可跳过）
    uint32_t first_word = *reinterpret_cast<volatile uint32_t*>(FlashLayout::APP_START_ADDR);
    if (first_word != 0xFFFFFFFF) {
        // 当前APP不为空，先备份
        result = BackupCurrentApp();
        if (result != OTAResult::OK) {
            return OTAResult::ERR_BACKUP_FAILED;
        }
    }

    // 4. 擦除内部Flash APP区
    result = EraseAppRegion();
    if (result != OTAResult::OK) {
        // 擦除失败，尝试恢复备份
        RestoreBackup();
        return OTAResult::ERR_FLASH_ERASE;
    }

    // 5. 从外部Flash读取新固件并写入内部Flash
    uint32_t bytes_written = 0;
    uint32_t fw_start = FlashLayout::EXT_FLASH_NEW_FW_ADDR + sizeof(FirmwareHeader);
    uint8_t buffer[BUFFER_SIZE];

    while (bytes_written < header.size) {
        uint32_t chunk_size = (header.size - bytes_written) > BUFFER_SIZE ?
                              BUFFER_SIZE : (header.size - bytes_written);

        // 从外部Flash读取
        W25Q64::ReadData(fw_start + bytes_written, buffer, chunk_size);

        // 写入内部Flash
        result = WriteInternalFlash(FlashLayout::APP_START_ADDR + bytes_written,
                                     buffer, chunk_size);
        if (result != OTAResult::OK) {
            // 写入失败，恢复备份
            RestoreBackup();
            return OTAResult::ERR_WRITE_APP_FAILED;
        }

        bytes_written += chunk_size;
    }

    // 6. 验证写入的固件
    if (!VerifyAppFirmware(header.crc32)) {
        // 验证失败，恢复备份
        RestoreBackup();
        return OTAResult::ERR_VERIFY_FAILED;
    }

    return OTAResult::OK;
}

/**
 * @brief 备份当前 APP 到外部 Flash 备份区
 */
OTAResult OTAManager::BackupCurrentApp() {
    uint8_t buffer[BUFFER_SIZE];

    // 先擦除备份区（擦除2个64KB块，共128KB）
    W25Q64::EraseBlock64K(FlashLayout::EXT_FLASH_BACKUP_FW_ADDR);
    W25Q64::EraseBlock64K(FlashLayout::EXT_FLASH_BACKUP_FW_ADDR + 0x10000);

    // 从内部Flash读取并写入外部Flash备份区
    for (uint32_t offset = 0; offset < FlashLayout::APP_MAX_SIZE; offset += BUFFER_SIZE) {
        // 读取内部Flash
        std::memcpy(buffer,
                   reinterpret_cast<void*>(FlashLayout::APP_START_ADDR + offset),
                   BUFFER_SIZE);

        // 写入外部Flash
        W25Q64::WritePage(FlashLayout::EXT_FLASH_BACKUP_FW_ADDR + offset,
                         buffer, BUFFER_SIZE);
    }

    return OTAResult::OK;
}

/**
 * @brief 从外部 Flash 备份区恢复 APP
 */
OTAResult OTAManager::RestoreBackup() {
    uint8_t buffer[BUFFER_SIZE];

    // 1. 擦除内部Flash APP区
    auto result = EraseAppRegion();
    if (result != OTAResult::OK) {
        return OTAResult::ERR_FLASH_ERASE;
    }

    // 2. 从外部Flash备份区读取并写入内部Flash
    for (uint32_t offset = 0; offset < FlashLayout::APP_MAX_SIZE; offset += BUFFER_SIZE) {
        // 从外部Flash读取
        W25Q64::ReadData(FlashLayout::EXT_FLASH_BACKUP_FW_ADDR + offset,
                        buffer, BUFFER_SIZE);

        // 写入内部Flash
        result = WriteInternalFlash(FlashLayout::APP_START_ADDR + offset,
                                    buffer, BUFFER_SIZE);
        if (result != OTAResult::OK) {
            return OTAResult::ERR_WRITE_APP_FAILED;
        }
    }

    return OTAResult::OK;
}

/**
 * @brief 校验内部 Flash APP 的 CRC32 是否与固件头一致
 */
bool OTAManager::VerifyAppFirmware(uint32_t expected_crc) {
    // 读取固件头以获取固件大小
    FirmwareHeader header;
    W25Q64::ReadData(FlashLayout::EXT_FLASH_NEW_FW_ADDR,
                    reinterpret_cast<uint8_t*>(&header),
                    sizeof(header));

    uint32_t fw_size = header.size;
    uint32_t crc = CRC32::Begin();
    uint8_t buffer[BUFFER_SIZE];

    // 分块计算CRC
    for (uint32_t offset = 0; offset < fw_size; offset += BUFFER_SIZE) {
        uint32_t chunk_size = (fw_size - offset) > BUFFER_SIZE ?
                              BUFFER_SIZE : (fw_size - offset);

        std::memcpy(buffer,
                   reinterpret_cast<void*>(FlashLayout::APP_START_ADDR + offset),
                   chunk_size);

        // 更新CRC
        crc = CRC32::Update(crc, buffer, chunk_size);
    }

    crc = CRC32::Finalize(crc);
    return (crc == expected_crc);
}

/**
 * @brief 擦除内部 Flash APP 区（保留配置页）
 * @note 配置页（页 63）包含 OTA 标志与参数，不参与擦除
 */
OTAResult OTAManager::EraseAppRegion() {
    FlashLock lock;  // RAII自动管理Flash锁定/解锁

    // STM32G431的Flash页大小为2KB，APP区102KB = 51页
    // 注意：不擦除页63 (0x0801F800)，该页用于存储OTA标志和配置数据
    constexpr uint32_t num_pages = FlashLayout::APP_MAX_SIZE / FlashLayout::INTERNAL_FLASH_PAGE_SIZE;
    constexpr uint32_t config_page = 63;  // 配置页，不擦除

    for (uint32_t i = 0; i < num_pages; i++) {
        uint32_t page_addr = FlashLayout::APP_START_ADDR + (i * FlashLayout::INTERNAL_FLASH_PAGE_SIZE);

        // 计算当前页号
        uint32_t page_num = (page_addr - FlashLayout::INTERNAL_FLASH_BASE) /
                           FlashLayout::INTERNAL_FLASH_PAGE_SIZE;

        // 跳过配置页(页63)
        if (page_num == config_page) {
            continue;
        }

        if (!ErasePage(page_addr)) {
            return OTAResult::ERR_FLASH_ERASE;
        }
    }

    return OTAResult::OK;
}

/**
 * @brief 跳转到 APP 入口执行
 * @note 先检查 APP 栈指针合法性，再关闭中断并重定位向量表
 */
void OTAManager::JumpToApp() noexcept {
    // 检查APP区是否有有效程序（栈指针在RAM范围内）
    uint32_t app_stack = *reinterpret_cast<volatile uint32_t*>(FlashLayout::APP_START_ADDR);
    uint32_t app_entry = *reinterpret_cast<volatile uint32_t*>(FlashLayout::APP_START_ADDR + 4);

    // 简单检查：栈指针应该在RAM范围内
    if ((app_stack & 0xFFFE0000) != 0x20000000) {
        // 无效的APP，不跳转
        return;
    }

    // 关闭所有中断
    __disable_irq();

    // 关闭SysTick
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;

    // 设置主栈指针
    __set_MSP(app_stack);

    // 设置向量表偏移
    SCB->VTOR = FlashLayout::APP_START_ADDR;

    // 跳转到APP入口
    void (*app_reset_handler)(void) = reinterpret_cast<void (*)(void)>(app_entry);
    app_reset_handler();
}

// ============================================================================
// 私有函数实现
// ============================================================================

/**
 * @brief 从外部 Flash 读取固件头
 */
OTAResult OTAManager::ReadFirmwareHeader(uint32_t addr, FirmwareHeader& header) {
    W25Q64::ReadData(addr, reinterpret_cast<uint8_t*>(&header), sizeof(FirmwareHeader));
    return OTAResult::OK;
}

/**
 * @brief 将缓冲区数据写入内部 Flash（按 8 字节双字编程）
 */
OTAResult OTAManager::WriteInternalFlash(uint32_t flash_addr, const uint8_t* data, uint32_t length) {
    FlashLock lock;  // RAII自动管理Flash锁定/解锁

    // STM32G4按双字（8字节）编程
    uint32_t write_addr = flash_addr;
    uint32_t remaining = length;
    uint32_t data_idx = 0;

    while (remaining > 0) {
        uint64_t dword = 0xFFFFFFFFFFFFFFFF;

        // 准备双字数据
        if (remaining >= 8) {
            std::memcpy(&dword, &data[data_idx], 8);
            remaining -= 8;
            data_idx += 8;
        } else {
            std::memcpy(&dword, &data[data_idx], remaining);
            remaining = 0;
        }

        // 编程双字
        if (bsp_flash_program_doubleword(write_addr, dword) != BSP_OK) {
            return OTAResult::ERR_FLASH_WRITE;
        }

        write_addr += 8;
    }

    return OTAResult::OK;
}

/**
 * @brief 擦除指定地址所在的单页 Flash
 */
bool OTAManager::ErasePage(uint32_t page_addr) {
    return bsp_flash_erase_page(page_addr) == BSP_OK;
}

/**
 * @brief 设置 OTA 标志
 * @note OTA 标志和配置数据共用同一页，需“整页读-改-擦-写”避免误删配置
 */
void OTAManager::SetFlag(uint32_t flag) {
    // 注意：不能只改标志位而直接页擦除，否则会清空同页配置数据

    FlashLock lock;

    // 1. 读取整个配置页到缓冲区
    uint8_t page_buffer[FlashLayout::INTERNAL_FLASH_PAGE_SIZE];
    std::memcpy(page_buffer,
                reinterpret_cast<void*>(FlashLayout::OTA_FLAG_ADDR),
                FlashLayout::INTERNAL_FLASH_PAGE_SIZE);

    // 2. 修改缓冲区中的OTA标志（前4字节）
    *reinterpret_cast<uint32_t*>(page_buffer) = flag;

    // 3. 擦除整页
    (void)bsp_flash_erase_page(FlashLayout::OTA_FLAG_ADDR);

    // 4. 重写整页数据（包括修改后的OTA标志和原有的配置数据）
    uint32_t write_addr = FlashLayout::OTA_FLAG_ADDR;
    for (uint32_t i = 0; i < FlashLayout::INTERNAL_FLASH_PAGE_SIZE; i += 8) {
        uint64_t dword;
        std::memcpy(&dword, &page_buffer[i], 8);
        (void)bsp_flash_program_doubleword(write_addr + i, dword);
    }
}

} // namespace Bootloader
