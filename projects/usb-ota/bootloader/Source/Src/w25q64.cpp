#include "w25q64.h"
#include <string.h>

bool W25Q64::Init() {
    W25Q64_CS_HIGH();
    HAL_Delay(10);
    
    // 读取ID验证
    uint32_t id = ReadID();
    if ((id & 0xFFFF) == 0x4017) {  // W25Q64 ID
        return true;
    }
    return false;
}

uint32_t W25Q64::ReadID() {
    uint8_t data[3];
    
    W25Q64_CS_LOW();
    WriteByte(W25Q64_JEDEC_ID);
    data[0] = ReadByte();
    data[1] = ReadByte();
    data[2] = ReadByte();
    W25Q64_CS_HIGH();
    
    return (data[0] << 16) | (data[1] << 8) | data[2];
}

void W25Q64::WriteEnable() {
    W25Q64_CS_LOW();
    WriteByte(W25Q64_WRITE_ENABLE);
    W25Q64_CS_HIGH();
}

void W25Q64::WriteDisable() {
    W25Q64_CS_LOW();
    WriteByte(W25Q64_WRITE_DISABLE);
    W25Q64_CS_HIGH();
}

uint8_t W25Q64::ReadStatusReg1() {
    uint8_t status;
    
    W25Q64_CS_LOW();
    WriteByte(W25Q64_READ_STATUS_REG1);
    status = ReadByte();
    W25Q64_CS_HIGH();
    
    return status;
}

bool W25Q64::IsBusy() {
    return (ReadStatusReg1() & 0x01) != 0;
}

void W25Q64::WaitBusy() {
    while (IsBusy()) {
        HAL_Delay(1);
    }
}

void W25Q64::ReadData(uint32_t addr, uint8_t* buffer, uint32_t length) {
    W25Q64_CS_LOW();
    WriteByte(W25Q64_READ_DATA);
    WriteByte((addr >> 16) & 0xFF);
    WriteByte((addr >> 8) & 0xFF);
    WriteByte(addr & 0xFF);
    
    for (uint32_t i = 0; i < length; i++) {
        buffer[i] = ReadByte();
    }
    
    W25Q64_CS_HIGH();
}

void W25Q64::WritePage(uint32_t addr, const uint8_t* buffer, uint16_t length) {
    if (length > W25Q64_PAGE_SIZE) {
        length = W25Q64_PAGE_SIZE;
    }
    
    WriteEnable();
    
    W25Q64_CS_LOW();
    WriteByte(W25Q64_PAGE_PROGRAM);
    WriteByte((addr >> 16) & 0xFF);
    WriteByte((addr >> 8) & 0xFF);
    WriteByte(addr & 0xFF);
    
    for (uint16_t i = 0; i < length; i++) {
        WriteByte(buffer[i]);
    }
    
    W25Q64_CS_HIGH();
    
    WaitBusy();
}

void W25Q64::EraseSector(uint32_t addr) {
    WriteEnable();
    
    W25Q64_CS_LOW();
    WriteByte(W25Q64_SECTOR_ERASE);
    WriteByte((addr >> 16) & 0xFF);
    WriteByte((addr >> 8) & 0xFF);
    WriteByte(addr & 0xFF);
    W25Q64_CS_HIGH();
    
    WaitBusy();
}

void W25Q64::EraseBlock64K(uint32_t addr) {
    WriteEnable();
    
    W25Q64_CS_LOW();
    WriteByte(W25Q64_BLOCK_ERASE_64K);
    WriteByte((addr >> 16) & 0xFF);
    WriteByte((addr >> 8) & 0xFF);
    WriteByte(addr & 0xFF);
    W25Q64_CS_HIGH();
    
    WaitBusy();
}

void W25Q64::EraseChip() {
    WriteEnable();
    
    W25Q64_CS_LOW();
    WriteByte(W25Q64_CHIP_ERASE);
    W25Q64_CS_HIGH();
    
    WaitBusy();
}

void W25Q64::WriteByte(uint8_t data) {
    HAL_SPI_Transmit(&hspi3, &data, 1, 100);
}

uint8_t W25Q64::ReadByte() {
    uint8_t tx = 0xFF;
    uint8_t rx = 0xFF;
    HAL_SPI_TransmitReceive(&hspi3, &tx, &rx, 1, 100);
    return rx;
}

// OTA专用接口实现
bool W25Q64::WriteOTAFirmware(uint32_t offset, const uint8_t* data, uint32_t length) {
    if (offset + length > OTA_FIRMWARE_MAX_SIZE) {
        return false;
    }
    
    uint32_t addr = OTA_FIRMWARE_START_ADDR + offset;
    uint32_t remaining = length;
    uint32_t dataIndex = 0;
    
    while (remaining > 0) {
        // 计算当前页内可写入的字节数
        uint32_t pageOffset = addr % W25Q64_PAGE_SIZE;
        uint32_t pageRemaining = W25Q64_PAGE_SIZE - pageOffset;
        uint32_t writeSize = (remaining < pageRemaining) ? remaining : pageRemaining;
        
        // 写入一页
        WritePage(addr, &data[dataIndex], writeSize);
        
        addr += writeSize;
        dataIndex += writeSize;
        remaining -= writeSize;
    }
    
    return true;
}

bool W25Q64::ReadOTAFirmware(uint32_t offset, uint8_t* data, uint32_t length) {
    if (offset + length > OTA_FIRMWARE_MAX_SIZE) {
        return false;
    }
    
    uint32_t addr = OTA_FIRMWARE_START_ADDR + offset;
    ReadData(addr, data, length);
    return true;
}

bool W25Q64::EraseOTARegion() {
    // 擦除1MB区域 (16个64KB块)
    for (uint32_t i = 0; i < 16; i++) {
        uint32_t addr = OTA_FIRMWARE_START_ADDR + (i * W25Q64_BLOCK_SIZE_64K);
        EraseBlock64K(addr);
    }
    return true;
}
