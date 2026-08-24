#include "spi_flash.h"
#include "spi_flash_ins.h"
#include "spi.h"

static __IO uint32_t SPITimeout = SPI_FLAG_TIMEOUT;

static uint16_t SPI_TIMEOUT_UserCallback(uint8_t errorCode);
static void SPI_FLASH_WaitForWriteEndTimeout(uint32_t timeout_ms);

void SPI_FLASH_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    FLASH_CS_GPIO_CLK_ENABLE();
    GPIO_InitStruct.Pin = FLASH_CS_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(FLASH_CS_GPIO_PORT, &GPIO_InitStruct);
    SPI_FLASH_CS_HIGH();

    __HAL_SPI_ENABLE(&SPI_FLASH_HANDLE);
}

// 擦除以 SectorAddr 为起点的 4 KB 扇区
void SPI_FLASH_SectorErase(uint32_t SectorAddr)
{
    SPI_FLASH_WaitForWriteEndTimeout(SPI_FLASH_CHIP_ERASE_TIMEOUT_MS);
    SPI_FLASH_WriteEnable();

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_SECTOR_ERASE_4KB);
    SPI_FLASH_SendByte((SectorAddr >> 16) & 0xFFU);
    SPI_FLASH_SendByte((SectorAddr >> 8) & 0xFFU);
    SPI_FLASH_SendByte(SectorAddr & 0xFFU);
    SPI_FLASH_CS_HIGH();

    SPI_FLASH_WaitForWriteEndTimeout(SPI_FLASH_SECTOR_ERASE_TIMEOUT_MS);
}

// 整片擦除
void SPI_FLASH_ChipErase(void)
{
    SPI_FLASH_WaitForWriteEndTimeout(SPI_FLASH_CHIP_ERASE_TIMEOUT_MS);
    SPI_FLASH_WriteEnable();

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_CHIP_ERASE);
    SPI_FLASH_CS_HIGH();

    SPI_FLASH_WaitForWriteEndTimeout(SPI_FLASH_CHIP_ERASE_TIMEOUT_MS);
}

// 执行一次页编程命令 0x02，写入最多 256 字节
void SPI_FLASH_PageWrite(const uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint16_t page_remaining;

    if ((pBuffer == NULL) || (NumByteToWrite == 0U)) return;

    // 计算当前地址到本页末尾还剩多少字节
    page_remaining = SPI_FLASH_PAGE_SIZE - (WriteAddr % SPI_FLASH_PAGE_SIZE);
    if (NumByteToWrite > page_remaining)
    {
        NumByteToWrite = page_remaining;
        FLASH_ERROR("SPI_FLASH_PageWrite crosses a page boundary");
    }

    SPI_FLASH_WaitForWriteEndTimeout(SPI_FLASH_CHIP_ERASE_TIMEOUT_MS);
    SPI_FLASH_WriteEnable();

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_PAGE_PROGRAM);
    SPI_FLASH_SendByte((WriteAddr >> 16) & 0xFFU);
    SPI_FLASH_SendByte((WriteAddr >> 8) & 0xFFU);
    SPI_FLASH_SendByte(WriteAddr & 0xFFU);

    while (NumByteToWrite-- > 0U) SPI_FLASH_SendByte(*pBuffer++);

    SPI_FLASH_CS_HIGH();
    SPI_FLASH_WaitForWriteEndTimeout(SPI_FLASH_PAGE_PROGRAM_TIMEOUT_MS);
}

void SPI_FLASH_BufferWrite(const uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint16_t bytes_in_page;

    if ((pBuffer == NULL) || (NumByteToWrite == 0U)) return;

    while (NumByteToWrite > 0U)
    {
        bytes_in_page = SPI_FLASH_PAGE_SIZE - (WriteAddr % SPI_FLASH_PAGE_SIZE);
        if (bytes_in_page > NumByteToWrite) bytes_in_page = NumByteToWrite;

        SPI_FLASH_PageWrite(pBuffer, WriteAddr, bytes_in_page);
        WriteAddr += bytes_in_page;
        pBuffer += bytes_in_page;
        NumByteToWrite -= bytes_in_page;
    }
}

void SPI_FLASH_BufferRead(uint8_t* pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead)
{
    if ((pBuffer == NULL) || (NumByteToRead == 0U)) return;

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_READ_DATA);
    SPI_FLASH_SendByte((ReadAddr >> 16) & 0xFFU);
    SPI_FLASH_SendByte((ReadAddr >> 8) & 0xFFU);
    SPI_FLASH_SendByte(ReadAddr & 0xFFU);

    while (NumByteToRead-- > 0U) *pBuffer++ = SPI_FLASH_SendByte(FLASH_DUMMY_BYTE);
    SPI_FLASH_CS_HIGH();
}

uint32_t SPI_FLASH_ReadID(void)
{
    uint32_t manufacturer_id;
    uint32_t memory_type;
    uint32_t capacity;

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_JEDEC_ID);
    manufacturer_id = SPI_FLASH_SendByte(FLASH_DUMMY_BYTE);
    memory_type = SPI_FLASH_SendByte(FLASH_DUMMY_BYTE);
    capacity = SPI_FLASH_SendByte(FLASH_DUMMY_BYTE);
    SPI_FLASH_CS_HIGH();

    return (manufacturer_id << 16) | (memory_type << 8) | capacity;
}

uint8_t SPI_FLASH_SendByte(uint8_t byte)
{
    SPITimeout = SPI_FLAG_TIMEOUT;
    while (__HAL_SPI_GET_FLAG(&SPI_FLASH_HANDLE, SPI_FLAG_TXE) == RESET)
    {
      if (SPITimeout-- == 0U) return SPI_TIMEOUT_UserCallback(0);
    }

    // 因为 CubeMX 中 SPI1 配置为 8 位数据帧，所以这里明确按 uint8_t 宽度访问数据寄存器，而不是做 32 位寄存器写入
    *(__IO uint8_t *)&SPI_FLASH_HANDLE.Instance->DR = byte;

    SPITimeout = SPI_FLAG_TIMEOUT;
    while (__HAL_SPI_GET_FLAG(&SPI_FLASH_HANDLE, SPI_FLAG_RXNE) == RESET)
    {
      if (SPITimeout-- == 0U) return SPI_TIMEOUT_UserCallback(1);
    }

    return *(__IO uint8_t *)&SPI_FLASH_HANDLE.Instance->DR;
}

void SPI_FLASH_WriteEnable(void)
{
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_WRITE_ENABLE);
    SPI_FLASH_CS_HIGH();
}

void SPI_Flash_PowerDown(void)
{
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_POWER_DOWN);
    SPI_FLASH_CS_HIGH();
}

void SPI_Flash_Wakeup(void)
{
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_RELEASE_POWER_DOWN_HPM_DEVICE_ID);
    SPI_FLASH_CS_HIGH();
}

static void SPI_FLASH_WaitForWriteEndTimeout(uint32_t timeout_ms)
{
    uint8_t flash_status;
    uint32_t start_tick = HAL_GetTick();

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(P25Q64_READ_STATUS_REGISTER_1);

    do
    {
        flash_status = SPI_FLASH_SendByte(FLASH_DUMMY_BYTE);
        if ((HAL_GetTick() - start_tick) >= timeout_ms)
        {
          SPI_FLASH_CS_HIGH();
          SPI_TIMEOUT_UserCallback(4);
          return;
        }
    } while ((flash_status & FLASH_WRITE_IN_PROGRESS) != 0U);

    SPI_FLASH_CS_HIGH();
}

static uint16_t SPI_TIMEOUT_UserCallback(uint8_t errorCode)
{
    FLASH_ERROR("SPI wait timeout, errorCode = %u", errorCode);
    return 0U;
}
