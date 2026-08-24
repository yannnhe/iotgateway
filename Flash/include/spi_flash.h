#ifndef IOTGATEWAY_SPI_FLASH_H
#define IOTGATEWAY_SPI_FLASH_H

#include "stm32f4xx_hal.h"
#include <stdio.h>

#define FLASH_ID                            0x852017U  // P25Q64, 8 MiB
#define SPI_FLASH_PAGE_SIZE                 256U
#define FLASH_DUMMY_BYTE                    0xFFU
#define FLASH_WRITE_IN_PROGRESS             0x01U

/* CubeMX hardware mapping: SPI1 on PA5/PA6/PA7, CS on PA4. */
#define SPI_FLASH_HANDLE                    hspi1
#define FLASH_CS_GPIO_PORT                  GPIOA
#define FLASH_CS_PIN                        GPIO_PIN_4
#define FLASH_CS_GPIO_CLK_ENABLE()          __HAL_RCC_GPIOA_CLK_ENABLE()

#define SPI_FLASH_CS_LOW()                  HAL_GPIO_WritePin(FLASH_CS_GPIO_PORT, FLASH_CS_PIN, GPIO_PIN_RESET)
#define SPI_FLASH_CS_HIGH()                 HAL_GPIO_WritePin(FLASH_CS_GPIO_PORT, FLASH_CS_PIN, GPIO_PIN_SET)

#define SPI_FLAG_TIMEOUT                    ((uint32_t)0x1000)
#define SPI_FLASH_PAGE_PROGRAM_TIMEOUT_MS   10U
#define SPI_FLASH_SECTOR_ERASE_TIMEOUT_MS   1000U
#define SPI_FLASH_CHIP_ERASE_TIMEOUT_MS     120000U

#define FLASH_DEBUG_ON                      1
#define FLASH_INFO(fmt, ...)                printf("<<-FLASH-INFO->> " fmt "\n", ##__VA_ARGS__)
#define FLASH_ERROR(fmt, ...)               printf("<<-FLASH-ERROR->> " fmt "\n", ##__VA_ARGS__)
#define FLASH_DEBUG(fmt, ...)               printf("<<-FLASH-DEBUG->> [%d]" fmt "\n", __LINE__, ##__VA_ARGS__)

void SPI_FLASH_Init(void);
void SPI_FLASH_SectorErase(uint32_t SectorAddr);
void SPI_FLASH_ChipErase(void);
void SPI_FLASH_PageWrite(const uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
void SPI_FLASH_BufferWrite(const uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
void SPI_FLASH_BufferRead(uint8_t* pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead);
uint32_t SPI_FLASH_ReadID(void);
uint32_t SPI_FLASH_ReadDeviceID(void);
void SPI_FLASH_StartReadSequence(uint32_t ReadAddr);
void SPI_Flash_PowerDown(void);
void SPI_Flash_Wakeup(void);
uint8_t SPI_FLASH_ReadByte(void);
uint8_t SPI_FLASH_SendByte(uint8_t byte);
uint16_t SPI_FLASH_SendHalfWord(uint16_t HalfWord);
void SPI_FLASH_WriteEnable(void);
void SPI_FLASH_WaitForWriteEnd(void);

#endif //IOTGATEWAY_SPI_FLASH_H
