#ifndef IOTGATEWAY_FLASH_H
#define IOTGATEWAY_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

#define FLASH_LOG_REGION_START             0x000000UL
#define FLASH_LOG_REGION_SIZE              (1UL * 1024UL * 1024UL)
#define FLASH_OUTBOX_REGION_START          0x100000UL
#define FLASH_OUTBOX_REGION_SIZE           (7UL * 1024UL * 1024UL)

typedef enum
{
    FLASH_LOG_EVENT_OUTBOX_OVERWRITE = 1U,
    FLASH_LOG_EVENT_SYSTEM_BOOT,
    FLASH_LOG_EVENT_MODBUS_TEMP_HUMI_FAILED,
    FLASH_LOG_EVENT_MODBUS_TEMP_HUMI_RECOVERED,
    FLASH_LOG_EVENT_MODBUS_LIGHT_FAILED,
    FLASH_LOG_EVENT_MODBUS_LIGHT_RECOVERED,
    FLASH_LOG_EVENT_OUTBOX_WRITE_FAILED,
    FLASH_LOG_EVENT_ESP_LINK_ONLINE,
    FLASH_LOG_EVENT_ESP_LINK_OFFLINE,
    FLASH_LOG_EVENT_ESP_LINK_ACK_TIMEOUT,
    FLASH_LOG_EVENT_MQTT_CONNECTED,
    FLASH_LOG_EVENT_MQTT_DISCONNECTED,
    FLASH_LOG_EVENT_MQTT_RECONNECTING,
    FLASH_LOG_EVENT_MQTT_PUBLISH_FAILED,
    FLASH_LOG_EVENT_MQTT_PUBACK
} FlashLogEventType_t;

typedef struct
{
    uint32_t tick;
    FlashLogEventType_t type;
    uint32_t argument;
} FlashLogEntry_t;

/*
 * 调试/产测开关：设为 1 时，每次 STM32 启动都会擦除外接 P25Q64 的完整 8 MiB。
 * 默认必须保持为 0，避免正常重启时删除日志区和 Outbox 中尚未上云的数据。
 * 也可在构建参数中传入 -DFLASH_ERASE_CHIP_ON_BOOT=1 覆盖默认值。
 */
#ifndef FLASH_ERASE_CHIP_ON_BOOT
#define FLASH_ERASE_CHIP_ON_BOOT           0U
#endif

typedef struct
{
    int16_t temperature_x10;
    uint16_t humidity_x10;
    uint32_t illuminance_x1000;
    uint32_t uptime_ms;
    uint8_t valid_mask;
} FlashSensorSample_t; // 传感器采样结构体

typedef struct
{
    uint32_t record_id;
    uint32_t boot_id;
    uint32_t uptime_ms;
    int16_t temperature_x10;
    uint16_t humidity_x10;
    uint32_t illuminance_x1000;
    uint8_t valid_mask;
    uint8_t reserved_flags;
    uint16_t reserved;
} FlashOutboxRecord_t; // Outbox 记录结构体

bool Flash_OutboxInit(uint32_t boot_id);
BaseType_t Flash_OutboxSubmit(const FlashSensorSample_t *sample, TickType_t wait_ticks);
BaseType_t Flash_OutboxAcknowledgeCloud(uint32_t boot_id, uint32_t record_id, TickType_t wait_ticks);
BaseType_t Flash_LogSubmit(FlashLogEventType_t type, uint32_t argument, TickType_t wait_ticks);
uint32_t Flash_LogGetLatest(FlashLogEntry_t *entries, uint32_t capacity);
bool Flash_OutboxHasPersistentBacklog(void);
bool Flash_HasCriticalFault(void);
void Flash_OutboxTask(void *argument);

#endif //IOTGATEWAY_FLASH_H
