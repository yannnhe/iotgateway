#include "flash.h"

#include <string.h>

#include "ESPLink.h"
#include "queue.h"
#include "spi_flash.h"
#include "task.h"

// Outbox 记录相关
#define FLASH_OUTBOX_MAGIC                 0x424F5849UL // 记录魔数，用于识别有效 Outbox 记录
#define FLASH_OUTBOX_FORMAT_VERSION        0x01U        // 记录格式版本，用于识别有效 Outbox 记录
#define FLASH_OUTBOX_STATE_ERASED          0xFFU        // 空白 Flash 状态
#define FLASH_OUTBOX_STATE_COMMITTED       0xFEU        // 记录内容和 CRC 已写完，正式提交
#define FLASH_OUTBOX_STATE_CLOUD_ACKED     0xFCU        // 已收到 MQTT 云确认
#define FLASH_OUTBOX_RECORD_SIZE           64U          // 每条 Outbox 记录固定 64 字节
#define FLASH_OUTBOX_SECTOR_SIZE           4096U        // 每个 Flash 扇区大小，用于存储多个 Outbox 记录
#define FLASH_OUTBOX_SLOT_COUNT            (FLASH_OUTBOX_REGION_SIZE / FLASH_OUTBOX_RECORD_SIZE) // 7 MiB Outbox 区总共可容纳的记录数
#define FLASH_OUTBOX_SLOTS_PER_SECTOR      (FLASH_OUTBOX_SECTOR_SIZE / FLASH_OUTBOX_RECORD_SIZE)
#define FLASH_OUTBOX_QUEUE_LENGTH          16U          // Outbox 事件队列长度，用于存储待处理的 Outbox 事件
#define FLASH_OUTBOX_REPLAY_INTERVAL_MS    1000U        // Outbox 事件重放间隔，用于处理已确认的 Outbox 记录

// 日志记录相关
#define FLASH_LOG_MAGIC                    0x474F4C49UL // 日志记录魔数
#define FLASH_LOG_RECORD_SIZE              32U          // 每条日志记录固定 32 字节
#define FLASH_LOG_SLOT_COUNT               (FLASH_LOG_REGION_SIZE / FLASH_LOG_RECORD_SIZE) // 1 MiB 日志区总共可容纳的记录数
#define FLASH_LOG_CACHE_LENGTH             10U

typedef struct __attribute__((packed)) // 禁止编译器插入额外对齐字节
{
    uint32_t magic;             // 记录魔数，用于识别有效 Outbox 记录
    uint8_t format_version;     // 记录格式版本，用于识别有效 Outbox 记录
    uint8_t state;              // 记录状态，用于表示记录的当前状态
    uint16_t payload_length;    // 记录有效数据长度，用于计算 CRC 校验
    FlashOutboxRecord_t record; // Outbox 记录数据
    uint16_t record_crc16;      // 记录 CRC 校验值，用于验证记录完整性
    uint8_t reserved[30];       // 保留字段，同时凑成固定 64 字节
} FlashStorageRecord_t; // Outbox 记录存储结构体

typedef struct __attribute__((packed)) // 禁止编译器插入额外对齐字节
{
    uint32_t magic;             // 日志记录魔数
    uint8_t event_type;         // 事件类型，用于表示事件的类型
    uint8_t state;              // 日志记录状态，用于表示记录的当前状态
    uint16_t reserved;          // 保留字段
    uint32_t tick;              // 时间戳，用于记录事件发生的时间
    uint32_t record_id;         // 记录 ID，用于关联 Outbox 记录
    uint16_t crc16;             // 日志记录 CRC 校验值，用于验证记录完整性
    uint8_t padding[14];        // 保留字段，同时凑成固定 32 字节
} FlashLogRecord_t; // 日志记录存储结构体

typedef enum
{
    FLASH_EVENT_SAMPLE,
    FLASH_EVENT_CLOUD_ACK,
    FLASH_EVENT_LOG
} FlashEventType_t; // Flash 事件类型枚举

typedef struct
{
    FlashEventType_t type; // 事件类型
    union // union 表示同一事件只占用其中一种数据空间
    {
        FlashSensorSample_t sample; // 传感器采样数据
        struct // 云确认数据
        {
            uint32_t boot_id;
            uint32_t record_id;
        } cloud_ack;
        FlashLogEntry_t log;
    } data;
} FlashEvent_t; // Flash 事件结构体

// 编译检查：结构体大小是否符合预期
_Static_assert(sizeof(FlashOutboxRecord_t) == 24U, "unexpected protocol record size");
_Static_assert(sizeof(FlashStorageRecord_t) == FLASH_OUTBOX_RECORD_SIZE, "unexpected flash record size");
_Static_assert(sizeof(FlashLogRecord_t) == FLASH_LOG_RECORD_SIZE, "unexpected flash log record size");

static QueueHandle_t s_event_queue;     // Flash 事件队列
static uint32_t s_boot_id;              // 当前 STM32 启动 ID，写入新 Outbox 记录
static uint32_t s_next_record_id;       // 下一个 Outbox 记录 ID  
static uint32_t s_next_slot;            // 下一个 Outbox 记录存储位置
static uint32_t s_replay_slot;          // 补发扫描时当前位置   
static TickType_t s_last_replay_tick;   // 上一次补发尝试时间
static uint32_t s_next_log_slot;        // 下一个日志记录存储位置
static FlashLogEntry_t s_log_cache[FLASH_LOG_CACHE_LENGTH]; // 日志记录缓存
static uint32_t s_log_cache_count;      // 日志记录缓存当前使用数量

static uint16_t Flash_Crc16Ccitt(const uint8_t *data, uint32_t length);
static uint16_t Flash_RecordCrc(const FlashStorageRecord_t *record);
static uint32_t Flash_SlotAddress(uint32_t slot);
static bool Flash_ReadRecord(uint32_t slot, FlashStorageRecord_t *record);
static bool Flash_IsErased(const FlashStorageRecord_t *record);
static bool Flash_IsValidCommitted(const FlashStorageRecord_t *record);
static bool Flash_WriteRecord(uint32_t slot, const FlashOutboxRecord_t *record);
static bool Flash_FindFreeSlot(uint32_t *slot);
static bool Flash_ReclaimSector(uint32_t *slot);
static bool Flash_MarkCloudAcked(uint32_t boot_id, uint32_t record_id);
static void Flash_AppendOverwriteLog(uint32_t overwritten_record_id);
static uint16_t Flash_LogRecordCrc(const FlashLogRecord_t *record);
static bool Flash_IsValidLog(const FlashLogRecord_t *record);
static void Flash_LogCacheInsert(FlashLogEventType_t type, uint32_t tick, uint32_t argument);
static void Flash_LogScan(void);
static void Flash_AppendLog(FlashLogEventType_t type, uint32_t argument);
static void Flash_ReplayOne(void);

bool Flash_OutboxInit(uint32_t boot_id)
{
    FlashStorageRecord_t record;    // 读取到的一条 Flash 记录
    uint32_t slot;                  // 扫描位置
    uint32_t max_record_id = 0U;    // 扫描到的最大记录号
    bool have_record = false;       // 是否找到任何有效记录
    bool have_empty_slot = false;   // 是否找到任何空槽位

    if (SPI_FLASH_ReadID() != FLASH_ID) return false;

    s_event_queue = xQueueCreate(FLASH_OUTBOX_QUEUE_LENGTH, sizeof(FlashEvent_t));
    if (s_event_queue == NULL) return false;

    s_boot_id = boot_id;
    s_next_slot = 0U;
    s_replay_slot = 0U;
    s_next_log_slot = 0U;
    s_log_cache_count = 0U;

#if FLASH_ERASE_CHIP_ON_BOOT
    /* 全片擦除后所有槽位均为空：无需再读取 7 MiB Outbox 做恢复扫描。 */
    SPI_FLASH_ChipErase();
    s_next_record_id = 1U;
    return true;
#endif
    
    // 扫描整个 7 MiB Outbox 区域，查找最大记录号和第一个空槽位
    for (slot = 0U; slot < FLASH_OUTBOX_SLOT_COUNT; slot++)
    {
        if (!Flash_ReadRecord(slot, &record)) return false;

        if (Flash_IsErased(&record) && !have_empty_slot)
        {
            s_next_slot = slot;
            have_empty_slot = true;
        }
        if (Flash_IsValidCommitted(&record) && (!have_record || (record.record.record_id > max_record_id)))
        {
            max_record_id = record.record.record_id;
            have_record = true;
        }
    }

    Flash_LogScan(); // 扫描日志记录

    // 恢复下一条业务记录号
    s_next_record_id = have_record ? (max_record_id + 1U) : 1U;
    return true;
}

// 由 Modbus 任务调用，提交传感器采样数据到 Outbox 队列
BaseType_t Flash_OutboxSubmit(const FlashSensorSample_t *sample, TickType_t wait_ticks)
{
    FlashEvent_t event;

    if ((sample == NULL) || (s_event_queue == NULL)) return pdFAIL;
    event.type = FLASH_EVENT_SAMPLE;
    event.data.sample = *sample;
    return xQueueSend(s_event_queue, &event, wait_ticks);
}

// 由 ESPLink 收到 CLOUD_ACK 时调用，确认云已收到该记录
BaseType_t Flash_OutboxAcknowledgeCloud(uint32_t boot_id, uint32_t record_id, TickType_t wait_ticks)
{
    FlashEvent_t event;

    if (s_event_queue == NULL) return pdFAIL;
    event.type = FLASH_EVENT_CLOUD_ACK;
    event.data.cloud_ack.boot_id = boot_id;
    event.data.cloud_ack.record_id = record_id;
    return xQueueSend(s_event_queue, &event, wait_ticks);
}

// 由 UI 日志页调用，提交日志记录到 Outbox 队列
BaseType_t Flash_LogSubmit(FlashLogEventType_t type, uint32_t argument, TickType_t wait_ticks)
{
    FlashEvent_t event;

    if (s_event_queue == NULL) return pdFAIL;
    event.type = FLASH_EVENT_LOG;
    event.data.log.tick = HAL_GetTick();
    event.data.log.type = type;
    event.data.log.argument = argument;
    return xQueueSend(s_event_queue, &event, wait_ticks);
}

// 从日志缓存中获取最新的日志记录，最多返回 capacity 条
uint32_t Flash_LogGetLatest(FlashLogEntry_t *entries, uint32_t capacity)
{
    uint32_t count;

    if ((entries == NULL) || (capacity == 0U)) return 0U;
    taskENTER_CRITICAL();
    count = s_log_cache_count < capacity ? s_log_cache_count : capacity;
    memcpy(entries, s_log_cache, count * sizeof(entries[0]));
    taskEXIT_CRITICAL();
    return count;
}

// Outbox 任务，负责处理传感器采样数据和云确认数据
void Flash_OutboxTask(void *argument)
{
    FlashEvent_t event;
    FlashOutboxRecord_t record;
    uint32_t slot;

    (void)argument;
    for (;;)
    {
        if (xQueueReceive(s_event_queue, &event, pdMS_TO_TICKS(100U)) == pdPASS)
        {
            if (event.type == FLASH_EVENT_SAMPLE) // 收到 SAMPLE
            {
                record.record_id = s_next_record_id++;
                record.boot_id = s_boot_id;
                record.uptime_ms = event.data.sample.uptime_ms;
                record.temperature_x10 = event.data.sample.temperature_x10;
                record.humidity_x10 = event.data.sample.humidity_x10;
                record.illuminance_x1000 = event.data.sample.illuminance_x1000;
                record.valid_mask = event.data.sample.valid_mask;
                record.reserved_flags = 0U;
                record.reserved = 0U;

                // 找空闲槽位；若没有则回收扇区
                if (!Flash_FindFreeSlot(&slot) && !Flash_ReclaimSector(&slot)) continue;
                if (Flash_WriteRecord(slot, &record))
                {
                    s_next_slot = (slot + 1U) % FLASH_OUTBOX_SLOT_COUNT;
                    (void)ESPLink_QueueSensor(&record, 0U); // 成功后投递给 ESPLink UART 队列
                }
                else // 写入 Flash 失败，记录日志
                {
                    Flash_AppendLog(FLASH_LOG_EVENT_OUTBOX_WRITE_FAILED, record.record_id);
                }
            }
            else if (event.type == FLASH_EVENT_CLOUD_ACK) // 收到 CLOUD_ACK
            {
                (void)Flash_MarkCloudAcked(event.data.cloud_ack.boot_id, event.data.cloud_ack.record_id);
            }
            else if (event.type == FLASH_EVENT_LOG) // 收到 LOG
            {
                Flash_AppendLog(event.data.log.type, event.data.log.argument);
            }
        }

        if ((xTaskGetTickCount() - s_last_replay_tick) >= pdMS_TO_TICKS(FLASH_OUTBOX_REPLAY_INTERVAL_MS)) // 每秒尝试补发一条未云确认记录
        {
            s_last_replay_tick = xTaskGetTickCount();
            Flash_ReplayOne();
        }
    }
}

// 计算 CRC-16 校验和
static uint16_t Flash_Crc16Ccitt(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t bit;

    while (length-- > 0U)
    {
        crc ^= (uint16_t)(*data++) << 8U;
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

/*
 * FlashStorageRecord_t 的 64 字节布局是：
 * 偏移	   长度	    字段
 * 0–3	   4	   magic
 * 4	   1	   format_version
 * 5	   1	   state
 * 6–7	   2	   payload_length
 * 8–31	   24	   FlashOutboxRecord_t record
 * 32–33   2	   record_crc16
 * 34–63   30	   reserved
*/

static uint16_t Flash_RecordCrc(const FlashStorageRecord_t *record)
{
    uint8_t crc_data[31];

    // 明确跳过 state 字节。因为记录先以 0xFF 写入，再将状态改为 0xFE 或 0xFC；若 CRC 覆盖状态字节，状态变化会使 CRC 失效。
    memcpy(&crc_data[0], record, 5U);
    memcpy(&crc_data[5], ((const uint8_t *)record) + 6U, 26U);
    return Flash_Crc16Ccitt(crc_data, sizeof(crc_data));
}

// 将槽位序号转换为 P25Q64 的物理地址
static uint32_t Flash_SlotAddress(uint32_t slot)
{
    return FLASH_OUTBOX_REGION_START + (slot * FLASH_OUTBOX_RECORD_SIZE);
}

// 读取指定 slot 的 64 字节数据到 record
static bool Flash_ReadRecord(uint32_t slot, FlashStorageRecord_t *record)
{
    // slot 是否越界 或 record 指针是否为空
    if ((slot >= FLASH_OUTBOX_SLOT_COUNT) || (record == NULL)) return false;
    SPI_FLASH_BufferRead((uint8_t *)record, Flash_SlotAddress(slot), sizeof(*record));
    return true;
}

// 逐字节检查记录是否全为 0xFF，全为 0xFF 表示该槽位从未使用或所在扇区刚擦除
static bool Flash_IsErased(const FlashStorageRecord_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record; // 按字节查看
    uint32_t index;

    for (index = 0U; index < sizeof(*record); index++)
    {
        if (bytes[index] != 0xFFU) return false;
    }
    return true;
}

// 判断记录能否被视为有效
static bool Flash_IsValidCommitted(const FlashStorageRecord_t *record)
{
    if ((record->magic != FLASH_OUTBOX_MAGIC) ||                    // magic 正确
        (record->format_version != FLASH_OUTBOX_FORMAT_VERSION) ||  // 版本正确
        ((record->state != FLASH_OUTBOX_STATE_COMMITTED) &&         // state 是 COMMITTED 或 CLOUD_ACKED
         (record->state != FLASH_OUTBOX_STATE_CLOUD_ACKED)) ||     
        (record->payload_length != sizeof(FlashOutboxRecord_t)))    // payload 长度正确
    {
        return false;
    }
    return record->record_crc16 == Flash_RecordCrc(record);         // 校验和正确
}



/* 
 * 以掉电安全的顺序写入一条 Outbox 记录
 *
 * 写内容途中断电 → state 仍为 0xFF → 无效，安全丢弃
 * 内容写完、提交前断电 → state 仍为 0xFF → 无效，安全丢弃
 * 提交状态时断电 → 状态不为合法值则无效；合法且 CRC 正确才接受
*  提交完成 → 记录有效
*/ 
static bool Flash_WriteRecord(uint32_t slot, const FlashOutboxRecord_t *record)
{
    FlashStorageRecord_t storage; // 待写入的完整 64 字节 Flash 格式记录
    uint8_t committed_state = FLASH_OUTBOX_STATE_COMMITTED; // 最终写入的 0xFE 状态值

    if ((slot >= FLASH_OUTBOX_SLOT_COUNT) || (record == NULL)) return false;

    memset(&storage, 0xFF, sizeof(storage));
    storage.magic = FLASH_OUTBOX_MAGIC;
    storage.format_version = FLASH_OUTBOX_FORMAT_VERSION;
    storage.state = FLASH_OUTBOX_STATE_ERASED;
    storage.payload_length = sizeof(FlashOutboxRecord_t);
    storage.record = *record;
    storage.record_crc16 = Flash_RecordCrc(&storage); // 跳过 state 字节

    // 把内存中的 storage 整条 64 字节记录写到指定 Flash 槽位，此时 state 字节为 0xFF
    SPI_FLASH_BufferWrite((const uint8_t *)&storage, Flash_SlotAddress(slot), sizeof(storage));

    // 从 Flash 回读这 64 字节，覆盖内存中的 storage
    SPI_FLASH_BufferRead((uint8_t *)&storage, Flash_SlotAddress(slot), sizeof(storage));
    
    // 验证回读的记录是否有效
    if ((storage.magic != FLASH_OUTBOX_MAGIC) || (storage.record_crc16 != Flash_RecordCrc(&storage))) return false;

    // 写入最终 state 0xFE 到 Flash 槽位的第 6 字节
    SPI_FLASH_PageWrite(&committed_state, Flash_SlotAddress(slot) + 5U, 1U);

    // 再次回读，做最终验证确认magic、版本、载荷长度正确；状态现在确实是 0xFE 或 0xFC；CRC 正确。
    SPI_FLASH_BufferRead((uint8_t *)&storage, Flash_SlotAddress(slot), sizeof(storage));
    return Flash_IsValidCommitted(&storage);
}

// 从 s_next_slot 开始循环扫描 Outbox 区，寻找第一个全 0xFF 的槽位
static bool Flash_FindFreeSlot(uint32_t *slot)
{
    FlashStorageRecord_t record;
    uint32_t index;
    uint32_t candidate; // 当前尝试的槽位号

    for (index = 0U; index < FLASH_OUTBOX_SLOT_COUNT; index++)
    {
        candidate = (s_next_slot + index) % FLASH_OUTBOX_SLOT_COUNT;
        
        if (!Flash_ReadRecord(candidate, &record)) return false;

        if (Flash_IsErased(&record))
        {
            *slot = candidate;
            return true;
        }
    }
    return false;
}

/* 
 * Outbox 没有空槽位时，腾出一个 4 KiB 扇区，用于存储新的记录 
 *
 * 一个扇区只有在以下条件全部满足时，才会被认为可无损回收：
 * - 每个槽位都是有效记录；
 * - 每条记录的 CRC、magic、格式版本和长度都正确；
 * - 每条记录状态都是 FLASH_OUTBOX_STATE_CLOUD_ACKED，即 0xFC。
 *
 * 如果某一槽位为空白、写入中断后无效，或仍为 0xFE“已提交未上云”，则该扇区不属于“全部已确认”。
*/
static bool Flash_ReclaimSector(uint32_t *slot)
{
    FlashStorageRecord_t record;                        // 当前读取记录
    uint32_t sector;                                    // 当前检查的扇区号
    uint32_t index;                                     // 扇区内槽位下标
    uint32_t candidate_slot;                            // 当前槽位号
    uint32_t oldest_sector = FLASH_OUTBOX_SLOT_COUNT;   // 包含最旧未上云记录的扇区
    uint32_t oldest_record_id = 0xFFFFFFFFUL;           // 扫描到的最旧未上云记录号
    bool sector_all_acked;                              // 当前扇区是否所有记录均已云确认

    for (sector = 0U; sector < (FLASH_OUTBOX_SLOT_COUNT / FLASH_OUTBOX_SLOTS_PER_SECTOR); sector++)
    {
        sector_all_acked = true;
        for (index = 0U; index < FLASH_OUTBOX_SLOTS_PER_SECTOR; index++)
        {
            candidate_slot = sector * FLASH_OUTBOX_SLOTS_PER_SECTOR + index;

            if (!Flash_ReadRecord(candidate_slot, &record)) return false; // 读取记录失败立即返回

            if (!Flash_IsValidCommitted(&record)) // 无效记录
            {
                sector_all_acked = false;
                continue;
            }
            if (record.state != FLASH_OUTBOX_STATE_CLOUD_ACKED) // 未云确认记录
            {
                sector_all_acked = false;
                if (record.record.record_id < oldest_record_id) // 更新最旧未上云记录号
                {
                    oldest_record_id = record.record.record_id;
                    oldest_sector = sector;
                }
            }
        }
        if (sector_all_acked) // 扇区内所有记录均已云确认
        {
            SPI_FLASH_SectorErase(FLASH_OUTBOX_REGION_START + sector * FLASH_OUTBOX_SECTOR_SIZE);
            *slot = sector * FLASH_OUTBOX_SLOTS_PER_SECTOR;
            return true;
        }
    }

    if (oldest_sector >= FLASH_OUTBOX_SLOT_COUNT) return false; // 未找到任何有效、未云确认的记录

    Flash_AppendOverwriteLog(oldest_record_id); // 记录覆盖日志
    SPI_FLASH_SectorErase(FLASH_OUTBOX_REGION_START + oldest_sector * FLASH_OUTBOX_SECTOR_SIZE);
    *slot = oldest_sector * FLASH_OUTBOX_SLOTS_PER_SECTOR;
    return true;
}

// 扫描 Outbox，找到匹配：boot_id + record_id 且状态为 COMMITTED 的记录，将其状态标记为 CLOUD_ACKED
static bool Flash_MarkCloudAcked(uint32_t boot_id, uint32_t record_id)
{
    FlashStorageRecord_t record;
    uint8_t acked_state = FLASH_OUTBOX_STATE_CLOUD_ACKED;
    uint32_t slot;

    for (slot = 0U; slot < FLASH_OUTBOX_SLOT_COUNT; slot++)
    {
        if (!Flash_ReadRecord(slot, &record)) return false; // 读取记录失败立即返回

        if (Flash_IsValidCommitted(&record) &&
            (record.state == FLASH_OUTBOX_STATE_COMMITTED) &&
            (record.record.boot_id == boot_id) &&
            (record.record.record_id == record_id))
        {
            SPI_FLASH_PageWrite(&acked_state, Flash_SlotAddress(slot) + 5U, 1U);
            return true;
        }
    }
    return false;
}

/*
 * 日志记录格式
 *
 * magic       4 B   固定为 "ILOG"
 * event_type  1 B   当前为 OUTBOX_OVERWRITE
 * state       1 B   提交状态
 * reserved    2 B
 * tick        4 B   HAL_GetTick() 时间戳
 * record_id   4 B   被覆盖扇区中最旧记录的编号
 * crc16       2 B
 * padding     14 B
*/

// Outbox 满且必须覆盖最旧未上云数据时，向日志区追加事件
static void Flash_AppendOverwriteLog(uint32_t overwritten_record_id)
{
    Flash_AppendLog(FLASH_LOG_EVENT_OUTBOX_OVERWRITE, overwritten_record_id);
}

// 计算日志记录 CRC16
static uint16_t Flash_LogRecordCrc(const FlashLogRecord_t *record)
{
    uint8_t data[15];

    memcpy(&data[0], record, 5U);
    memcpy(&data[5], ((const uint8_t *)record) + 6U, 10U);
    return Flash_Crc16Ccitt(data, sizeof(data));
}

// 检查日志记录是否有效
static bool Flash_IsValidLog(const FlashLogRecord_t *record)
{
    return (record->magic == FLASH_LOG_MAGIC) &&
           (record->state == FLASH_OUTBOX_STATE_COMMITTED) &&
           (record->event_type >= FLASH_LOG_EVENT_OUTBOX_OVERWRITE) &&
           (record->event_type <= FLASH_LOG_EVENT_MQTT_PUBACK) &&
           (record->crc16 == Flash_LogRecordCrc(record));
}

// 将一条日志插入 RAM 的“最近 10 条”缓存，并按最新在前维护顺序
static void Flash_LogCacheInsert(FlashLogEventType_t type, uint32_t tick, uint32_t argument)
{
    uint32_t index;

    taskENTER_CRITICAL();
    if (s_log_cache_count < FLASH_LOG_CACHE_LENGTH) s_log_cache_count++;
    for (index = s_log_cache_count - 1U; index > 0U; index--) s_log_cache[index] = s_log_cache[index - 1U];
    s_log_cache[0].type = type;
    s_log_cache[0].tick = tick;
    s_log_cache[0].argument = argument;
    taskEXIT_CRITICAL();
}

// STM32 启动时扫描 Flash 日志区，恢复日志写入位置和最近 10 条 RAM 缓存
static void Flash_LogScan(void)
{
    FlashLogRecord_t record;
    uint32_t slot;

    for (slot = 0U; slot < FLASH_LOG_SLOT_COUNT; slot++)
    {
        SPI_FLASH_BufferRead((uint8_t *)&record,
                             FLASH_LOG_REGION_START + slot * FLASH_LOG_RECORD_SIZE,
                             sizeof(record));
        if (record.state == FLASH_OUTBOX_STATE_ERASED)
        {
            s_next_log_slot = slot;
            return;
        }
        if (Flash_IsValidLog(&record))
        {
            Flash_LogCacheInsert((FlashLogEventType_t)record.event_type,
                                 record.tick, record.record_id);
        }
    }
    s_next_log_slot = FLASH_LOG_SLOT_COUNT;
}

// 向日志区追加事件
static void Flash_AppendLog(FlashLogEventType_t type, uint32_t argument)
{
    FlashLogRecord_t record;
    uint8_t committed_state = FLASH_OUTBOX_STATE_COMMITTED;
    uint32_t address;

    // 如果日志区已满，则擦除日志区的第一个 4 KiB 扇区，重新从 0 写入
    if (s_next_log_slot >= FLASH_LOG_SLOT_COUNT)
    {
        SPI_FLASH_SectorErase(FLASH_LOG_REGION_START);
        s_next_log_slot = 0U;
    }

    memset(&record, 0xFF, sizeof(record));
    record.magic = FLASH_LOG_MAGIC;
    record.event_type = (uint8_t)type;
    record.state = FLASH_OUTBOX_STATE_ERASED;
    record.tick = HAL_GetTick();
    record.record_id = argument;
    record.crc16 = Flash_LogRecordCrc(&record);
    address = FLASH_LOG_REGION_START + s_next_log_slot * FLASH_LOG_RECORD_SIZE;

    // 断电保护：先写入内容，再写入状态字节
    SPI_FLASH_BufferWrite((const uint8_t *)&record, address, sizeof(record));
    SPI_FLASH_PageWrite(&committed_state, address + 5U, 1U);

    // 再次回读，验证写入的日志记录是否有效
    SPI_FLASH_BufferRead((uint8_t *)&record, address, sizeof(record));
    if (Flash_IsValidLog(&record))
    {
        Flash_LogCacheInsert(type, record.tick, argument);
        s_next_log_slot++;
    }
}

// 当 STM32 ↔ ESP32 串口链路已在线时，从外部 Flash 中找出一条“已提交但尚未云确认”的旧记录，再次交给 ESPLink 发送
static void Flash_ReplayOne(void)
{
    FlashStorageRecord_t record;
    FlashOutboxRecord_t replay_record;
    uint32_t count;

    if (!ESPLink_IsOnline()) return; // 检查链路状态

    for (count = 0U; count < FLASH_OUTBOX_SLOT_COUNT; count++)
    {
        if (!Flash_ReadRecord(s_replay_slot, &record)) return;

        // 每读取一个槽位，扫描游标都会立即推进
        s_replay_slot = (s_replay_slot + 1U) % FLASH_OUTBOX_SLOT_COUNT;

        // 记录格式正确且状态为 COMMITTED 时
        if (Flash_IsValidCommitted(&record) && (record.state == FLASH_OUTBOX_STATE_COMMITTED))
        {
            replay_record = record.record;
            (void)ESPLink_QueueSensor(&replay_record, 0U);
            return;
        }
    }
}
