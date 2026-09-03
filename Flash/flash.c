#include "flash.h"

#include <string.h>

#include "ESPLink.h"
#include "main.h"
#include "queue.h"
#include "spi_flash.h"
#include "task.h"
#include "watchdog_supervisor.h"

// Outbox 记录相关
#define FLASH_OUTBOX_MAGIC                 0x424F5849UL // 记录魔数，用于识别有效 Outbox 记录
#define FLASH_OUTBOX_FORMAT_VERSION        0x01U        // 记录格式版本，用于识别有效 Outbox 记录
#define FLASH_OUTBOX_STATE_ERASED          0xFFU        // 空白 Flash 状态
#define FLASH_OUTBOX_STATE_COMMITTED       0xFEU        // 记录内容和 CRC 已写完，正式提交
#define FLASH_OUTBOX_STATE_CLOUD_ACKED     0xFCU        // 已收到 MQTT 云确认
#define FLASH_OUTBOX_RECORD_SIZE           64U          // 每条 Outbox 记录固定 64 字节
#define FLASH_OUTBOX_SECTOR_SIZE           4096U        // 每个 Flash 扇区大小，用于存储多个 Outbox 记录
#define FLASH_OUTBOX_SLOT_COUNT            (FLASH_OUTBOX_REGION_SIZE / FLASH_OUTBOX_RECORD_SIZE) // 7 MiB Outbox 区总共可容纳的记录数
#define FLASH_OUTBOX_SLOTS_PER_SECTOR      (FLASH_OUTBOX_SECTOR_SIZE / FLASH_OUTBOX_RECORD_SIZE) // 每个 Flash 扇区可容纳的记录数
#define FLASH_OUTBOX_SECTOR_COUNT           (FLASH_OUTBOX_SLOT_COUNT / FLASH_OUTBOX_SLOTS_PER_SECTOR) // Outbox 区总共可容纳的 Flash 扇区数
#define FLASH_OUTBOX_QUEUE_LENGTH          32U          // Outbox 事件队列长度，用于存储待处理的 Outbox 事件
#define FLASH_OUTBOX_REPLAY_INTERVAL_MS    1000U        // Outbox 事件重放间隔，用于处理已确认的 Outbox 记录
#define FLASH_OUTBOX_SCAN_SLOTS_PER_STEP   16U          // 单次 Flash 扫描的最大槽位数，约束高优先级任务占用时间
#define FLASH_OUTBOX_SLOT_CACHE_LENGTH     32U          // 最多缓存 32 个近期发送记录的物理槽位
#define FLASH_OUTBOX_TASK_WAIT_MS          10U          // 无扫描工作时等待事件的最长时间
#define FLASH_DIAGNOSTIC_BACKLOG_THRESHOLD_MS 30000U    // 诊断日志阈值：如果超过 30 秒没有日志记录，认为链路可能异常
#define FLASH_DIAGNOSTIC_UPDATE_INTERVAL_MS 100U        // 诊断日志更新间隔：每 100 毫秒更新一次诊断日志

// 日志记录相关
#define FLASH_LOG_MAGIC                    0x474F4C49UL // 日志记录魔数
#define FLASH_LOG_RECORD_SIZE              32U          // 每条日志记录固定 32 字节
#define FLASH_LOG_SLOT_COUNT               (FLASH_LOG_REGION_SIZE / FLASH_LOG_RECORD_SIZE) // 1 MiB 日志区总共可容纳的记录数
#define FLASH_LOG_SECTOR_SIZE              4096U        // 每个 Flash 扇区大小，用于存储多个日志记录
#define FLASH_LOG_SLOTS_PER_SECTOR         (FLASH_LOG_SECTOR_SIZE / FLASH_LOG_RECORD_SIZE) // 每个 Flash 扇区可容纳的日志记录数
#define FLASH_LOG_CACHE_LENGTH             11U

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

typedef struct
{
    uint32_t boot_id;
    uint32_t record_id;
    uint32_t slot;
    bool valid;
} FlashSlotCacheEntry_t; // Outbox 记录 slot 缓存条体

/*
 * 这是“缓存未命中 ACK”的恢复查找状态机。
 * 例如 STM32 重启后，ESP32 发送旧记录的：
 * CLOUD_ACK(old_boot_id, old_record_id)
 * 此时 RAM slot 缓存为空，但 Flash 中旧记录仍可能是 COMMITTED。该结构保存搜索断点：
 * - sector：当前搜索的扇区；
 * - slot_in_sector：当前扇区内已扫描到第几个槽位；
 * - sectors_visited：已经遍历过多少扇区；
 * - active：是否正在处理这个 ACK；
 * - boot_id / record_id：目标记录身份。
 * 所以每次任务运行只扫描一小段，下次从断点继续，而不是重新从 Outbox 开头扫描。
 */
typedef struct
{
    uint32_t boot_id;
    uint32_t record_id;
    uint32_t sector;
    uint32_t slot_in_sector;
    uint32_t sectors_visited;
    bool active;
} FlashAckSearch_t; // Outbox 记录确认搜索结构体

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
static uint8_t s_unacked_count_per_sector[FLASH_OUTBOX_SECTOR_COUNT]; // 每个 Flash 扇区未确认记录数
static FlashSlotCacheEntry_t s_slot_cache[FLASH_OUTBOX_SLOT_CACHE_LENGTH]; // Outbox 记录 slot 缓存
static uint32_t s_slot_cache_next;      // Outbox 记录 slot 缓存下一个可用位置
static FlashAckSearch_t s_ack_search;   // Outbox 记录确认搜索结构体
static uint32_t s_next_log_slot;        // 下一个日志记录存储位置
static FlashLogEntry_t s_log_cache[FLASH_LOG_CACHE_LENGTH]; // 日志记录缓存
static uint32_t s_log_cache_count;      // 日志记录缓存当前使用数量

// 诊断日志记录
static volatile bool s_persistent_backlog;          // 是否存在持久性日志记录
static volatile bool s_critical_fault;              // 是否存在严重故障

static TickType_t s_diagnostic_last_check_tick;     // 上一次诊断日志检查时间
static TickType_t s_unacked_since_tick;             // 上一次未确认记录检查时间
static bool s_diagnostic_last_check_valid;          // 上一次诊断日志检查是否有效
static bool s_unacked_since_valid;                  // 上一次未确认记录检查是否有效

static uint16_t Flash_Crc16Ccitt(const uint8_t *data, uint32_t length);
static uint16_t Flash_RecordCrc(const FlashStorageRecord_t *record);
static uint32_t Flash_SlotAddress(uint32_t slot);
static bool Flash_ReadRecord(uint32_t slot, FlashStorageRecord_t *record);
static bool Flash_IsErased(const FlashStorageRecord_t *record);
static bool Flash_IsValidCommitted(const FlashStorageRecord_t *record);
static bool Flash_WriteRecord(uint32_t slot, const FlashOutboxRecord_t *record);
static bool Flash_FindFreeSlot(uint32_t *slot);
static bool Flash_ReclaimSector(uint32_t *slot);
static bool Flash_MarkCloudAckedAtSlot(uint32_t boot_id, uint32_t record_id, uint32_t slot);
static void Flash_SlotCacheStore(uint32_t boot_id, uint32_t record_id, uint32_t slot);
static bool Flash_SlotCacheLookup(uint32_t boot_id, uint32_t record_id, uint32_t *slot);
static void Flash_AckSearchStart(uint32_t boot_id, uint32_t record_id);
static void Flash_AckSearchStep(void);
static void Flash_HandleCloudAck(uint32_t boot_id, uint32_t record_id);
static void Flash_ProcessEvent(const FlashEvent_t *event);
static bool Flash_HasUnackedRecords(void);
static void Flash_UpdateDiagnosticBacklog(void);
static void Flash_AppendOverwriteLog(uint32_t overwritten_record_id);
static uint16_t Flash_LogRecordCrc(const FlashLogRecord_t *record);
static bool Flash_IsErasedLogSlot(const FlashLogRecord_t *record);
static bool Flash_IsValidLog(const FlashLogRecord_t *record);
static void Flash_LogCacheInsert(FlashLogEventType_t type, uint32_t tick, uint32_t argument);
static void Flash_LogCacheRestore(FlashLogEventType_t type, uint32_t tick, uint32_t argument);
static void Flash_LogScan(void);
static void Flash_AppendLog(FlashLogEventType_t type, uint32_t argument);
static bool Flash_ReplayStep(void);

bool Flash_OutboxInit(uint32_t boot_id)
{
    FlashStorageRecord_t record;    // 读取到的一条 Flash 记录
    uint32_t slot;                  // 扫描位置
    uint32_t max_record_id = 0U;    // 扫描到的最大记录号
    bool have_record = false;       // 是否找到任何有效记录
    bool have_empty_slot = false;   // 是否找到任何空槽位
    const bool erase_chip_on_boot =
        HAL_GPIO_ReadPin(PY25Q64_ERASE_GPIO_Port, PY25Q64_ERASE_Pin) == GPIO_PIN_SET;

    if (SPI_FLASH_ReadID() != FLASH_ID) return false;

    s_event_queue = xQueueCreate(FLASH_OUTBOX_QUEUE_LENGTH, sizeof(FlashEvent_t));
    if (s_event_queue == NULL) return false;

    s_boot_id = boot_id;
    s_next_slot = 0U;
    s_replay_slot = 0U;
    memset(s_unacked_count_per_sector, 0, sizeof(s_unacked_count_per_sector));
    memset(s_slot_cache, 0, sizeof(s_slot_cache));
    memset(&s_ack_search, 0, sizeof(s_ack_search));
    s_slot_cache_next = 0U;
    s_next_log_slot = 0U;
    s_log_cache_count = 0U;

    s_persistent_backlog = false;
    s_critical_fault = false;
    s_diagnostic_last_check_valid = false;
    s_unacked_since_valid = false;

    // 如果 PB1 高电平，请求擦除完整 8 MiB
    if (erase_chip_on_boot)
    {
        SPI_FLASH_ChipErase();
        s_next_record_id = 1U;
        return true;
    }
    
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
        // 统计 COMMITTED 记录数
        if (Flash_IsValidCommitted(&record) && (record.state == FLASH_OUTBOX_STATE_COMMITTED))
        {
            s_unacked_count_per_sector[slot / FLASH_OUTBOX_SLOTS_PER_SECTOR]++;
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

bool Flash_OutboxHasPersistentBacklog(void)
{
    return s_persistent_backlog;
}

bool Flash_HasCriticalFault(void)
{
    return s_critical_fault;
}

// Outbox 任务，负责处理传感器采样数据和云确认数据
void Flash_OutboxTask(void *argument)
{
    FlashEvent_t event;

    (void)argument;
    for (;;)
    {
        Watchdog_ReportProgress(WATCHDOG_TASK_FLASH); // 报告任务进度，防止看门狗超时
        Flash_UpdateDiagnosticBacklog();

        /*
         * 正在进行的缓存未命中 ACK 查找：
         * 如果正在找旧 ACK，先执行 ACK 查找步骤，再主动延时 1 ms
         * 此时新补发暂停，避免对同一未确认集合进行无意义重复发送
         */
        if (s_ack_search.active)
        {
            Flash_AckSearchStep();
            vTaskDelay(pdMS_TO_TICKS(1U));
            continue;
        }

        // 已经在 Flash 事件队列中的事件
        if (xQueueReceive(s_event_queue, &event, 0U) == pdPASS)
        {
            Flash_ProcessEvent(&event);
            continue;
        }

        // 已到一秒周期的补发分片
        if ((xTaskGetTickCount() - s_last_replay_tick) >= pdMS_TO_TICKS(FLASH_OUTBOX_REPLAY_INTERVAL_MS))
        {
            if (!Flash_HasUnackedRecords() || Flash_ReplayStep()) s_last_replay_tick = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(1U));
            continue;
        }

        // 阻塞等待最多 10 ms 的新事件，让更低优先级的任务正常运行
        if (xQueueReceive(s_event_queue, &event, pdMS_TO_TICKS(FLASH_OUTBOX_TASK_WAIT_MS)) == pdPASS)
        {
            Flash_ProcessEvent(&event);
        }
    }
}

static void Flash_ProcessEvent(const FlashEvent_t *event)
{
    FlashOutboxRecord_t record;
    uint32_t slot;

    if (event == NULL) return;

    if (event->type == FLASH_EVENT_SAMPLE) // 收到 SAMPLE
    {
        record.record_id = s_next_record_id++;
        record.boot_id = s_boot_id;
        record.uptime_ms = event->data.sample.uptime_ms;
        record.temperature_x10 = event->data.sample.temperature_x10;
        record.humidity_x10 = event->data.sample.humidity_x10;
        record.illuminance_x1000 = event->data.sample.illuminance_x1000;
        record.valid_mask = event->data.sample.valid_mask;
        record.reserved_flags = 0U;
        record.reserved = 0U;

        // 找空闲槽位；若没有则回收扇区
        if (!Flash_FindFreeSlot(&slot) && !Flash_ReclaimSector(&slot))
        {
            s_critical_fault = true;
            return;
        }
        if (!Flash_WriteRecord(slot, &record)) // 写入 Flash 失败，记录日志
        {
            s_critical_fault = true;
            Flash_AppendLog(FLASH_LOG_EVENT_OUTBOX_WRITE_FAILED, record.record_id);
            return;
        }

        // 只有 Flash 记录已成功提交，才把该记录加入扇区待确认计数
        s_unacked_count_per_sector[slot / FLASH_OUTBOX_SLOTS_PER_SECTOR]++;
        s_next_slot = (slot + 1U) % FLASH_OUTBOX_SLOT_COUNT;

        // 若 ESPLink 队列满，记录仍保留在 Flash、计数仍为未确认，等待之后补发扫描
        if (ESPLink_QueueSensor(&record, 0U) == pdPASS)
        {
            // 只有真的投递给 ESPLink，才缓存其 slot
            Flash_SlotCacheStore(record.boot_id, record.record_id, slot);
        }
    }
    else if (event->type == FLASH_EVENT_CLOUD_ACK) // 收到 CLOUD_ACK
    {
        Flash_HandleCloudAck(event->data.cloud_ack.boot_id, event->data.cloud_ack.record_id);
    }
    else if (event->type == FLASH_EVENT_LOG) // 收到 LOG
    {
        Flash_AppendLog(event->data.log.type, event->data.log.argument);
    }
}

// 检查是否有任何未确认的 Outbox 记录，遍历所有扇区，不读取外部 P25Q64
static bool Flash_HasUnackedRecords(void)
{
    uint32_t sector;

    for (sector = 0U; sector < FLASH_OUTBOX_SECTOR_COUNT; sector++)
    {
        if (s_unacked_count_per_sector[sector] > 0U) return true;
    }
    return false;
}

// 更新诊断日志记录
static void Flash_UpdateDiagnosticBacklog(void)
{
    TickType_t now = xTaskGetTickCount();
    
    // 限制为每 100 ms 更新一次诊断日志
    if (s_diagnostic_last_check_valid
        && ((now - s_diagnostic_last_check_tick) < pdMS_TO_TICKS(FLASH_DIAGNOSTIC_UPDATE_INTERVAL_MS)))
    {
        return;
    }
    s_diagnostic_last_check_tick = now;
    s_diagnostic_last_check_valid = true;

    // 检查是否有任何未确认记录
    if (!Flash_HasUnackedRecords())
    {
        s_persistent_backlog = false;
        s_unacked_since_valid = false;
        return;
    }

    // 有未确认记录，但这是本轮连续积压的首次发现
    if (!s_unacked_since_valid)
    {
        s_unacked_since_tick = now;
        s_unacked_since_valid = true;
        return;
    }

    // 未确认记录持续存在超过阈值，记录为持久性日志记录，闪烁黄灯
    if ((now - s_unacked_since_tick) >= pdMS_TO_TICKS(FLASH_DIAGNOSTIC_BACKLOG_THRESHOLD_MS))
    {
        s_persistent_backlog = true;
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

        // 每扫描 16 个槽位，报告一次任务进度，防止看门狗超时
        if ((index % FLASH_OUTBOX_SCAN_SLOTS_PER_STEP) == 0U)
        {
            Watchdog_ReportProgress(WATCHDOG_TASK_FLASH);
        }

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

            // 每扫描 16 个槽位，报告一次任务进度，防止看门狗超时
            if ((index % FLASH_OUTBOX_SCAN_SLOTS_PER_STEP) == 0U)
            {
                Watchdog_ReportProgress(WATCHDOG_TASK_FLASH);
            }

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
            s_unacked_count_per_sector[sector] = 0U;
            *slot = sector * FLASH_OUTBOX_SLOTS_PER_SECTOR;
            return true;
        }
    }

    if (oldest_sector >= FLASH_OUTBOX_SLOT_COUNT) return false; // 未找到任何有效、未云确认的记录

    Flash_AppendOverwriteLog(oldest_record_id); // 记录覆盖日志
    SPI_FLASH_SectorErase(FLASH_OUTBOX_REGION_START + oldest_sector * FLASH_OUTBOX_SECTOR_SIZE);
    s_unacked_count_per_sector[oldest_sector] = 0U; // 扇区内未确认计数清零
    *slot = oldest_sector * FLASH_OUTBOX_SLOTS_PER_SECTOR;
    return true;
}

// 将指定 boot_id 和 record_id 的槽位标记为已云确认
static bool Flash_MarkCloudAckedAtSlot(uint32_t boot_id, uint32_t record_id, uint32_t slot)
{
    FlashStorageRecord_t record;
    uint8_t acked_state = FLASH_OUTBOX_STATE_CLOUD_ACKED;
    uint32_t sector;

    // 读取记录，验证是否有效且匹配 boot_id 和 record_id
    if (!Flash_ReadRecord(slot, &record) || !Flash_IsValidCommitted(&record) ||
        (record.record.boot_id != boot_id) || (record.record.record_id != record_id))
    {
        return false;
    }

    if (record.state == FLASH_OUTBOX_STATE_CLOUD_ACKED) return true;
    if (record.state != FLASH_OUTBOX_STATE_COMMITTED) return false;

    // 若仍是 COMMITTED，写状态字节 0xFC 到 Flash，标记为已云确认
    SPI_FLASH_PageWrite(&acked_state, Flash_SlotAddress(slot) + 5U, 1U);
    if (!Flash_ReadRecord(slot, &record) || !Flash_IsValidCommitted(&record) ||
        (record.state != FLASH_OUTBOX_STATE_CLOUD_ACKED) ||
        (record.record.boot_id != boot_id) || (record.record.record_id != record_id))
    {
        return false;
    }

    // 对应扇区未确认计数减一
    sector = slot / FLASH_OUTBOX_SLOTS_PER_SECTOR;
    if (s_unacked_count_per_sector[sector] > 0U) s_unacked_count_per_sector[sector]--;
    return true;
}

// 存储指定 boot_id 和 record_id 的 slot 缓存
static void Flash_SlotCacheStore(uint32_t boot_id, uint32_t record_id, uint32_t slot)
{
    FlashSlotCacheEntry_t *entry = &s_slot_cache[s_slot_cache_next];

    entry->boot_id = boot_id;
    entry->record_id = record_id;
    entry->slot = slot;
    entry->valid = true;
    s_slot_cache_next = (s_slot_cache_next + 1U) % FLASH_OUTBOX_SLOT_CACHE_LENGTH;
}

// 在 RAM 中查找指定 boot_id 和 record_id 的 slot 缓存
static bool Flash_SlotCacheLookup(uint32_t boot_id, uint32_t record_id, uint32_t *slot)
{
    uint32_t index;

    if (slot == NULL) return false;
    for (index = 0U; index < FLASH_OUTBOX_SLOT_CACHE_LENGTH; index++)
    {
        if (s_slot_cache[index].valid && (s_slot_cache[index].boot_id == boot_id) &&
            (s_slot_cache[index].record_id == record_id))
        {
            *slot = s_slot_cache[index].slot;
            return true;
        }
    }
    return false;
}

// 初始化：开始云确认搜索
static void Flash_AckSearchStart(uint32_t boot_id, uint32_t record_id)
{
    s_ack_search.boot_id = boot_id;     // 本次 CLOUD_ACK 对应的 STM32 启动 ID
    s_ack_search.record_id = record_id; // 本次 ACK 对应的 Outbox 记录 ID
    s_ack_search.sector = 0U;           // 当前扇区索引
    s_ack_search.slot_in_sector = 0U;   // 当前扇区槽位索引
    s_ack_search.sectors_visited = 0U;  // 已完整跳过/扫描过的扇区数量
    s_ack_search.active = true;         // 是否仍有一个 ACK 查找任务在进行
}

/*
 * 该函数的规则：
 * 1. 若当前扇区 s_unacked_count_per_sector[sector] == 0，不读 Flash，直接跳下一个扇区。
 * 2. 若计数非零，读取该扇区当前槽位。
 * 3. 每次最多实际读取 16 个槽位。
 * 4. 每扫描完整个扇区的 64 槽，切到下一个扇区。
 * 5. 找到精确匹配的：
 */
static void Flash_AckSearchStep(void)
{
    FlashStorageRecord_t record;
    uint32_t scanned_slots = 0U;
    uint32_t slot;

    // 扫描未确认记录，最多扫描 FLASH_OUTBOX_SCAN_SLOTS_PER_STEP 个槽位
    while (s_ack_search.active && (scanned_slots < FLASH_OUTBOX_SCAN_SLOTS_PER_STEP))
    {
        // 遍历所有扇区后仍未找到，结束搜索
        if (s_ack_search.sectors_visited >= FLASH_OUTBOX_SECTOR_COUNT)
        {
            s_ack_search.active = false;
            return;
        }

        // 当前扇区没有未确认记录，直接跳到下一个扇区
        if (s_unacked_count_per_sector[s_ack_search.sector] == 0U)
        {
            s_ack_search.sector = (s_ack_search.sector + 1U) % FLASH_OUTBOX_SECTOR_COUNT;
            s_ack_search.slot_in_sector = 0U;
            s_ack_search.sectors_visited++;
            continue;
        }

        // 算出绝对 slot
        slot = s_ack_search.sector * FLASH_OUTBOX_SLOTS_PER_SECTOR + s_ack_search.slot_in_sector;

        // 推进当前扇区槽位索引，扫描槽位数加一
        s_ack_search.slot_in_sector++;
        scanned_slots++;

        //  读取当前槽位并验证有效性，标记为已云确认
        if (Flash_ReadRecord(slot, &record) && Flash_IsValidCommitted(&record) &&
            (record.state == FLASH_OUTBOX_STATE_COMMITTED) &&
            (record.record.boot_id == s_ack_search.boot_id) &&
            (record.record.record_id == s_ack_search.record_id))
        {
            (void)Flash_MarkCloudAckedAtSlot(s_ack_search.boot_id, s_ack_search.record_id, slot);
            s_ack_search.active = false;
            return;
        }

        // 扫描完整个扇区的 64 槽，切到下一个扇区
        if (s_ack_search.slot_in_sector >= FLASH_OUTBOX_SLOTS_PER_SECTOR)
        {
            s_ack_search.sector = (s_ack_search.sector + 1U) % FLASH_OUTBOX_SECTOR_COUNT;
            s_ack_search.slot_in_sector = 0U;
            s_ack_search.sectors_visited++; // 防止无限循环
        }
    }
}

// 处理云确认
static void Flash_HandleCloudAck(uint32_t boot_id, uint32_t record_id)
{
    uint32_t slot;

    if (Flash_SlotCacheLookup(boot_id, record_id, &slot) &&
        Flash_MarkCloudAckedAtSlot(boot_id, record_id, slot))
    {
        return;
    }

    // 若 RAM slot 缓存未命中，则启动搜索状态机，分片扫描 Flash 扇区
    Flash_AckSearchStart(boot_id, record_id);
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

// 检查日志槽位是否全为 0xFF，表示该槽位从未使用或所在扇区刚擦除
static bool Flash_IsErasedLogSlot(const FlashLogRecord_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    uint32_t index;

    for (index = 0U; index < sizeof(*record); index++)
    {
        if (bytes[index] != FLASH_OUTBOX_STATE_ERASED) return false;
    }
    return true;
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

// 将一条日志恢复到 RAM 的“最近 11 条”缓存，按最新在前维护顺序
static void Flash_LogCacheRestore(FlashLogEventType_t type, uint32_t tick, uint32_t argument)
{
    if (s_log_cache_count >= FLASH_LOG_CACHE_LENGTH) return;

    s_log_cache[s_log_cache_count].type = type;
    s_log_cache[s_log_cache_count].tick = tick;
    s_log_cache[s_log_cache_count].argument = argument;
    s_log_cache_count++;
}

static void Flash_LogScan(void)
{
    FlashLogRecord_t record;
    uint32_t slot;
    uint32_t newest_slot;
    bool found_erased_slot = false;

    // 顺序扫描 32768 个 32 B 日志槽位，寻找第一个“整条记录均为 0xFF”的槽位
    for (slot = 0U; slot < FLASH_LOG_SLOT_COUNT; slot++)
    {
        SPI_FLASH_BufferRead((uint8_t *)&record,
                             FLASH_LOG_REGION_START + slot * FLASH_LOG_RECORD_SIZE,
                             sizeof(record));
        if (Flash_IsErasedLogSlot(&record))
        {
            s_next_log_slot = slot;
            found_erased_slot = true;
            break;
        }
    }

    // 如果没有找到未使用的槽位，说明整个 1 MiB 都已写满，将写入头设为槽位 0
    if (!found_erased_slot) s_next_log_slot = 0U;

    // 从“写指针前一个槽位”开始反向扫描，寻找所有有效日志记录，最多扫描 11 个槽位
    newest_slot = (s_next_log_slot + FLASH_LOG_SLOT_COUNT - 1U) % FLASH_LOG_SLOT_COUNT;
    for (slot = 0U; (slot < FLASH_LOG_SLOT_COUNT) && (s_log_cache_count < FLASH_LOG_CACHE_LENGTH); slot++)
    {
        SPI_FLASH_BufferRead((uint8_t *)&record,
                             FLASH_LOG_REGION_START + newest_slot * FLASH_LOG_RECORD_SIZE,
                             sizeof(record));
        if (Flash_IsValidLog(&record))
        {
            Flash_LogCacheRestore((FlashLogEventType_t)record.event_type, record.tick, record.record_id); // 恢复有效日志记录到缓存
        }
        newest_slot = (newest_slot + FLASH_LOG_SLOT_COUNT - 1U) % FLASH_LOG_SLOT_COUNT;
    }
}

// 向日志区追加一条日志记录，掉电安全
static void Flash_AppendLog(FlashLogEventType_t type, uint32_t argument)
{
    FlashLogRecord_t record;
    uint8_t committed_state = FLASH_OUTBOX_STATE_COMMITTED;
    uint32_t address;

    // 首先将写指针规范到环形范围内，并回读目标槽位
    s_next_log_slot %= FLASH_LOG_SLOT_COUNT;
    address = FLASH_LOG_REGION_START + s_next_log_slot * FLASH_LOG_RECORD_SIZE;
    SPI_FLASH_BufferRead((uint8_t *)&record, address, sizeof(record));

    // 若目标槽位已不是擦除态，表示环形写指针已经追上最旧日志所在扇区
    if (!Flash_IsErasedLogSlot(&record))
    {
        s_next_log_slot = (s_next_log_slot / FLASH_LOG_SLOTS_PER_SECTOR) * FLASH_LOG_SLOTS_PER_SECTOR;
        SPI_FLASH_SectorErase(FLASH_LOG_REGION_START + s_next_log_slot * FLASH_LOG_RECORD_SIZE);
        address = FLASH_LOG_REGION_START + s_next_log_slot * FLASH_LOG_RECORD_SIZE;
    }

    memset(&record, 0xFF, sizeof(record));
    record.magic = FLASH_LOG_MAGIC;
    record.event_type = (uint8_t)type;
    record.state = FLASH_OUTBOX_STATE_ERASED;
    record.tick = HAL_GetTick();
    record.record_id = argument;
    record.crc16 = Flash_LogRecordCrc(&record);
    // 断电保护：先写入内容，再写入状态字节
    SPI_FLASH_BufferWrite((const uint8_t *)&record, address, sizeof(record));
    SPI_FLASH_PageWrite(&committed_state, address + 5U, 1U);

    // 再次回读，验证写入的日志记录是否有效
    SPI_FLASH_BufferRead((uint8_t *)&record, address, sizeof(record));
    if (Flash_IsValidLog(&record))
    {
        Flash_LogCacheInsert(type, record.tick, argument);
    }
    // 更新写指针，指向下一个槽位
    s_next_log_slot = (s_next_log_slot + 1U) % FLASH_LOG_SLOT_COUNT;
}

// 当 STM32 ↔ ESP32 串口链路已在线时，分片找出一条“已提交但尚未云确认”的旧记录，再次交给 ESPLink 发送
static bool Flash_ReplayStep(void)
{
    FlashStorageRecord_t record;
    FlashOutboxRecord_t replay_record;
    uint32_t sector;
    uint32_t count;

    if (!ESPLink_IsOnline()) return false; // 检查链路状态

    for (count = 0U; count < FLASH_OUTBOX_SCAN_SLOTS_PER_STEP; count++) // 最多循环 16 次
    {
        sector = s_replay_slot / FLASH_OUTBOX_SLOTS_PER_SECTOR;
        if (s_unacked_count_per_sector[sector] == 0U) // 若当前扇区未确认计数为零
        {
            for (sector = 0U; sector < FLASH_OUTBOX_SECTOR_COUNT; sector++)
            {
                // 在 RAM 中寻找下一个计数非零的扇区，并将游标跳到该扇区第一个槽位
                const uint32_t candidate_sector =
                    ((s_replay_slot / FLASH_OUTBOX_SLOTS_PER_SECTOR) + sector) % FLASH_OUTBOX_SECTOR_COUNT;
                if (s_unacked_count_per_sector[candidate_sector] > 0U)
                {
                    s_replay_slot = candidate_sector * FLASH_OUTBOX_SLOTS_PER_SECTOR;
                    break;
                }
            }
            if (sector >= FLASH_OUTBOX_SECTOR_COUNT) return false;
        }

        // 找到待确认扇区后，才读 Flash
        if (!Flash_ReadRecord(s_replay_slot, &record)) return false;
        s_replay_slot = (s_replay_slot + 1U) % FLASH_OUTBOX_SLOT_COUNT;

        // 若记录有效且仍为 COMMITTED，则尝试交给 ESPLink
        if (Flash_IsValidCommitted(&record) && (record.state == FLASH_OUTBOX_STATE_COMMITTED))
        {
            replay_record = record.record;
            if (ESPLink_QueueSensor(&replay_record, 0U) == pdPASS)
            {
                // 投递成功后也写入 slot 缓存，便于未来 CLOUD_ACK 直接定位
                Flash_SlotCacheStore(replay_record.boot_id, replay_record.record_id,
                                     (s_replay_slot + FLASH_OUTBOX_SLOT_COUNT - 1U) % FLASH_OUTBOX_SLOT_COUNT);
            }
            return true; // 找到一条候选记录后立即返回 true，最多每秒补发一条
        }
    }
    return false;
}
