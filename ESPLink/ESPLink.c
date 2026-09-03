#include "ESPLink.h"

#include <string.h>

#include "flash.h"
#include "queue.h"
#include "rtc.h"
#include "semphr.h"
#include "task.h"
#include "usart.h"
#include "watchdog_supervisor.h"

#define ESP_LINK_ROLE_STM32                 0x01U           // STM32 角色
#define ESP_LINK_CAP_COBS                   (1UL << 0)      // COBS 编码能力
#define ESP_LINK_CAP_CRC16                  (1UL << 1)      // CRC16 校验能力
#define ESP_LINK_CAP_LINK_ACK               (1UL << 2)      // 链接确认能力
#define ESP_LINK_CAP_NETWORK_STATUS         (1UL << 3)      // 网络状态能力

#define ESP_LINK_RX_DMA_SIZE                256U                                // 接收 DMA 缓冲区大小
#define ESP_LINK_MAX_RAW_FRAME              (7U + ESP_LINK_MAX_PAYLOAD + 2U)    // 最大原始帧大小
#define ESP_LINK_MAX_WIRE_FRAME             160U                                // 最大线帧大小
#define ESP_LINK_SENSOR_QUEUE_LENGTH        16U                                 // 传感器队列长度
#define ESP_LINK_ACK_TIMEOUT_MS             300U                                // 确认超时时间
#define ESP_LINK_HELLO_INTERVAL_MS          1000U                               // Hello 间隔时间
#define ESP_LINK_PARTIAL_TIMEOUT_MS         50U                                 // 部分超时时间

#define ESP_LINK_FLAG_ACK_REQUESTED         0x01U                               // 确认请求标志

typedef struct
{
    uint16_t sequence;          // 序列号
    FlashOutboxRecord_t record; // 采样记录
    uint8_t retry_count;        // 重试次数
    bool waiting_ack;           // 是否等待确认
    bool retry_pending;         // 是否有重试任务
    TickType_t deadline;        // 确认超时时间
    TickType_t retry_due;       // 重试超时时间
} ESPLinkPendingSensor_t; // 当前正在等待 ESP 确认的一条采样记录

static QueueHandle_t s_sensor_queue;
static SemaphoreHandle_t s_tx_complete;
static TaskHandle_t s_task_handle;
static uint8_t s_rx_dma_buffer[ESP_LINK_RX_DMA_SIZE];
static volatile uint16_t s_rx_dma_size;
static volatile bool s_rx_error;
static TickType_t s_last_rx_tick;
static uint8_t s_rx_frame[ESP_LINK_MAX_WIRE_FRAME];
static uint16_t s_rx_frame_length;
static uint8_t s_tx_wire[ESP_LINK_MAX_WIRE_FRAME];
static bool s_link_online;
static bool s_mqtt_status_known;
static bool s_mqtt_connected;
static uint32_t s_boot_id; // STM32 当前启动周期标识
static uint16_t s_sequence; // STM32 发送帧的 16 位递增序号
static TickType_t s_last_hello_tick;
static ESPLinkPendingSensor_t s_pending;

static uint16_t ESPLink_Crc16Ccitt(const uint8_t *data, uint16_t length);
static uint16_t ESPLink_ReadU16(const uint8_t *data);
static uint32_t ESPLink_ReadU32(const uint8_t *data);
static void ESPLink_WriteU16(uint8_t *data, uint16_t value);
static void ESPLink_WriteU32(uint8_t *data, uint32_t value);
static uint16_t ESPLink_CobsEncode(const uint8_t *input, uint16_t input_length, uint8_t *output, uint16_t output_capacity);
static uint16_t ESPLink_CobsDecode(const uint8_t *input, uint16_t input_length, uint8_t *output, uint16_t output_capacity);
static bool ESPLink_SendFrame(ESPLinkMessageType_t type, uint8_t flags, const uint8_t *payload, uint16_t payload_length, uint16_t *sequence_out);
static void ESPLink_SendHello(void);
static void ESPLink_ProcessRx(void);
static void ESPLink_ProcessByte(uint8_t byte);
static void ESPLink_ProcessRawFrame(const uint8_t *raw, uint16_t raw_length);
static void ESPLink_HandleHello(const uint8_t *payload, uint16_t length);
static void ESPLink_HandleHelloAck(const uint8_t *payload, uint16_t length);
static void ESPLink_HandleLinkAck(const uint8_t *payload, uint16_t length);
static void ESPLink_HandleCloudAck(const uint8_t *payload, uint16_t length);
static void ESPLink_HandleNetworkStatus(const uint8_t *payload, uint16_t length);
static void ESPLink_HandleLogEvent(const uint8_t *payload, uint16_t length);
static bool ESPLink_SendSensor(const FlashOutboxRecord_t *record);
static void ESPLink_ServicePendingSensor(void);
static uint32_t ESPLink_CreateBootId(void);
static void ESPLink_StartReceive(void);

// 初始化 ESPLink 模块
bool ESPLink_Init(uint32_t boot_id)
{
    s_sensor_queue = xQueueCreate(ESP_LINK_SENSOR_QUEUE_LENGTH, sizeof(FlashOutboxRecord_t));
    s_tx_complete = xSemaphoreCreateBinary();
    if ((s_sensor_queue == NULL) || (s_tx_complete == NULL)) return false; // 创建队列或信号量失败返回

    s_boot_id = (boot_id != 0U) ? boot_id : ESPLink_CreateBootId();
    s_sequence = (uint16_t)s_boot_id;
    s_last_hello_tick = xTaskGetTickCount() - pdMS_TO_TICKS(ESP_LINK_HELLO_INTERVAL_MS); // 设为当前时间减 1 秒，使任务启动后能立即发送 HELLO
    memset(&s_pending, 0, sizeof(s_pending));
    return true;
}

// Flash Outbox 初始化时使用，让 Flash 记录和 UART 协议使用同一个 STM32 启动标识
uint32_t ESPLink_GetBootId(void)
{
    return s_boot_id;
}

// 将一条已经写入外部 Flash 的记录放入 s_sensor_queue
BaseType_t ESPLink_QueueSensor(const FlashOutboxRecord_t *record, TickType_t wait_ticks)
{
    if ((record == NULL) || (s_sensor_queue == NULL)) return pdFAIL;
    return xQueueSend(s_sensor_queue, record, wait_ticks);
}

// 检查是否与 ESP 连接
bool ESPLink_IsOnline(void)
{
    return s_link_online;
}

bool ESPLink_IsMqttConnected(void)
{
    return s_link_online && s_mqtt_status_known && s_mqtt_connected;
}

// ESPLink 主任务，负责协议状态机
void ESPLink_Task(void *argument)
{
    FlashOutboxRecord_t record; // 从 s_sensor_queue 取出的待发 Flash 记录
    TickType_t now;

    (void)argument;
    s_task_handle = xTaskGetCurrentTaskHandle();
    ESPLink_StartReceive();
    for (;;)
    {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10U)) != 0U) ESPLink_ProcessRx();
        now = xTaskGetTickCount();

        // 如果接收缓冲区有数据，且 COBS 半帧超过 50 ms，丢弃当前半帧
        if ((s_rx_frame_length != 0U) && ((now - s_last_rx_tick) >= pdMS_TO_TICKS(ESP_LINK_PARTIAL_TIMEOUT_MS))) s_rx_frame_length = 0U;

        // 如果链路未在线，且当前时间超过上一次发送 HELLO 时间间隔，发送 HELLO
        if (!s_link_online && ((now - s_last_hello_tick) >= pdMS_TO_TICKS(ESP_LINK_HELLO_INTERVAL_MS))) ESPLink_SendHello();

        ESPLink_ServicePendingSensor(); // 处理 ACK、超时和重传

        // 如果没有正在等待 ACK 的记录，且 s_sensor_queue 有数据，取出一条记录发送给 ESP
        if (!s_pending.waiting_ack && (xQueueReceive(s_sensor_queue, &record, 0U) == pdPASS))
        {
            s_pending.record = record;
            s_pending.retry_count = 0U;
            s_pending.retry_pending = false;
            s_pending.waiting_ack = ESPLink_SendSensor(&s_pending.record);
        }

        Watchdog_ReportProgress(WATCHDOG_TASK_ESP_LINK); // 报告任务进度，防止看门狗超时
    }
}

// USART1 的“DMA 接收至空闲”回调入口
void ESPLink_OnUartRxEventFromISR(UART_HandleTypeDef *huart, uint16_t size)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if ((huart == &huart1) && (size <= sizeof(s_rx_dma_buffer)))
    {
        s_rx_dma_size = size;
        if (s_task_handle != NULL)
        {
            vTaskNotifyGiveFromISR(s_task_handle, &higher_priority_task_woken);
            portYIELD_FROM_ISR(higher_priority_task_woken);
        }
    }
}

// USART1 的“错误”回调入口
void ESPLink_OnUartErrorFromISR(UART_HandleTypeDef *huart)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (huart == &huart1)
    {
        s_rx_error = true;
        if (s_task_handle != NULL)
        {
            vTaskNotifyGiveFromISR(s_task_handle, &higher_priority_task_woken);
            portYIELD_FROM_ISR(higher_priority_task_woken);
        }
    }
}

// USART1 的“发送完成”回调入口
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if ((huart == &huart1) && (s_tx_complete != NULL))
    {
        xSemaphoreGiveFromISR(s_tx_complete, &higher_priority_task_woken); // 在中断中释放 s_tx_complete 信号量
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}

static uint16_t ESPLink_Crc16Ccitt(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t bit;

    while (length-- > 0U)
    {
        crc ^= (uint16_t)(*data++) << 8U;
        for (bit = 0U; bit < 8U; bit++) crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);

    }
    return crc;
}

static uint16_t ESPLink_ReadU16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static uint32_t ESPLink_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) | ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}

static void ESPLink_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}

static void ESPLink_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}

// 将原始帧编码为不含 0x00 的 COBS 数据，返回编码后的数据长度
static uint16_t ESPLink_CobsEncode(const uint8_t *input, uint16_t input_length,
                                   uint8_t *output, uint16_t output_capacity)
{
    uint16_t input_index = 0U;      // 当前读取位置
    uint16_t output_index = 1U;     // 当前写入位置
    uint16_t code_index = 0U;       // 当前 COBS 长度码位置
    uint8_t code = 1U;              // 本段非零数据长度

    if ((input == NULL) || (output == NULL) || (output_capacity == 0U)) return 0U;

    while (input_index < input_length)
    {
        if (output_index >= output_capacity) return 0U;

        if (input[input_index] == 0U)   // 遇到 0x00，写入长度码并重置本段非零数据长度
        {
            output[code_index] = code;
            code = 1U;
            code_index = output_index++;
            input_index++;
        }
        else   // 遇到非零数据，写入输出缓冲区并增加本段非零数据长度
        {
            output[output_index++] = input[input_index++];
            code++;
            if (code == 0xFFU)   // 本段非零数据长度超过 0xFF，写入长度码并重置本段非零数据长度
            {
                output[code_index] = code;
                code = 1U;
                if (output_index >= output_capacity) return 0U;
                code_index = output_index++;
            }
        }
    }
    if (code_index >= output_capacity) return 0U;

    output[code_index] = code;
    return output_index;
}

// 将 COBS 数据解码为原始帧，返回解码后的数据长度
static uint16_t ESPLink_CobsDecode(const uint8_t *input, uint16_t input_length, uint8_t *output, uint16_t output_capacity)
{
    uint16_t input_index = 0U;
    uint16_t output_index = 0U;
    uint8_t code;
    uint8_t index;

    while (input_index < input_length)
    {
        code = input[input_index++];

        // 如果长度码为 0 或者解码后的数据长度超过输出缓冲区容量，则返回 0
        if ((code == 0U) || ((uint16_t)(input_index + code - 1U) > input_length)) return 0U;

        // 将本段非零数据写入输出缓冲区
        for (index = 1U; index < code; index++)
        {
            if (output_index >= output_capacity) return 0U;
            output[output_index++] = input[input_index++];
        }

        // 如果本段非零数据长度为 0xFF，且当前位置不是输入数据末尾，则写入 0x00
        if ((code != 0xFFU) && (input_index < input_length))
        {
            if (output_index >= output_capacity) return 0U;
            output[output_index++] = 0U;
        }
    }
    return output_index;
}

static bool ESPLink_SendFrame(ESPLinkMessageType_t type, uint8_t flags,
                              const uint8_t *payload, uint16_t payload_length,
                              uint16_t *sequence_out)
{
    uint8_t raw[ESP_LINK_MAX_RAW_FRAME]; // 原始帧缓冲区
    uint16_t sequence;                   // 序列号
    uint16_t raw_length;                 // 原始帧数据长度
    uint16_t wire_length;                // 编码后的 COBS 数据长度
    uint16_t crc;                        // CRC 值

    // 检查 payload 长度是否超过最大允许长度或 payload 为 NULL 且长度不为 0
    if ((payload_length > ESP_LINK_MAX_PAYLOAD) || ((payload_length != 0U) && (payload == NULL))) return false;

    sequence = ++s_sequence;
    raw[0] = ESP_LINK_PROTOCOL_VERSION;
    raw[1] = (uint8_t)type;
    raw[2] = flags;

    ESPLink_WriteU16(&raw[3], sequence);
    ESPLink_WriteU16(&raw[5], payload_length);
    if (payload_length != 0U) memcpy(&raw[7], payload, payload_length);
    raw_length = 7U + payload_length;
    crc = ESPLink_Crc16Ccitt(raw, raw_length);
    ESPLink_WriteU16(&raw[raw_length], crc);
    raw_length += 2U;

    // 将原始帧进行 COBS 编码，并将编码后的数据放入发送帧结构体中
    wire_length = ESPLink_CobsEncode(raw, raw_length, s_tx_wire, sizeof(s_tx_wire) - 1U);
    if ((wire_length == 0U) || (wire_length >= sizeof(s_tx_wire))) return false;
    s_tx_wire[wire_length++] = 0U;

    (void)xSemaphoreTake(s_tx_complete, 0U); // 清除“上一次发送遗留的完成信号”
    if (HAL_UART_Transmit_DMA(&huart1, s_tx_wire, wire_length) != HAL_OK) return false; // 发送 DMA 数据
    if (xSemaphoreTake(s_tx_complete, pdMS_TO_TICKS(50U)) != pdPASS) // 等待本次 DMA 发送完成
    {
        (void)HAL_UART_AbortTransmit(&huart1);
        return false;
    }
    if (sequence_out != NULL) *sequence_out = sequence; // 成功时通过 sequence_out 返回帧序号
    return true;
}

static void ESPLink_SendHello(void)
{
    uint8_t payload[10];

    payload[0] = ESP_LINK_ROLE_STM32;
    payload[1] = ESP_LINK_PROTOCOL_VERSION;
    ESPLink_WriteU32(&payload[2], s_boot_id);
    ESPLink_WriteU32(&payload[6], ESP_LINK_CAP_COBS | ESP_LINK_CAP_CRC16 | ESP_LINK_CAP_LINK_ACK | ESP_LINK_CAP_NETWORK_STATUS);
    (void)ESPLink_SendFrame(ESP_LINK_MSG_HELLO, 0U, payload, sizeof(payload), NULL);
    s_last_hello_tick = xTaskGetTickCount();
}

// 处理接收 DMA 数据
static void ESPLink_ProcessRx(void)
{
    uint16_t index; // 遍历 DMA 缓冲的下标
    uint16_t count = s_rx_dma_size; // 本次 DMA 已接收字节数，从 s_rx_dma_size 读取

    s_rx_dma_size = 0U;
    if (s_rx_error) // 若 s_rx_error 已置位，清除错误标志和当前半帧
    {
        s_rx_error = false;
        s_rx_frame_length = 0U;
    }
    for (index = 0U; index < count; index++) ESPLink_ProcessByte(s_rx_dma_buffer[index]);
    ESPLink_StartReceive();
}

// 处理一个 UART 字节
static void ESPLink_ProcessByte(uint8_t byte)
{
    uint8_t raw[ESP_LINK_MAX_RAW_FRAME];
    uint16_t raw_length;

    s_last_rx_tick = xTaskGetTickCount();
    if (byte == 0U)
    {
        if (s_rx_frame_length != 0U) // 若字节是 0x00 且当前半帧长度不为 0，进行 COBS 解码后处理原始帧
        {
            raw_length = ESPLink_CobsDecode(s_rx_frame, s_rx_frame_length, raw, sizeof(raw));
            if (raw_length != 0U) ESPLink_ProcessRawFrame(raw, raw_length);
        }
        s_rx_frame_length = 0U;
        return;
    }
    if (s_rx_frame_length < sizeof(s_rx_frame)) s_rx_frame[s_rx_frame_length++] = byte; // 若字节不是 0x00 且缓存未满，追加到 s_rx_frame
    else s_rx_frame_length = 0U; // 缓存满则清空整帧，等待下一个 0x00 重新同步
}

// 验证并分派原始协议帧
static void ESPLink_ProcessRawFrame(const uint8_t *raw, uint16_t raw_length)
{
    uint16_t payload_length;
    uint16_t received_crc;

    if ((raw_length < 9U) || (raw[0] != ESP_LINK_PROTOCOL_VERSION)) return;

    // 读取 payload 长度，并验证 payload 长度和 CRC 是否正确
    payload_length = ESPLink_ReadU16(&raw[5]);
    if ((payload_length > ESP_LINK_MAX_PAYLOAD) || (raw_length != (uint16_t)(9U + payload_length))) return;
    received_crc = ESPLink_ReadU16(&raw[7U + payload_length]);
    if (received_crc != ESPLink_Crc16Ccitt(raw, 7U + payload_length)) return;

    // 处理不同类型的消息
    switch ((ESPLinkMessageType_t)raw[1])
    {
        case ESP_LINK_MSG_HELLO:
            ESPLink_HandleHello(&raw[7], payload_length);
            break;
        case ESP_LINK_MSG_HELLO_ACK:
            ESPLink_HandleHelloAck(&raw[7], payload_length);
            break;
        case ESP_LINK_MSG_LINK_ACK:
            ESPLink_HandleLinkAck(&raw[7], payload_length);
            break;
        case ESP_LINK_MSG_CLOUD_ACK:
            ESPLink_HandleCloudAck(&raw[7], payload_length);
            break;
        case ESP_LINK_MSG_NETWORK_STATUS:
            ESPLink_HandleNetworkStatus(&raw[7], payload_length);
            break;
        case ESP_LINK_MSG_LOG_EVENT:
            ESPLink_HandleLogEvent(&raw[7], payload_length);
            break;
        default:
            break;
    }
}

/*
 * HELLO 与 HELLO_ACK 消息格式
 * 偏移  长度  字段
 * 0     1     role
 * 1     1     protocol_version
 * 2     4     boot_id，小端
 * 6     4     capabilities，小端
*/

// 处理 HELLO 消息
static void ESPLink_HandleHello(const uint8_t *payload, uint16_t length)
{
    uint8_t response[10];

    if ((length != sizeof(response)) || (payload[1] != ESP_LINK_PROTOCOL_VERSION)) return;

    if (!s_link_online)
    {
        (void)Flash_LogSubmit(FLASH_LOG_EVENT_ESP_LINK_ONLINE, 0U, 0U);
        s_mqtt_status_known = false;
        s_mqtt_connected = false;
    }
    s_link_online = true;
    response[0] = ESP_LINK_ROLE_STM32;
    response[1] = ESP_LINK_PROTOCOL_VERSION;
    ESPLink_WriteU32(&response[2], s_boot_id);
    ESPLink_WriteU32(&response[6], ESP_LINK_CAP_COBS | ESP_LINK_CAP_CRC16 | ESP_LINK_CAP_LINK_ACK | ESP_LINK_CAP_NETWORK_STATUS);
    (void)ESPLink_SendFrame(ESP_LINK_MSG_HELLO_ACK, 0U, response, sizeof(response), NULL);
}

// 处理 HELLO_ACK 消息
static void ESPLink_HandleHelloAck(const uint8_t *payload, uint16_t length)
{
    if ((length == 10U) && (payload[1] == ESP_LINK_PROTOCOL_VERSION))
    {
        if (!s_link_online)
        {
            (void)Flash_LogSubmit(FLASH_LOG_EVENT_ESP_LINK_ONLINE, 0U, 0U);
            s_mqtt_status_known = false;
            s_mqtt_connected = false;
        }
        s_link_online = true;
    }
}

/* 
 * 其中 ESP32 现有的 8 字节载荷中：
 * - payload[0]：Wi‑Fi 状态
 * - payload[1]：MQTT 状态，2 为已连接，0 为未连接
 * - payload[2..7]：链路标志、RSSI、IPv4 等
 */
static void ESPLink_HandleNetworkStatus(const uint8_t *payload, uint16_t length)
{
    if ((length != 8U) || ((payload[1] != 0U) && (payload[1] != 2U))) return;

    s_mqtt_connected = payload[1] == 2U;
    s_mqtt_status_known = true;
}

static void ESPLink_HandleLogEvent(const uint8_t *payload, uint16_t length)
{
    FlashLogEventType_t type;

    if (length != 5U) return;
    type = (FlashLogEventType_t)payload[0];
    if ((type < FLASH_LOG_EVENT_MQTT_CONNECTED) || (type > FLASH_LOG_EVENT_MQTT_PUBACK)) return;
    (void)Flash_LogSubmit(type, ESPLink_ReadU32(&payload[1]), 0U);
}

/*
 * LINK_ACK 与 CLOUD_ACK 消息格式
 * 偏移  长度  字段
 * 0     1     acked_type
 * 1     1     result
 * 2     2     reserved
 * 4     4     boot_id，小端
 * 8     4     record_id，小端
*/

// 处理 ESP 对 SENSOR_DATA 的链路确认
static void ESPLink_HandleLinkAck(const uint8_t *payload, uint16_t length)
{
    uint32_t boot_id;
    uint32_t record_id;

    if ((length != 12U) || (payload[0] != ESP_LINK_MSG_SENSOR_DATA) || (payload[1] != 0U)) return;

    boot_id = ESPLink_ReadU32(&payload[4]);
    record_id = ESPLink_ReadU32(&payload[8]);
    if (s_pending.waiting_ack && (s_pending.record.boot_id == boot_id) && (s_pending.record.record_id == record_id))
    {   
        // 记录完成“ESP 已接收”的链路确认
        s_pending.waiting_ack = false;
        s_pending.retry_pending = false;
    }
}

// 处理 ESP 对 CLOUD_DATA 的链路确认
static void ESPLink_HandleCloudAck(const uint8_t *payload, uint16_t length)
{
    if ((length == 12U) && (payload[0] == ESP_LINK_MSG_SENSOR_DATA) && (payload[1] == 0U))
    {
        (void)Flash_OutboxAcknowledgeCloud(ESPLink_ReadU32(&payload[4]), ESPLink_ReadU32(&payload[8]), 0U);
    }
}

/*
 * SENSOR_DATA 消息格式
 * 偏移  长度  字段
 * 0     4     boot_id
 * 4     4     record_id
 * 8     4     uptime_ms
 * 12    2     temperature_x10
 * 14    2     humidity_x10
 * 16    4     illuminance_x1000
 * 20    1     valid_mask
*/

// 将 Flash Outbox 记录组装成 21 字节 SENSOR_DATA payload
static bool ESPLink_SendSensor(const FlashOutboxRecord_t *record)
{
    uint8_t payload[21];

    ESPLink_WriteU32(&payload[0], record->boot_id);
    ESPLink_WriteU32(&payload[4], record->record_id);
    ESPLink_WriteU32(&payload[8], record->uptime_ms);
    ESPLink_WriteU16(&payload[12], (uint16_t)record->temperature_x10);
    ESPLink_WriteU16(&payload[14], record->humidity_x10);
    ESPLink_WriteU32(&payload[16], record->illuminance_x1000);
    payload[20] = record->valid_mask;
    if (!ESPLink_SendFrame(ESP_LINK_MSG_SENSOR_DATA, ESP_LINK_FLAG_ACK_REQUESTED, payload, sizeof(payload), &s_pending.sequence)) return false;
    s_pending.deadline = xTaskGetTickCount() + pdMS_TO_TICKS(ESP_LINK_ACK_TIMEOUT_MS);
    return true;
}

// 管理当前待确认记录
static void ESPLink_ServicePendingSensor(void)
{
    static const uint16_t retry_backoff_ms[] = {100U, 250U, 500U}; // 三次重传前的退避时间
    TickType_t now = xTaskGetTickCount();

    /* s_pending 结构体定义
     *
     * typedef struct
     * {
     *      uint16_t sequence;          // 序列号
     *      FlashOutboxRecord_t record; // 采样记录
     *      uint8_t retry_count;        // 重试次数(0-2)
     *      bool waiting_ack;           // 是否等待确认
     *      bool retry_pending;         // 是否有重试任务
     *      TickType_t deadline;        // 确认超时时间
     *      TickType_t retry_due;       // 重试超时时间
     * } ESPLinkPendingSensor_t;
    */

    if (!s_pending.waiting_ack) return; // 没有待确认记录直接返回
    
    if (s_pending.retry_pending) // 退避等待状态
    {       
        // 时间到达判断，表示当前时间 now 已经达到或超过 retry_due
        if ((now - s_pending.retry_due) < (TickType_t)0x80000000UL)
        {
            s_pending.retry_pending = false; // 清除“等待退避”状态
            (void)ESPLink_SendSensor(&s_pending.record);
        }
        return;
    }

    // ACK 超时判断，表示当前时间已达到或超过本次 ACK 的 300 ms 截止时间
    // 即：发出 SENSOR_DATA → 300 ms 内未收到成功 LINK_ACK → 进入超时处理
    if ((now - s_pending.deadline) < (TickType_t)0x80000000UL) 
    {
        if (s_pending.retry_count >= (sizeof(retry_backoff_ms) / sizeof(retry_backoff_ms[0])))
        {
            s_pending.waiting_ack = false;
            (void)Flash_LogSubmit(FLASH_LOG_EVENT_ESP_LINK_ACK_TIMEOUT, s_pending.record.record_id, 0U);
            if (s_link_online) (void)Flash_LogSubmit(FLASH_LOG_EVENT_ESP_LINK_OFFLINE, 0U, 0U);
            s_link_online = false; // 三次重传超时，认为链路已断开
            s_mqtt_status_known = false;
            s_mqtt_connected = false;
            return;
        }
        s_pending.retry_due = now + pdMS_TO_TICKS(retry_backoff_ms[s_pending.retry_count++]);
        s_pending.retry_pending = true;
    }
}

// 生成 STM32 本次启动标识
static uint32_t ESPLink_CreateBootId(void)
{
    const uint32_t *uid = (const uint32_t *)UID_BASE;
    // 返回值异或：芯片 UID 三个 32 位字、HAL_GetTick()当前时间、s_boot_id 变量的地址
    return uid[0] ^ uid[1] ^ uid[2] ^ HAL_GetTick() ^ (uint32_t)(uintptr_t)&s_boot_id;
}

// 启动接收 DMA
static void ESPLink_StartReceive(void)
{
    (void)HAL_UART_AbortReceive(&huart1); // 中止可能残留的旧接收
    __HAL_UART_CLEAR_OREFLAG(&huart1); // 清除溢出错误标志
    __HAL_UART_CLEAR_IDLEFLAG(&huart1); // 清除空闲标志
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buffer, sizeof(s_rx_dma_buffer));
    if (huart1.hdmarx != NULL) __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT); // 禁用半传输中断
}
