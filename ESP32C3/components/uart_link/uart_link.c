#include "uart_link.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "network.h"

// 硬件与资源定义
#define UART_LINK_UART_NUM                 UART_NUM_1
#define UART_LINK_TX_GPIO                  GPIO_NUM_21
#define UART_LINK_RX_GPIO                  GPIO_NUM_20
#define UART_LINK_BAUD_RATE                115200                               
#define UART_LINK_DRIVER_RX_BUFFER         512                                  // ESP-IDF UART 驱动的接收缓冲区大小，单位字节
#define UART_LINK_EVENT_QUEUE_LENGTH       16                                   // 事件队列长度，单位元素
#define UART_LINK_TX_QUEUE_LENGTH          16                                   // 发送队列长度，单位元素
#define UART_LINK_UPLINK_QUEUE_LENGTH      16                                   // 上行队列长度，单位元素
#define UART_LINK_DEDUPE_SLOTS             32                                   // 去重槽位数量

// 协议与限制定义
#define UART_LINK_PROTOCOL_VERSION         0x01U                                // 协议版本号
#define UART_LINK_MAX_PAYLOAD              128U                                 // 最大有效载荷长度，单位字节
#define UART_LINK_MAX_RAW_FRAME            (7U + UART_LINK_MAX_PAYLOAD + 2U)    // 原始帧最大 7 + payload + 2 CRC，即 137 字节
#define UART_LINK_MAX_WIRE_FRAME           160U                                 // COBS 编码并追加分隔符后的最大存储空间
#define UART_LINK_STATUS_INTERVAL_MS       30000U                               // 状态更新间隔，单位毫秒
#define UART_LINK_PARTIAL_TIMEOUT_MS       50U                                  // 部分超时时间，单位毫秒

// 消息类型
#define UART_LINK_MSG_HELLO                0x01U
#define UART_LINK_MSG_HELLO_ACK            0x02U
#define UART_LINK_MSG_SENSOR_DATA          0x10U
#define UART_LINK_MSG_LINK_ACK             0x11U
#define UART_LINK_MSG_CLOUD_ACK            0x12U
#define UART_LINK_MSG_NETWORK_STATUS       0x13U
#define UART_LINK_MSG_LOG_EVENT             0x14U

// 角色与能力定义
#define UART_LINK_ROLE_ESP32               0x02U                                 // ESP32 角色
#define UART_LINK_CAP_COBS                 (1UL << 0)                            // COBS 编码能力
#define UART_LINK_CAP_CRC16                (1UL << 1)                            // CRC16 校验能力
#define UART_LINK_CAP_LINK_ACK             (1UL << 2)                            // 链接确认能力
#define UART_LINK_CAP_NETWORK_STATUS       (1UL << 3)                            // 网络状态能力

// 数据结构体定义
typedef struct
{
    uint16_t length;
    uint8_t bytes[UART_LINK_MAX_WIRE_FRAME];
} uart_link_tx_frame_t; //  COBS 发送帧结构体

typedef struct
{
    uint32_t boot_id;
    uint32_t record_id;
    bool valid;
    bool cloud_acked; // “已云确认”状态，用于补发 CLOUD_ACK
} uart_link_dedupe_entry_t; // 去重槽位结构体

static QueueHandle_t s_uart_event_queue;
static QueueHandle_t s_tx_queue;
static QueueHandle_t s_uplink_queue;

static const char *TAG = "uart_uplink";
static uint16_t s_sequence;                                         // 本端每发送一帧递增的 16 位序号                                
static uint32_t s_boot_id;                                          // ESP 本次启动随机生成的 32 位标识
static bool s_link_online;                                          // 链接状态
static volatile bool s_mqtt_connected;                              // MQTT 会话状态
static uint8_t s_encoded_frame[UART_LINK_MAX_WIRE_FRAME];           // 编码后的接收帧
static size_t s_encoded_length;                                     // 编码后的接收帧长度
static TickType_t s_last_rx_tick;                                   // 上次接收时间戳

static uart_link_dedupe_entry_t s_dedupe[UART_LINK_DEDUPE_SLOTS];   // 去重槽位数组
static size_t s_dedupe_next;                                        // 下一个去重槽位索引

/* 
 * 去重表自旋锁，原因是现在有两个不同任务访问去重表：
 * - UART 接收任务：检查重复、登记新记录；
 * - MQTT 回调任务：Broker PUBACK 后标记 cloud_acked=true
*/
static portMUX_TYPE s_dedupe_lock = portMUX_INITIALIZER_UNLOCKED;

// 静态函数声明
static uint16_t crc16_ccitt(const uint8_t *data, size_t length);
static uint16_t read_u16_le(const uint8_t *data);
static uint32_t read_u32_le(const uint8_t *data);
static void write_u16_le(uint8_t *data, uint16_t value);
static void write_u32_le(uint8_t *data, uint32_t value);
static size_t cobs_encode(const uint8_t *input, size_t input_length, uint8_t *output, size_t output_capacity);
static size_t cobs_decode(const uint8_t *input, size_t input_length, uint8_t *output, size_t output_capacity);
static esp_err_t queue_frame(uint8_t type, uint8_t flags, const uint8_t *payload, size_t payload_length);
static void send_hello(void);
static void send_hello_ack(void);
static void send_network_status(void);
static void send_link_ack(uint32_t boot_id, uint32_t record_id, uint8_t result);
static void send_cloud_ack(uint32_t boot_id, uint32_t record_id, uint8_t result);
static void process_encoded_frame(const uint8_t *encoded, size_t encoded_length);
static void process_sensor_data(const uint8_t *payload, size_t payload_length);
static bool sensor_seen(uint32_t boot_id, uint32_t record_id);
static bool sensor_cloud_acked(uint32_t boot_id, uint32_t record_id);
static void remember_sensor(uint32_t boot_id, uint32_t record_id);
static void network_event_handler(void *handler_arg, esp_event_base_t event_base, int32_t event_id, void *event_data);
static void uart_rx_task(void *argument);
static void uart_tx_task(void *argument);
static void uart_status_task(void *argument);

esp_err_t uart_link_report_log(uart_link_log_event_t event, uint32_t argument)
{
    uint8_t payload[5];

    if (s_tx_queue == NULL) return ESP_ERR_INVALID_STATE;
    payload[0] = (uint8_t)event;
    write_u32_le(&payload[1], argument);
    return queue_frame(UART_LINK_MSG_LOG_EVENT, 0U, payload, sizeof(payload));
}

esp_err_t uart_link_init(void)
{   
    const uart_config_t config = {
        .baud_rate = UART_LINK_BAUD_RATE,          // 115200 波特率
        .data_bits = UART_DATA_8_BITS,             // 8
        .parity = UART_PARITY_DISABLE,             // N
        .stop_bits = UART_STOP_BITS_1,             // 1
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,     // 无流控
        .source_clk = UART_SCLK_DEFAULT,           // 默认时钟源
    };
    esp_err_t err;

    // 创建队列
    s_uart_event_queue = xQueueCreate(UART_LINK_EVENT_QUEUE_LENGTH, sizeof(uart_event_t));
    s_tx_queue = xQueueCreate(UART_LINK_TX_QUEUE_LENGTH, sizeof(uart_link_tx_frame_t));
    s_uplink_queue = xQueueCreate(UART_LINK_UPLINK_QUEUE_LENGTH, sizeof(uart_link_sensor_data_t));
    if ((s_uart_event_queue == NULL) || (s_tx_queue == NULL) || (s_uplink_queue == NULL)) {
        return ESP_ERR_NO_MEM;
    }

    // 配置 UART 参数
    err = uart_param_config(UART_LINK_UART_NUM, &config);
    if (err == ESP_OK) err = uart_set_pin(UART_LINK_UART_NUM, UART_LINK_TX_GPIO, UART_LINK_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err == ESP_OK) err = uart_driver_install(UART_LINK_UART_NUM, UART_LINK_DRIVER_RX_BUFFER, 0, UART_LINK_EVENT_QUEUE_LENGTH, &s_uart_event_queue, 0);
    if (err != ESP_OK) return err;

    // 初始化 ESP 本次启动随机生成的 32 位标识
    s_boot_id = esp_random();
    if (s_boot_id == 0U) {
        s_boot_id = 1U;
    }
    ESP_LOGI(TAG, "ESPLink local boot_id=%" PRIu32, s_boot_id);
    s_sequence = (uint16_t)s_boot_id;

    // 注册网络事件处理函数
    err = esp_event_handler_register(NETWORK_EVENT, ESP_EVENT_ANY_ID, network_event_handler, NULL);
    if (err != ESP_OK) {
        uart_driver_delete(UART_LINK_UART_NUM);
        return err;
    }
    
    // 创建接收、发送、状态三个任务
    if (xTaskCreate(uart_rx_task, "uart_link_rx", 4096, NULL, 12, NULL) != pdPASS ||
        xTaskCreate(uart_tx_task, "uart_link_tx", 3072, NULL, 11, NULL) != pdPASS ||
        xTaskCreate(uart_status_task, "uart_link_status", 3072, NULL, 8, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    send_hello();
    return ESP_OK;
}

// 计算 CRC-16/CCITT-FALSE，初始值为 0xFFFF，多项式为 0x1021
static uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;

    while (length-- > 0U) {
        crc ^= (uint16_t)(*data++) << 8U;
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x8000U) != 0U ? (uint16_t)((crc << 1U) ^ 0x1021U)
                                         : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}

// 将原始帧编码为不含 0x00 的 COBS 数据，返回编码后的数据长度
static size_t cobs_encode(const uint8_t *input, size_t input_length, uint8_t *output, size_t output_capacity)
{
    size_t input_index = 0U;    // 当前读取位置
    size_t output_index = 1U;   // 当前写入位置
    size_t code_index = 0U;     // 当前 COBS 长度码位置
    uint8_t code = 1U;          // 本段非零数据长度

    if (output_capacity == 0U) return 0U;

    while (input_index < input_length) {

        if (output_index >= output_capacity) return 0U;

        if (input[input_index] == 0U) { // 遇到 0x00，写入长度码并重置本段非零数据长度
            output[code_index] = code;
            code = 1U;
            code_index = output_index++;
            input_index++;
        } else { // 遇到非零数据，写入数据并递增本段非零数据长度
            output[output_index++] = input[input_index++];
            code++;

            if (code == 0xFFU) { // 本段非零数据长度为 0xFF，写入长度码并重置本段非零数据长度
                output[code_index] = code;
                code = 1U;
                if (output_index >= output_capacity) return 0U;
                code_index = output_index++;
            }
        }
    }
    output[code_index] = code;
    return output_index;
}

// 将 COBS 编码数据解码为原始帧，返回解码后的数据长度
static size_t cobs_decode(const uint8_t *input, size_t input_length, uint8_t *output, size_t output_capacity)
{
    size_t input_index = 0U;
    size_t output_index = 0U;

    while (input_index < input_length) {

        const uint8_t code = input[input_index++];

        // 如果长度码为 0 或者解码后的数据长度超过输出缓冲区容量，则返回 0
        if (code == 0U || (input_index + code - 1U > input_length)) return 0U;

        // 将本段非零数据写入输出缓冲区
        for (uint8_t index = 1U; index < code; index++) {
            if (output_index >= output_capacity) return 0U;
            output[output_index++] = input[input_index++];
        }

        // 如果本段非零数据长度为 0xFF，且当前位置不是输入数据末尾，则写入 0x00
        if (code != 0xFFU && input_index < input_length) {
            if (output_index >= output_capacity) return 0U;
            output[output_index++] = 0U;
        }
    }
    return output_index;
}

/*
 * @brief 构造原始帧：协议版本 | 类型 | flags | sequence | payload长度 | payload | CRC
 * 
 * @param type 消息类型
 * @param flags 消息标志位（0x00 表示无标志位，0x01 表示需要确认）
 * @param payload 消息 payload 数据
 * @param payload_length payload 数据长度
 * 
 * @return esp_err_t 错误码
 */
static esp_err_t queue_frame(uint8_t type, uint8_t flags, const uint8_t *payload, size_t payload_length)
{
    uint8_t raw[UART_LINK_MAX_RAW_FRAME];   // 原始帧缓冲区
    uart_link_tx_frame_t frame;             // 发送帧结构体
    size_t raw_length;                      // 原始帧长度
    uint16_t crc;                           // CRC 值

    // 检查 payload 长度是否超过最大允许长度或 payload 为 NULL 且长度不为 0
    if (payload_length > UART_LINK_MAX_PAYLOAD ||
        (payload_length != 0U && payload == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    raw[0] = UART_LINK_PROTOCOL_VERSION;
    raw[1] = type;
    raw[2] = flags;

    write_u16_le(&raw[3], ++s_sequence);
    write_u16_le(&raw[5], (uint16_t)payload_length);
    if (payload_length != 0U) memcpy(&raw[7], payload, payload_length);
    raw_length = 7U + payload_length;
    crc = crc16_ccitt(raw, raw_length);
    write_u16_le(&raw[raw_length], crc);
    raw_length += 2U;

    // 将原始帧进行 COBS 编码，并将编码后的数据放入发送帧结构体中
    frame.length = (uint16_t)cobs_encode(raw, raw_length, frame.bytes, sizeof(frame.bytes) - 1U);
    if (frame.length == 0U) return ESP_ERR_INVALID_SIZE;
    frame.bytes[frame.length++] = 0U;
    return xQueueSend(s_tx_queue, &frame, 0U) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM; // 发送发送帧到发送队列
}

// 发送 Hello 消息：角色 | 版本 | s_boot_id | 能力位图
static void send_hello(void)
{
    uint8_t payload[10];

    payload[0] = UART_LINK_ROLE_ESP32;
    payload[1] = UART_LINK_PROTOCOL_VERSION;
    write_u32_le(&payload[2], s_boot_id);
    write_u32_le(&payload[6], UART_LINK_CAP_COBS | UART_LINK_CAP_CRC16 | UART_LINK_CAP_LINK_ACK | UART_LINK_CAP_NETWORK_STATUS);
    (void)queue_frame(UART_LINK_MSG_HELLO, 0U, payload, sizeof(payload));
}

// 发送 Hello Ack 消息：角色 | 版本 | s_boot_id | 能力位图
static void send_hello_ack(void)
{
    uint8_t payload[10];

    payload[0] = UART_LINK_ROLE_ESP32;
    payload[1] = UART_LINK_PROTOCOL_VERSION;
    write_u32_le(&payload[2], s_boot_id);
    write_u32_le(&payload[6], UART_LINK_CAP_COBS | UART_LINK_CAP_CRC16 | UART_LINK_CAP_LINK_ACK | UART_LINK_CAP_NETWORK_STATUS);
    (void)queue_frame(UART_LINK_MSG_HELLO_ACK, 0U, payload, sizeof(payload));
}

/*
 * @brief 构造 8 字节 NETWORK_STATUS。
 *
 * payload[0]：Wi‑Fi 状态；当前只有未联网 0、已获 IP 2。
 * payload[1]：MQTT 状态；当前固定 0，表示未配置。
 * payload[2]：状态位；bit0 为 IP 有效，bit1 为 UART 链路在线。
 * payload[3]：RSSI；不可用时为 -127。
 * payload[4..7]：IPv4 四段。
 * 
 * ip：从 network 组件获得的字符串 IP。
 * rssi_dbm：当前 Wi‑Fi RSSI。
 * a、b、c、d：解析 IP 后的四段数值。
*/
static void send_network_status(void)
{
    uint8_t payload[8] = {0};
    char ip[16];
    int8_t rssi_dbm = -127;
    unsigned int a;
    unsigned int b;
    unsigned int c;
    unsigned int d;

    if (network_is_connected()) {
        
        payload[0] = 2U;
        payload[2] = 0x01U;

        if (network_get_rssi(&rssi_dbm) == ESP_OK) payload[3] = (uint8_t)rssi_dbm;
        else payload[3] = (uint8_t)-127;
  
        if (network_get_ip(ip, sizeof(ip)) == ESP_OK 
            && sscanf(ip, "%u.%u.%u.%u", &a, &b, &c, &d) == 4 
            && a <= 255U && b <= 255U && c <= 255U && d <= 255U) {
            payload[4] = (uint8_t)a;
            payload[5] = (uint8_t)b;
            payload[6] = (uint8_t)c;
            payload[7] = (uint8_t)d;
        }
    } else {
        payload[0] = 0U;
        payload[3] = (uint8_t)-127;
    }

    // TBD: MQTT 状态当前固定 0，表示未配置
    payload[1] = s_mqtt_connected ? 2U : 0U;
    
    if (s_link_online) payload[2] |= 0x02U;
    else payload[2] &= ~0x02U;
    
    (void)queue_frame(UART_LINK_MSG_NETWORK_STATUS, 0U, payload, sizeof(payload));
}

// 构造 12 字节 LINK_ACK
static void send_link_ack(uint32_t boot_id, uint32_t record_id, uint8_t result)
{
    uint8_t payload[12] = {0};

    payload[0] = UART_LINK_MSG_SENSOR_DATA; // 表示这是对 SENSOR_DATA 的确认
    payload[1] = result; // 0 表示成功，非 0 表示失败
    write_u32_le(&payload[4], boot_id);
    write_u32_le(&payload[8], record_id);
    (void)queue_frame(UART_LINK_MSG_LINK_ACK, 0U, payload, sizeof(payload));
}

// 构造 12 字节 CLOUD_ACK
static void send_cloud_ack(uint32_t boot_id, uint32_t record_id, uint8_t result)
{
    uint8_t payload[12] = {0};

    payload[0] = UART_LINK_MSG_SENSOR_DATA;
    payload[1] = result;
    write_u32_le(&payload[4], boot_id);
    write_u32_le(&payload[8], record_id);
    (void)queue_frame(UART_LINK_MSG_CLOUD_ACK, 0U, payload, sizeof(payload));
}

// 检查传感器数据是否已存在，若发现相同 boot_id + record_id，返回 true
static bool sensor_seen(uint32_t boot_id, uint32_t record_id)
{
    bool seen = false;

    portENTER_CRITICAL(&s_dedupe_lock);
    for (size_t index = 0U; index < UART_LINK_DEDUPE_SLOTS; index++) {
        if (s_dedupe[index].valid && s_dedupe[index].boot_id == boot_id &&
            s_dedupe[index].record_id == record_id) {
            seen = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_dedupe_lock);
    return seen;
}

static bool sensor_cloud_acked(uint32_t boot_id, uint32_t record_id)
{
    bool cloud_acked = false;

    portENTER_CRITICAL(&s_dedupe_lock);
    for (size_t index = 0U; index < UART_LINK_DEDUPE_SLOTS; index++) {
        if (s_dedupe[index].valid && s_dedupe[index].boot_id == boot_id &&
            s_dedupe[index].record_id == record_id) {
            cloud_acked = s_dedupe[index].cloud_acked;
            break;
        }
    }
    portEXIT_CRITICAL(&s_dedupe_lock);
    return cloud_acked;
}

// 记录传感器数据，若已存在相同 boot_id + record_id，不记录
// 写入位置循环移动；第 33 条开始覆盖最早的一项
static void remember_sensor(uint32_t boot_id, uint32_t record_id)
{
    portENTER_CRITICAL(&s_dedupe_lock);
    s_dedupe[s_dedupe_next].boot_id = boot_id;
    s_dedupe[s_dedupe_next].record_id = record_id;
    s_dedupe[s_dedupe_next].valid = true;
    s_dedupe[s_dedupe_next].cloud_acked = false;
    s_dedupe_next = (s_dedupe_next + 1U) % UART_LINK_DEDUPE_SLOTS;
    portEXIT_CRITICAL(&s_dedupe_lock);
}

// 处理 SENSOR_DATA 消息
static void process_sensor_data(const uint8_t *payload, size_t payload_length)
{
    uart_link_sensor_data_t sensor;

    if (payload_length != 21U) return; // 要求 payload 必须是 21 字节

    /*
     * 字节偏移  长度  字段
     * 0         4    boot_id
     * 4         4    record_id
     * 8         4    uptime_ms
     * 12        2    temperature_x10
     * 14        2    humidity_x10
     * 16        4    illuminance_x1000
     * 20        1    valid_mask
    */

    sensor.boot_id = read_u32_le(&payload[0]);
    sensor.record_id = read_u32_le(&payload[4]);
    sensor.uptime_ms = read_u32_le(&payload[8]);
    sensor.temperature_x10 = (int16_t)read_u16_le(&payload[12]);
    sensor.humidity_x10 = read_u16_le(&payload[14]);
    sensor.illuminance_x1000 = read_u32_le(&payload[16]);
    sensor.valid_mask = payload[20];

    // 若已经接收过，直接重新发送成功 ACK，不重复入队
    if (sensor_seen(sensor.boot_id, sensor.record_id)) {
        send_link_ack(sensor.boot_id, sensor.record_id, 0U);
        if (sensor_cloud_acked(sensor.boot_id, sensor.record_id)) {
            send_cloud_ack(sensor.boot_id, sensor.record_id, 0U);
        }
        return;
    }

    // 若未接收过，尝试放入 s_uplink_queue，若失败则发送失败 ACK
    if (xQueueSend(s_uplink_queue, &sensor, 0U) != pdPASS) {
        send_link_ack(sensor.boot_id, sensor.record_id, 1U);
        return;
    }
    remember_sensor(sensor.boot_id, sensor.record_id);
    send_link_ack(sensor.boot_id, sensor.record_id, 0U);
}

// MQTT 组件读取上行队列的接口
esp_err_t uart_link_receive_uplink(uart_link_sensor_data_t *sensor, uint32_t timeout_ms)
{
    TickType_t wait_ticks;

    if (sensor == NULL || s_uplink_queue == NULL) return ESP_ERR_INVALID_STATE;
    wait_ticks = timeout_ms == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xQueueReceive(s_uplink_queue, sensor, wait_ticks) == pdPASS ? ESP_OK : ESP_ERR_TIMEOUT;
}

// Broker 确认入口
esp_err_t uart_link_acknowledge_cloud(uint32_t boot_id, uint32_t record_id)
{
    bool found = false;

    portENTER_CRITICAL(&s_dedupe_lock);
    for (size_t index = 0U; index < UART_LINK_DEDUPE_SLOTS; index++) {
        if (s_dedupe[index].valid && s_dedupe[index].boot_id == boot_id &&
            s_dedupe[index].record_id == record_id) {
            s_dedupe[index].cloud_acked = true;
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_dedupe_lock);
    if (!found) return ESP_ERR_NOT_FOUND;

    send_cloud_ack(boot_id, record_id, 0U);
    return ESP_OK;
}

void uart_link_set_mqtt_connected(bool connected)
{
    s_mqtt_connected = connected;
    send_network_status();
}

// 对单个完整 COBS 帧解码：验证协议版本、payload 长度和 CRC
static void process_encoded_frame(const uint8_t *encoded, size_t encoded_length)
{
    uint8_t raw[UART_LINK_MAX_RAW_FRAME]; // 解码后的原始帧
    size_t raw_length = cobs_decode(encoded, encoded_length, raw, sizeof(raw));
    const uint8_t *payload;
    size_t payload_length;

    if (raw_length < 9U || raw[0] != UART_LINK_PROTOCOL_VERSION) return;

    // 读取 payload 长度，并验证 payload 长度和 CRC 是否正确
    payload_length = read_u16_le(&raw[5]);
    if (payload_length > UART_LINK_MAX_PAYLOAD || raw_length != 9U + payload_length ||
        read_u16_le(&raw[7U + payload_length]) != crc16_ccitt(raw, 7U + payload_length)) {
        return;
    }

    // 处理不同类型的消息
    payload = &raw[7];
    switch (raw[1]) {
        case UART_LINK_MSG_HELLO:
            if (payload_length == 10U && payload[1] == UART_LINK_PROTOCOL_VERSION) {
                s_link_online = true;
                send_hello_ack();
                send_network_status();
            }
            break;
        case UART_LINK_MSG_HELLO_ACK:
            if (payload_length == 10U && payload[1] == UART_LINK_PROTOCOL_VERSION) {
                s_link_online = true;
                send_network_status();
            }
            break;
        case UART_LINK_MSG_SENSOR_DATA:
            process_sensor_data(payload, payload_length);
            break;
        default:
            break;
    }
}

// 收到 network 组件的连接或断开事件时调用，更新网络状态
static void network_event_handler(void *handler_arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)handler_arg;
    (void)event_base;
    (void)event_id;
    (void)event_data;
    send_network_status();
}

// UART 接收任务，负责从 UART 驱动读取数据并解码
static void uart_rx_task(void *argument)
{
    uart_event_t event; // ESP-IDF UART 驱动投递到 s_uart_event_queue 的事件
    uint8_t byte;       // 每次从 UART 驱动读取一个字节，用于逐字节拼接协议帧

    (void)argument;
    for (;;) {

        // 等待 s_uart_event_queue 的 UART 事件，超时 50ms 无事件
        if (xQueueReceive(s_uart_event_queue, &event, pdMS_TO_TICKS(50U)) == pdPASS) {
            
            if (event.type == UART_DATA) {
                
                for (size_t index = 0U; index < event.size; index++) {
                    
                    // 从 UART 驱动读取一个字节，若读取失败跳出循环
                    if (uart_read_bytes(UART_LINK_UART_NUM, &byte, 1U, 0U) != 1) break;

                    s_last_rx_tick = xTaskGetTickCount(); // 更新最后接收时间, 用于超时检测
                    
                    // 若读取到 0 字节，说明帧结束，解码并处理
                    if (byte == 0U) {
                        if (s_encoded_length != 0U) process_encoded_frame(s_encoded_frame, s_encoded_length);
                        s_encoded_length = 0U;
                    } 
                    // 若读取到的字节不是 0 字节，且缓冲区未满，直接拼接
                    else if (s_encoded_length < sizeof(s_encoded_frame)) s_encoded_frame[s_encoded_length++] = byte;
                    // 若缓冲区已满，重置缓冲区
                    else s_encoded_length = 0U;

                }
            } 
            // 若是 FIFO 溢出或缓冲区满事件，重置输入缓冲区
            else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                uart_flush_input(UART_LINK_UART_NUM); // 清空输入缓冲区
                xQueueReset(s_uart_event_queue);      // 重置 UART 事件队列
                s_encoded_length = 0U;                // 丢弃当前正在拼接的半帧
            }
        }

        // 若当前正在拼接的半帧超时，重置缓冲区
        if (s_encoded_length != 0U &&
            xTaskGetTickCount() - s_last_rx_tick >= pdMS_TO_TICKS(UART_LINK_PARTIAL_TIMEOUT_MS)) {
            s_encoded_length = 0U;
        }
    }
}

// UART 发送任务，负责将数据发送到 UART 驱动
static void uart_tx_task(void *argument)
{
    uart_link_tx_frame_t frame; // 从 s_tx_queue 取出的一帧待发送数据

    (void)argument;
    for (;;) {
        if (xQueueReceive(s_tx_queue, &frame, portMAX_DELAY) == pdPASS) {

            int written = uart_write_bytes(UART_LINK_UART_NUM, (const char *)frame.bytes, frame.length);

            // 最多等待 100 ms，确认 UART 硬件移位寄存器中的数据也已经全部从 GPIO21 输出
            if (written == frame.length) (void)uart_wait_tx_done(UART_LINK_UART_NUM, pdMS_TO_TICKS(100U));
        }
    }
}

// UART 状态任务，负责定时发送网络状态和 hello 消息
static void uart_status_task(void *argument)
{
    (void)argument;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(UART_LINK_STATUS_INTERVAL_MS));
        send_network_status();
        if (!s_link_online) send_hello();
    }
}
