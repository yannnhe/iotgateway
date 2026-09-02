#include "mqtt_uplink.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "network.h"
#include "sdkconfig.h"
#include "uart_link.h"

#define MQTT_UPLINK_QOS                 1
#define MQTT_UPLINK_RETRY_DELAY_MS      250U    // 重试延迟时间，单位毫秒
#define MQTT_UPLINK_MAX_IN_FLIGHT       16U     // 最大并发消息数
#define MQTT_UPLINK_JSON_BUFFER_SIZE    256U    // 单条 JSON 缓冲区大小

typedef struct {
    bool in_use;
    int message_id; // esp_mqtt_client_enqueue() 成功后返回的 MQTT 消息 ID
    uart_link_sensor_data_t sensor;
} mqtt_uplink_pending_t; // 用于建立“MQTT PUBACK 与 STM32 Flash 记录”的对应关系
// 收到 MQTT_EVENT_PUBLISHED 时，事件中也带有 msg_id。代码以此找到原始 STM32 记录，进而发送完全匹配的 CLOUD_ACK

static const char *TAG = "mqtt_uplink";
static esp_mqtt_client_handle_t s_client;                           // MQTT 客户端句柄
static esp_event_handler_instance_t s_network_event_instance;       // 注册到 NETWORK_EVENT 的事件监听实例
static mqtt_uplink_pending_t s_pending[MQTT_UPLINK_MAX_IN_FLIGHT];  // 正在等待 Broker PUBACK 的记录表
static portMUX_TYPE s_pending_lock = portMUX_INITIALIZER_UNLOCKED;  // 用于保护 s_pending 数组的互斥锁
static bool s_initialized;                                          // 是否初始化完成
static bool s_started;                                              // 是否启动完成
static volatile bool s_connected;                                   // 是否已连接到 MQTT 服务器

static void mqtt_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id, void *event_data);
static void network_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id, void *event_data);
static void mqtt_uplink_task(void *argument);

// 从 s_pending 中寻找一个空槽位并返回其索引，并保存待发布的 sensor 记录
static int reserve_pending(const uart_link_sensor_data_t *sensor)
{
    int slot = -1;

    // 使用临界锁，避免 MQTT 回调恰好在释放槽位时发生冲突
    portENTER_CRITICAL(&s_pending_lock);
    for (size_t index = 0U; index < MQTT_UPLINK_MAX_IN_FLIGHT; ++index) {
        if (!s_pending[index].in_use) {
            s_pending[index].in_use = true;
            s_pending[index].message_id = -1;
            s_pending[index].sensor = *sensor;
            slot = (int)index;
            break;
        }
    }
    portEXIT_CRITICAL(&s_pending_lock);
    return slot;
}

// 发布请求失败时释放之前预留的槽位
static void release_pending(int slot)
{
    if (slot < 0 || slot >= (int)MQTT_UPLINK_MAX_IN_FLIGHT) return;

    portENTER_CRITICAL(&s_pending_lock);
    s_pending[slot].in_use = false;
    portEXIT_CRITICAL(&s_pending_lock);
}

// ESP-MQTT 成功接收发布请求后，会返回 message_id，该函数把该 ID 写回预留槽位
static void set_pending_message_id(int slot, int message_id)
{
    portENTER_CRITICAL(&s_pending_lock);
    s_pending[slot].message_id = message_id;
    portEXIT_CRITICAL(&s_pending_lock);
}

/* 
 *  收到 MQTT_EVENT_PUBLISHED 后调用：
 *  1. 按 message_id 在 s_pending 中查找记录；
 *  2. 复制出对应的 sensor；
 *  3. 清空该槽位；
 *  4. 返回是否找到了匹配项。
*/
static bool take_published_sensor(int message_id, uart_link_sensor_data_t *sensor)
{
    bool found = false;

    portENTER_CRITICAL(&s_pending_lock);
    for (size_t index = 0U; index < MQTT_UPLINK_MAX_IN_FLIGHT; ++index) {
        if (s_pending[index].in_use && s_pending[index].message_id == message_id) {
            *sensor = s_pending[index].sensor;
            s_pending[index].in_use = false;
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_pending_lock);
    return found;
}

// 将 ESPLink 二进制传感器记录转换为 JSON
static bool format_sensor_json(const uart_link_sensor_data_t *sensor, char *json, size_t json_size)
{
    int length = snprintf(
        json,
        json_size,
        "{\"boot_id\":%" PRIu32 ",\"record_id\":%" PRIu32
        ",\"uptime_ms\":%" PRIu32 ",\"temperature\":%.1f"
        ",\"humidity\":%.1f,\"illuminance\":%.3f,\"valid_mask\":%u}",
        sensor->boot_id,
        sensor->record_id,
        sensor->uptime_ms,
        (double)sensor->temperature_x10 / 10.0,
        (double)sensor->humidity_x10 / 10.0,
        (double)sensor->illuminance_x1000 / 1000.0,
        sensor->valid_mask);
    return length > 0 && (size_t)length < json_size;
}

// ESP-MQTT 的统一事件回调
static void mqtt_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;

    (void)handler_args;
    (void)event_base;

    switch ((esp_mqtt_event_id_t)event_id) {

    case MQTT_EVENT_CONNECTED:
        s_connected = true;
        uart_link_set_mqtt_connected(true);
        (void)uart_link_report_log(UART_LINK_LOG_MQTT_CONNECTED, 0U);
        ESP_LOGI(TAG, "Connected to MQTT broker");
        break;

    case MQTT_EVENT_DISCONNECTED:
        s_connected = false;
        uart_link_set_mqtt_connected(false);
        (void)uart_link_report_log(UART_LINK_LOG_MQTT_DISCONNECTED, 0U);
        (void)uart_link_report_log(UART_LINK_LOG_MQTT_RECONNECTING, 0U);
        ESP_LOGW(TAG, "Disconnected from MQTT broker; automatic reconnect remains enabled");
        break;

    case MQTT_EVENT_PUBLISHED: {
        uart_link_sensor_data_t sensor;

        if (take_published_sensor(event->msg_id, &sensor)) {
            esp_err_t err = uart_link_acknowledge_cloud(sensor.boot_id, sensor.record_id); // 发送 CLOUD_ACK
            if (err == ESP_OK) {
                (void)uart_link_report_log(UART_LINK_LOG_MQTT_PUBACK, sensor.record_id);
                ESP_LOGI(TAG, "Broker PUBACK: boot_id=%" PRIu32 ", record_id=%" PRIu32, sensor.boot_id, sensor.record_id);
            }
            else ESP_LOGW(TAG, "PUBACK cannot be relayed to STM32: %s", esp_err_to_name(err));
        }
        break;
    }

    case MQTT_EVENT_ERROR:
        (void)uart_link_report_log(UART_LINK_LOG_MQTT_PUBLISH_FAILED, 0U);
        ESP_LOGW(TAG, "MQTT transport error");
        break;

    default:
        break;
    }
}

static void network_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)event_base;
    (void)event_data;

    // 只有在 NETWORK_EVENT_CONNECTED 到来时才启动 MQTT 客户端
    if (event_id != NETWORK_EVENT_CONNECTED || s_started || s_client == NULL) return;

    esp_err_t err = esp_mqtt_client_start(s_client);
    if (err == ESP_OK) {
        s_started = true;
        ESP_LOGI(TAG, "Network ready; MQTT client started");
    } else ESP_LOGE(TAG, "Failed to start MQTT client: %s", esp_err_to_name(err));

}

static void mqtt_uplink_task(void *argument)
{
    uart_link_sensor_data_t sensor;
    char json[MQTT_UPLINK_JSON_BUFFER_SIZE];

    (void)argument;
    for (;;) {

        // 从 UART 上行队列取一条 STM32 记录
        if (uart_link_receive_uplink(&sensor, UINT32_MAX) != ESP_OK) continue;

        // 若 MQTT 未连接，保留记录在任务局部变量中等待连接恢复
        while (!s_connected) vTaskDelay(pdMS_TO_TICKS(MQTT_UPLINK_RETRY_DELAY_MS));
        
        if (!format_sensor_json(&sensor, json, sizeof(json))) {
            ESP_LOGE(TAG, "Sensor JSON is too long; record remains in STM32 Flash Outbox");
            continue;
        }

        for (;;) {
            int slot = reserve_pending(&sensor); // 预留 PUBACK 映射槽
            if (slot < 0) {
                vTaskDelay(pdMS_TO_TICKS(MQTT_UPLINK_RETRY_DELAY_MS));
                continue;
            }

            /*
             * enqueue() 先将 QoS 1 报文放入 ESP-MQTT outbox，再由 MQTT 任务发送。
             * 这使我们可以在 PUBACK 到达前绑定 msg_id 与 STM32 记录，避免同步发送的竞态。
             */
            int message_id = esp_mqtt_client_enqueue(s_client, CONFIG_MQTT_UPLINK_TOPIC, json, 0, MQTT_UPLINK_QOS, 0, true);
            if (message_id >= 0) {
                set_pending_message_id(slot, message_id); // 保存返回的 message_id
                break;
            }

            release_pending(slot); // 释放 PUBACK 映射槽

            // 不立即发 CLOUD_ACK；只等待 MQTT 回调中的 PUBACK
            while (!s_connected) vTaskDelay(pdMS_TO_TICKS(MQTT_UPLINK_RETRY_DELAY_MS));
            vTaskDelay(pdMS_TO_TICKS(MQTT_UPLINK_RETRY_DELAY_MS));
        }
    }
}

esp_err_t mqtt_uplink_init(void)
{
    if (s_initialized) return ESP_OK;
    if (CONFIG_MQTT_UPLINK_BROKER_URI[0] == '\0' ||
        CONFIG_MQTT_UPLINK_BEMFA_UID[0] == '\0' ||
        CONFIG_MQTT_UPLINK_TOPIC[0] == '\0') {
        ESP_LOGE(TAG, "MQTT configuration is incomplete; set it in MQTT Uplink Configuration");
        return ESP_ERR_INVALID_ARG;
    }

    const esp_mqtt_client_config_t config = {
        .broker.address.uri = CONFIG_MQTT_UPLINK_BROKER_URI,
        .credentials.client_id = CONFIG_MQTT_UPLINK_BEMFA_UID,
        .session = {
            .protocol_ver = MQTT_PROTOCOL_V_3_1_1,
            .keepalive = CONFIG_MQTT_UPLINK_KEEPALIVE_SECONDS,
            .disable_clean_session = false,
        },
        .network.disable_auto_reconnect = false,
    };

    s_client = esp_mqtt_client_init(&config);
    if (s_client == NULL) return ESP_ERR_NO_MEM;

    esp_err_t err = esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    if (err != ESP_OK) goto fail_client;

    err = esp_event_handler_instance_register(
        NETWORK_EVENT, ESP_EVENT_ANY_ID, network_event_handler, NULL, &s_network_event_instance);
    if (err != ESP_OK) goto fail_client;

    if (xTaskCreate(mqtt_uplink_task, "mqtt_uplink", 4096, NULL, 9, NULL) != pdPASS) {
        err = ESP_ERR_NO_MEM;
        goto fail_network_handler;
    }

    s_initialized = true;

    // 如果 Wi‑Fi 已经有 IP，则立即启动 MQTT；否则等待网络事件
    if (network_is_connected()) network_event_handler(NULL, NETWORK_EVENT, NETWORK_EVENT_CONNECTED, NULL);
    return ESP_OK;

fail_network_handler:
    esp_event_handler_instance_unregister(NETWORK_EVENT, ESP_EVENT_ANY_ID, s_network_event_instance);
    s_network_event_instance = NULL;
fail_client:
    esp_mqtt_client_destroy(s_client);
    s_client = NULL;
    return err;
}

bool mqtt_uplink_is_connected(void)
{
    return s_connected;
}
