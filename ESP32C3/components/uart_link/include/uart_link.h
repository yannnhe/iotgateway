#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** A SENSOR_DATA record accepted from the STM32 Flash Outbox. */
typedef struct {
    uint32_t boot_id;
    uint32_t record_id;
    uint32_t uptime_ms;
    int16_t temperature_x10;
    uint16_t humidity_x10;
    uint32_t illuminance_x1000;
    uint8_t valid_mask;
} uart_link_sensor_data_t;

typedef enum {
    UART_LINK_LOG_MQTT_CONNECTED = 11,
    UART_LINK_LOG_MQTT_DISCONNECTED,
    UART_LINK_LOG_MQTT_RECONNECTING,
    UART_LINK_LOG_MQTT_PUBLISH_FAILED,
    UART_LINK_LOG_MQTT_PUBACK
} uart_link_log_event_t;

/** Initialize UART1 on GPIO20/GPIO21 and start the protocol tasks. */
esp_err_t uart_link_init(void);

/**
 * Receive one SENSOR_DATA record which has already been LINK_ACKed to STM32.
 * timeout_ms may be UINT32_MAX to wait indefinitely.
 */
esp_err_t uart_link_receive_uplink(uart_link_sensor_data_t *sensor, uint32_t timeout_ms);

/**
 * Record a broker-confirmed publication and send the matching CLOUD_ACK.
 * A duplicate SENSOR_DATA received later will repeat this CLOUD_ACK if needed.
 */
esp_err_t uart_link_acknowledge_cloud(uint32_t boot_id, uint32_t record_id);

/** Update the MQTT state carried in ESPLink NETWORK_STATUS. */
void uart_link_set_mqtt_connected(bool connected);

/** Send a low-rate MQTT lifecycle event to STM32 for persistent UI logging. */
esp_err_t uart_link_report_log(uart_link_log_event_t event, uint32_t argument);

#ifdef __cplusplus
}
#endif
