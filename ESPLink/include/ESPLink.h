#ifndef IOTGATEWAY_ESP_LINK_H
#define IOTGATEWAY_ESP_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "flash.h"
#include "stm32f4xx_hal.h"

#define ESP_LINK_PROTOCOL_VERSION       0x01U
#define ESP_LINK_MAX_PAYLOAD             128U

typedef enum
{
    ESP_LINK_MSG_HELLO = 0x01U,
    ESP_LINK_MSG_HELLO_ACK = 0x02U,
    ESP_LINK_MSG_SENSOR_DATA = 0x10U,
    ESP_LINK_MSG_LINK_ACK = 0x11U,
    ESP_LINK_MSG_CLOUD_ACK = 0x12U,
    ESP_LINK_MSG_NETWORK_STATUS = 0x13U,
    ESP_LINK_MSG_LOG_EVENT = 0x14U,
    ESP_LINK_MSG_COMMAND = 0x20U,
    ESP_LINK_MSG_COMMAND_RESULT = 0x21U
} ESPLinkMessageType_t;

bool ESPLink_Init(uint32_t boot_id);
uint32_t ESPLink_GetBootId(void);
BaseType_t ESPLink_QueueSensor(const FlashOutboxRecord_t *record, TickType_t wait_ticks);
bool ESPLink_IsOnline(void);
bool ESPLink_IsMqttConnected(void);
void ESPLink_Task(void *argument);

// 中断处理函数
void ESPLink_OnUartRxEventFromISR(UART_HandleTypeDef *huart, uint16_t size);
void ESPLink_OnUartErrorFromISR(UART_HandleTypeDef *huart);

#endif /* IOTGATEWAY_ESP_LINK_H */
