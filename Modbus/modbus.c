#include "modbus.h"

#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#include "main.h"
#include "flash.h"
#include "ESPLink.h"
#include "task.h"
#include "usart.h"

#define MODBUS_FUNCTION_READ_HOLDING_REGISTERS   0x03U
#define MODBUS_RESPONSE_TIMEOUT_MS               100U
#define MODBUS_LED_PULSE_MS                      30U       // 关键点：该时间不能太长！！！
#define MODBUS_POLL_INTERVAL_MS                  3000U
#define MODBUS_MAX_REGISTERS                     8U
#define MODBUS_RX_BUFFER_SIZE                    32U

#define MODBUS_DEBUG_MESSAGE_SIZE                256U
#define MODBUS_DEBUG_UART_TIMEOUT_MS             100U

typedef enum
{
    MODBUS_STATUS_OK = 0,
    MODBUS_STATUS_TIMEOUT,          // 100 ms 内未收到完整响应
    MODBUS_STATUS_UART_ERROR,       // UART 发送、启动 DMA 或 UART 硬件错误
    MODBUS_STATUS_PROTOCOL_ERROR,   // 地址、功能码、长度或字节数不符合预期
    MODBUS_STATUS_CRC_ERROR,        // CRC 校验失败
    MODBUS_STATUS_EXCEPTION         // 从机返回 Modbus 异常帧，例如 0x83
} ModbusStatus_t;

typedef struct
{
    uint8_t address;
    uint16_t register_start;
    uint16_t register_count;
    uint16_t consecutive_errors;
} ModbusDevice_t;

QueueHandle_t sensor_data_queue = NULL;

static ModbusDevice_t s_devices[] = {
  {0x01U, 0x0001U, 2U, 0U},
  {0x02U, 0x0002U, 2U, 0U}
};

static uint8_t s_rx_buffer[MODBUS_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_length;
static volatile bool s_uart_error;
static volatile uint32_t s_uart_error_code;
static TaskHandle_t s_sensor_task_handle;
static uint32_t s_sequence;
static SensorData_t s_latest_data;

// 辅助函数声明
static uint16_t Modbus_Crc16(const uint8_t *data, uint16_t length);
static ModbusStatus_t Modbus_ReadHoldingRegisters(const ModbusDevice_t *device, uint16_t *registers);
static ModbusStatus_t Modbus_ValidateResponse(const ModbusDevice_t *device, uint16_t *registers);
static void Modbus_SetTransmitMode(void);
static void Modbus_SetReceiveMode(void);
static void Modbus_PulseLed(uint16_t pin);
static void Modbus_IndicateDeviceResult(uint16_t success_led_pin, bool success);
#if MODBUS_DIAGNOSTIC_UART_ENABLED
static const char *Modbus_StatusText(ModbusStatus_t status);
static void Modbus_DebugReport(const ModbusDevice_t *device, ModbusStatus_t status);
#endif

void Modbus_Init(void)
{
    sensor_data_queue = xQueueCreate(1U, sizeof(SensorData_t));
    if (sensor_data_queue == NULL) Error_Handler();

    memset(&s_latest_data, 0, sizeof(s_latest_data));
    Modbus_SetReceiveMode();

    HAL_GPIO_WritePin(LED_Data_GPIO_Port, LED_Data_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_Network_GPIO_Port, LED_Network_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_MQTT_GPIO_Port, LED_MQTT_Pin, GPIO_PIN_SET);
}

void Modbus(void *argument)
{
    ModbusStatus_t device1_status;
    ModbusStatus_t device2_status;
    uint16_t registers[MODBUS_MAX_REGISTERS];

    (void)argument;
    s_sensor_task_handle = xTaskGetCurrentTaskHandle();

    for (;;)
    {
        s_latest_data.valid_mask = 0U;
        s_latest_data.temperature = 0.0f;
        s_latest_data.humidity = 0.0f;
        s_latest_data.illuminance = 0.0f;
        s_latest_data.sample_tick = HAL_GetTick();
        s_latest_data.sequence = ++s_sequence;

        memset(registers, 0, sizeof(registers));
        device1_status = Modbus_ReadHoldingRegisters(&s_devices[0], registers);
        if (device1_status == MODBUS_STATUS_OK)
        {
            s_devices[0].consecutive_errors = 0U;
            s_latest_data.temperature = (float)registers[0] / 10.0f;
            s_latest_data.humidity = (float)registers[1] / 10.0f;
            s_latest_data.valid_mask |= SENSOR_VALID_TEMP_HUMI;
        }
        else s_devices[0].consecutive_errors++;

        #if MODBUS_DIAGNOSTIC_UART_ENABLED
            Modbus_DebugReport(&s_devices[0], device1_status);
        #endif
        Modbus_IndicateDeviceResult(LED_Data_Pin, device1_status == MODBUS_STATUS_OK);

        memset(registers, 0, sizeof(registers));
        device2_status = Modbus_ReadHoldingRegisters(&s_devices[1], registers);
        if (device2_status == MODBUS_STATUS_OK)
        {
            s_devices[1].consecutive_errors = 0U;
            s_latest_data.illuminance = (float)(((uint32_t)registers[0] << 16) | registers[1]) / 1000.0f;
            s_latest_data.valid_mask |= SENSOR_VALID_LIGHT;
        }
        else s_devices[1].consecutive_errors++;

        #if MODBUS_DIAGNOSTIC_UART_ENABLED
            Modbus_DebugReport(&s_devices[1], device2_status);
        #endif
        Modbus_IndicateDeviceResult(LED_Network_Pin, device2_status == MODBUS_STATUS_OK);

        (void)xQueueOverwrite(sensor_data_queue, &s_latest_data);

        {
            FlashSensorSample_t outbox_sample;

            outbox_sample.temperature_x10 = (int16_t)(s_latest_data.temperature * 10.0f);
            outbox_sample.humidity_x10 = (uint16_t)(s_latest_data.humidity * 10.0f);
            outbox_sample.illuminance_x1000 = (uint32_t)(s_latest_data.illuminance * 1000.0f);
            outbox_sample.uptime_ms = s_latest_data.sample_tick;
            outbox_sample.valid_mask = s_latest_data.valid_mask;
            (void)Flash_OutboxSubmit(&outbox_sample, pdMS_TO_TICKS(20U));
        }

        vTaskDelay(pdMS_TO_TICKS(MODBUS_POLL_INTERVAL_MS));
    }
}

// 当 USART2 RX DMA 因 “接收线空闲 IDLE” 触发时调用
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  BaseType_t higher_priority_task_woken = pdFALSE;

  if ((huart == &huart2) && (s_sensor_task_handle != NULL))
  {
      s_rx_length = size;
      vTaskNotifyGiveFromISR(s_sensor_task_handle, &higher_priority_task_woken);
      portYIELD_FROM_ISR(higher_priority_task_woken);
  }
  else if (huart == &huart1) ESPLink_OnUartRxEventFromISR(huart, size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  BaseType_t higher_priority_task_woken = pdFALSE;

  if ((huart == &huart2) && (s_sensor_task_handle != NULL))
  {
      s_uart_error = true;
      s_uart_error_code = huart->ErrorCode;
      vTaskNotifyGiveFromISR(s_sensor_task_handle, &higher_priority_task_woken);
      portYIELD_FROM_ISR(higher_priority_task_woken);
  }
  else if (huart == &huart1) ESPLink_OnUartErrorFromISR(huart);
}

// CRC16 校验
static uint16_t Modbus_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t bit;

    while (length-- > 0U)
    {
        crc ^= *data++;
        for (bit = 0U; bit < 8U; bit++) {
          crc = (crc & 0x0001U) != 0U ? (crc >> 1U) ^ 0xA001U : crc >> 1U;
        }
    }

    return crc;
}

static ModbusStatus_t Modbus_ReadHoldingRegisters(const ModbusDevice_t *device, uint16_t *registers)
{
    uint8_t request[8];
    uint16_t crc;

    if ((device == NULL) || (registers == NULL) || (device->register_count == 0U)
        || (device->register_count > MODBUS_MAX_REGISTERS))
    {
        return MODBUS_STATUS_PROTOCOL_ERROR;
    }

    request[0] = device->address;
    request[1] = MODBUS_FUNCTION_READ_HOLDING_REGISTERS;
    request[2] = (uint8_t)(device->register_start >> 8U);
    request[3] = (uint8_t)device->register_start;
    request[4] = (uint8_t)(device->register_count >> 8U);
    request[5] = (uint8_t)device->register_count;
    crc = Modbus_Crc16(request, 6U);
    request[6] = (uint8_t)crc;
    request[7] = (uint8_t)(crc >> 8U);

    (void)HAL_UART_AbortReceive(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    (void)ulTaskNotifyTake(pdTRUE, 0U);
    s_rx_length = 0U;
    s_uart_error = false;
    s_uart_error_code = HAL_UART_ERROR_NONE;

    Modbus_SetTransmitMode();
    if (HAL_UART_Transmit(&huart2, request, sizeof(request),
        MODBUS_RESPONSE_TIMEOUT_MS) != HAL_OK)
    {
        Modbus_SetReceiveMode();
        return MODBUS_STATUS_UART_ERROR;
    }

    Modbus_SetReceiveMode();
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_rx_buffer,
        sizeof(s_rx_buffer)) != HAL_OK)
    {
        return MODBUS_STATUS_UART_ERROR;
    }

    // 关闭 DMA 半传输中断，避免接收到 16 字节时产生无意义回调
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);

    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MODBUS_RESPONSE_TIMEOUT_MS)) == 0U)
    {
        (void)HAL_UART_AbortReceive(&huart2);
        return MODBUS_STATUS_TIMEOUT;
    }

    if (s_uart_error) return MODBUS_STATUS_UART_ERROR;
    return Modbus_ValidateResponse(device, registers);
}

static ModbusStatus_t Modbus_ValidateResponse(const ModbusDevice_t *device, uint16_t *registers)
{
    uint16_t expected_data_length;
    uint16_t expected_frame_length;
    uint16_t received_crc;
    uint16_t calculated_crc;
    uint16_t index;

    if ((s_rx_length < 5U) || (s_rx_length > sizeof(s_rx_buffer)) || (s_rx_buffer[0] != device->address))
    {
        return MODBUS_STATUS_PROTOCOL_ERROR;
    }

    received_crc = (uint16_t)s_rx_buffer[s_rx_length - 2U] | ((uint16_t)s_rx_buffer[s_rx_length - 1U] << 8U);
    calculated_crc = Modbus_Crc16(s_rx_buffer, s_rx_length - 2U);
    if (received_crc != calculated_crc)
    {
        return MODBUS_STATUS_CRC_ERROR;
    }

    if (s_rx_buffer[1] == (MODBUS_FUNCTION_READ_HOLDING_REGISTERS | 0x80U))
    {
        return MODBUS_STATUS_EXCEPTION;
    }

    expected_data_length = device->register_count * 2U;
    expected_frame_length = expected_data_length + 5U;
    if ((s_rx_buffer[1] != MODBUS_FUNCTION_READ_HOLDING_REGISTERS) ||
        (s_rx_buffer[2] != expected_data_length) || (s_rx_length != expected_frame_length))
    {
        return MODBUS_STATUS_PROTOCOL_ERROR;
    }

    for (index = 0U; index < device->register_count; index++)
    {
        registers[index] = ((uint16_t)s_rx_buffer[3U + (index * 2U)] << 8U) |
                           s_rx_buffer[4U + (index * 2U)];
    }

    return MODBUS_STATUS_OK;
}

static void Modbus_SetTransmitMode(void)
{
    HAL_GPIO_WritePin(RS485_RSE_GPIO_Port, RS485_RSE_Pin, GPIO_PIN_SET);
}

static void Modbus_SetReceiveMode(void)
{
    HAL_GPIO_WritePin(RS485_RSE_GPIO_Port, RS485_RSE_Pin, GPIO_PIN_RESET);
}

static void Modbus_PulseLed(uint16_t pin)
{
    HAL_GPIO_WritePin(GPIOB, pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(MODBUS_LED_PULSE_MS));
    HAL_GPIO_WritePin(GPIOB, pin, GPIO_PIN_SET);
}

static void Modbus_IndicateDeviceResult(uint16_t success_led_pin, bool success)
{
    Modbus_PulseLed(success ? success_led_pin : LED_MQTT_Pin);
}

#if MODBUS_DIAGNOSTIC_UART_ENABLED
static const char *Modbus_StatusText(ModbusStatus_t status)
{
    switch (status)
    {
        case MODBUS_STATUS_TIMEOUT:
            return "TIMEOUT";
        case MODBUS_STATUS_UART_ERROR:
            return "UART_ERROR";
        case MODBUS_STATUS_PROTOCOL_ERROR:
            return "PROTOCOL_ERROR";
        case MODBUS_STATUS_CRC_ERROR:
            return "CRC_ERROR";
        case MODBUS_STATUS_EXCEPTION:
            return "EXCEPTION";
        case MODBUS_STATUS_OK:
        default:
            return "OK";
    }
}

static void Modbus_DebugReport(const ModbusDevice_t *device, ModbusStatus_t status)
{
    char message[MODBUS_DEBUG_MESSAGE_SIZE];
    int written;
    uint16_t index;
    uint16_t offset;

    if (device == NULL)
    {
        return;
    }

    written = snprintf(message, sizeof(message),
                       "\r\n[MODBUS] dev=0x%02X status=%s rx_len=%u uart_err=0x%08lX",
                       device->address, Modbus_StatusText(status), s_rx_length,
                       (unsigned long)s_uart_error_code);
    if (written < 0)
    {
        return;
    }

    offset = (uint16_t)written;
    if ((status == MODBUS_STATUS_EXCEPTION) && (s_rx_length >= 3U) &&
        (offset < (sizeof(message) - 1U)))
    {
        written = snprintf(&message[offset], sizeof(message) - offset,
                           " exception=0x%02X", s_rx_buffer[2]);
        if (written > 0)
        {
            offset += (uint16_t)written;
        }
    }

    if ((s_rx_length > 0U) && (offset < (sizeof(message) - 1U)))
    {
        written = snprintf(&message[offset], sizeof(message) - offset, " frame=");
        if (written > 0)
        {
            offset += (uint16_t)written;
        }

        for (index = 0U; (index < s_rx_length) && (offset < (sizeof(message) - 4U)); index++)
        {
            written = snprintf(&message[offset], sizeof(message) - offset,
                               "%02X ", s_rx_buffer[index]);
            if (written <= 0)
            {
                break;
            }
            offset += (uint16_t)written;
        }
    }

    if (offset > (sizeof(message) - 3U))
    {
        offset = sizeof(message) - 3U;
    }
    message[offset++] = '\r';
    message[offset++] = '\n';
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)message, offset,
                            MODBUS_DEBUG_UART_TIMEOUT_MS);
}
#endif