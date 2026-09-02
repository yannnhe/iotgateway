#ifndef IOTGATEWAY_MODBUS_H
#define IOTGATEWAY_MODBUS_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"

#define SENSOR_VALID_TEMP_HUMI  (1U << 0)
#define SENSOR_VALID_LIGHT      (1U << 1)

typedef struct
{
    float temperature;
    float humidity;
    float illuminance;

    uint32_t sample_tick;
    uint32_t sequence;
    uint8_t valid_mask;
} SensorData_t;

/* Length is one: it always contains the newest completed polling round. */
extern QueueHandle_t sensor_data_queue;

void Modbus_Init(void);
void Modbus(void *argument);
bool Modbus_GetLatestData(SensorData_t *data);

#endif /* IOTGATEWAY_MODBUS_H */
