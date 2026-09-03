#include "diagnostics.h"

#include <stdbool.h>

#include "ESPLink.h"
#include "flash.h"
#include "main.h"
#include "task.h"

#define DIAGNOSTICS_LED_HALF_PERIOD_MS  500U

static volatile bool s_critical_fault_latched;

static void Diagnostics_SetLed(uint16_t pin, bool on)
{
    HAL_GPIO_WritePin(GPIOB, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Diagnostics_Init(void)
{
    Diagnostics_SetLed(LED_GREEN_Pin, false);
    Diagnostics_SetLed(LED_YELLOW_Pin, false);
    Diagnostics_SetLed(LED_RED_Pin, s_critical_fault_latched);
}

void Diagnostics_LatchCriticalFault(void)
{
    s_critical_fault_latched = true;
    Diagnostics_SetLed(LED_RED_Pin, true);
}

void Diagnostics_Task(void *argument)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    bool blink_phase = false;

    (void)argument;
    for (;;)
    {
        // ESPLink 离线 / MQTT 连接断开 / 持久性日志记录存在
        const bool uplink_degraded = !ESPLink_IsOnline()
            || !ESPLink_IsMqttConnected()
            || Flash_OutboxHasPersistentBacklog();

        blink_phase = !blink_phase;
        Diagnostics_SetLed(LED_GREEN_Pin, blink_phase);
        Diagnostics_SetLed(LED_YELLOW_Pin, uplink_degraded && blink_phase);

        if (Flash_HasCriticalFault()) Diagnostics_LatchCriticalFault();
        Diagnostics_SetLed(LED_RED_Pin, s_critical_fault_latched);

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DIAGNOSTICS_LED_HALF_PERIOD_MS));
    }
}
