#ifndef IOTGATEWAY_WATCHDOG_SUPERVISOR_H
#define IOTGATEWAY_WATCHDOG_SUPERVISOR_H

#include <stdint.h>

typedef enum
{
    WATCHDOG_TASK_MODBUS = 0,
    WATCHDOG_TASK_FLASH,
    WATCHDOG_TASK_ESP_LINK,
    WATCHDOG_TASK_COUNT
} WatchdogTaskId_t;

/*
 * Report that a critical task has completed a bounded unit of work. This is
 * independent of sensor, Flash, MQTT, and ESPLink success: the supervisor
 * detects a task that stops progressing, not an external failure.
 */
void Watchdog_ReportProgress(WatchdogTaskId_t task_id);

/* High-priority task that is the only runtime IWDG refresher. */
void Watchdog_SupervisorTask(void *argument);

#endif /* IOTGATEWAY_WATCHDOG_SUPERVISOR_H */
