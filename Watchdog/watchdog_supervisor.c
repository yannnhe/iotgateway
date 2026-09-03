#include "watchdog_supervisor.h"

#include <stdbool.h>

#include "FreeRTOS.h"
#include "diagnostics.h"
#include "iwdg.h"
#include "task.h"

#define WATCHDOG_SUPERVISOR_PERIOD_MS       1000U   // 看门狗监督任务周期
#define WATCHDOG_PROGRESS_TIMEOUT_MS        15000U  // 看门狗任务进度超时时间，单位毫秒

static volatile TickType_t s_last_progress_tick[WATCHDOG_TASK_COUNT]; // 最后一次任务进度报告时间戳
static volatile uint32_t s_reported_tasks;  // 已报告任务进度的位掩码
static bool s_fault_latched; // 故障锁存位：一旦置位，本次启动周期内永不再喂狗

void Watchdog_ReportProgress(WatchdogTaskId_t task_id)
{
    if ((uint32_t)task_id >= (uint32_t)WATCHDOG_TASK_COUNT) return;

    // 记录任务进度报告时间戳和已报告任务掩码
    taskENTER_CRITICAL();
    s_last_progress_tick[task_id] = xTaskGetTickCount();
    s_reported_tasks |= (1UL << (uint32_t)task_id);
    taskEXIT_CRITICAL();
}

void Watchdog_SupervisorTask(void *argument)
{
    const uint32_t all_tasks_reported = (1UL << (uint32_t)WATCHDOG_TASK_COUNT) - 1UL; // 所有任务都报告进度的掩掩码：0x07
    TickType_t last_wake_time = xTaskGetTickCount(); // 任务周期开始时间戳：使任务按固定 1 秒周期运行
    const TickType_t start_tick = last_wake_time; // 记录监督任务启动时间
    TickType_t now; // 当前 tick

    // 全局变量复制出的本地快照：避免在临界区修改全局变量导致的不一致问题
    TickType_t last_progress_tick[WATCHDOG_TASK_COUNT];
    uint32_t reported_tasks;

    uint32_t task_index; // 遍历三个心跳槽位的循环下标
    bool all_healthy; // 本轮检查结果，只有三项任务均已首次上报且都未超时才为真

    (void)argument;
    for (;;)
    {
        now = xTaskGetTickCount();

        // 取得一致的心跳快照
        taskENTER_CRITICAL();
        reported_tasks = s_reported_tasks;
        for (task_index = 0U; task_index < (uint32_t)WATCHDOG_TASK_COUNT; task_index++)
        {
            last_progress_tick[task_index] = s_last_progress_tick[task_index];
        }
        taskEXIT_CRITICAL();

        all_healthy = false;

        // 检查是否所有任务都曾启动过，若还未全部报告，all_healthy 保持为 false，监督任务不刷新 IWDG
        if (reported_tasks == all_tasks_reported)
        {
            all_healthy = true;
            for (task_index = 0U; task_index < (uint32_t)WATCHDOG_TASK_COUNT; task_index++)
            {
                // 逐项检查任务进度是否超时，若超时，all_healthy 保持为 false，监督任务不刷新 IWDG
                if ((now - last_progress_tick[task_index]) > pdMS_TO_TICKS(WATCHDOG_PROGRESS_TIMEOUT_MS))
                {
                    all_healthy = false;
                    break;
                }
            }
        }

        // 如果所有任务都健康，且 IWDG 未被刷新，刷新 IWDG
        if (all_healthy && !s_fault_latched)
        {
            if (HAL_IWDG_Refresh(&hiwdg) != HAL_OK) // 刷新函数返回错误，立即置 s_fault_latched 并锁定红灯
            {
                s_fault_latched = true;
                Diagnostics_LatchCriticalFault();
            }
        }

        /*
         * 不健康时，满足以下任一情况会触发故障锁存：
         * - 三项任务已启动过，但至少一项超过 15 秒没有进展；
         * - 启动 15 秒后仍有任务从未上报；
         * - IWDG 刷新调用失败。
         */

        else if (!s_fault_latched
                 && (((reported_tasks == all_tasks_reported)
                      || ((now - start_tick) > pdMS_TO_TICKS(WATCHDOG_PROGRESS_TIMEOUT_MS)))))
        {
            /* Do not refresh: the IWDG resets the system after its timeout. */
            s_fault_latched = true;
            Diagnostics_LatchCriticalFault();
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(WATCHDOG_SUPERVISOR_PERIOD_MS));
    }
}
