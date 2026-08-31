#include "led_diagnostic.h"

#include <stdint.h>

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#define LED_DIAG_TASK_STACK_WORDS          256U
#define LED_DIAG_TASK_PRIORITY             (tskIDLE_PRIORITY + 1U)
#define LED_DIAG_TASK_PERIOD_MS            25U
#define LED_DIAG_HEARTBEAT_PERIOD_MS       1000U
#define LED_DIAG_HEARTBEAT_ON_MS           100U
#define LED_DIAG_EVENT_ON_MS               120U
#define LED_DIAG_RETRY_DISPLAY_MS          4000U
#define LED_DIAG_FLASH_ERROR_DISPLAY_MS    4000U
#define LED_DIAG_SCAN_TOGGLE_MS            500U
#define LED_DIAG_PATTERN_PERIOD_MS         2000U
#define LED_DIAG_PATTERN_ON_MS             120U
#define LED_DIAG_PATTERN_GAP_MS            120U

typedef enum
{
    LED_DIAG_FATAL_NONE = 0,
    LED_DIAG_FATAL_FLASH_INIT,
    LED_DIAG_FATAL_ESP_LINK_INIT
} LedDiagnosticFatal_t;

static volatile bool s_flash_scan_active;
static volatile bool s_flash_scan_led_on;
static volatile bool s_esp_link_online;
static volatile TickType_t s_flash_commit_until;
static volatile TickType_t s_flash_error_until;
static volatile TickType_t s_link_ack_off_until;
static volatile TickType_t s_link_retry_until;
static volatile LedDiagnosticFatal_t s_fatal;
static uint32_t s_scan_last_toggle_ms;

static void LedDiagnostic_Task(void *argument);
static void LedDiagnostic_SetRed(bool on);
static void LedDiagnostic_SetYellow(bool on);
static void LedDiagnostic_SetGreen(bool on);
static bool LedDiagnostic_IsBefore(TickType_t now, TickType_t deadline);
static bool LedDiagnostic_IsPulsePatternActive(TickType_t now, uint8_t pulse_count);
static void LedDiagnostic_BusyWait(void);

void LedDiagnostic_Init(void)
{
    s_flash_scan_active = false;
    s_flash_scan_led_on = false;
    s_esp_link_online = false;
    s_flash_commit_until = 0U;
    s_flash_error_until = 0U;
    s_link_ack_off_until = 0U;
    s_link_retry_until = 0U;
    s_fatal = LED_DIAG_FATAL_NONE;
    s_scan_last_toggle_ms = HAL_GetTick();

    LedDiagnostic_SetRed(false);
    LedDiagnostic_SetYellow(false);
    LedDiagnostic_SetGreen(false);
}

bool LedDiagnostic_StartTask(void)
{
    return xTaskCreate(LedDiagnostic_Task,
                       "LedDiag",
                       LED_DIAG_TASK_STACK_WORDS,
                       NULL,
                       LED_DIAG_TASK_PRIORITY,
                       NULL) == pdPASS;
}

void LedDiagnostic_FlashScanStarted(void)
{
    s_flash_scan_active = true;
    s_flash_scan_led_on = true;
    s_scan_last_toggle_ms = HAL_GetTick();
    LedDiagnostic_SetYellow(true);
}

void LedDiagnostic_FlashScanProgress(void)
{
    uint32_t now;

    if (!s_flash_scan_active) return;

    now = HAL_GetTick();
    if ((uint32_t)(now - s_scan_last_toggle_ms) >= LED_DIAG_SCAN_TOGGLE_MS)
    {
        s_scan_last_toggle_ms = now;
        s_flash_scan_led_on = !s_flash_scan_led_on;
        LedDiagnostic_SetYellow(s_flash_scan_led_on);
    }
}

void LedDiagnostic_FlashScanFinished(void)
{
    s_flash_scan_active = false;
    s_flash_scan_led_on = false;
    LedDiagnostic_SetYellow(false);
}

void LedDiagnostic_FlashWriteCommitted(void)
{
    s_flash_commit_until = xTaskGetTickCount() + pdMS_TO_TICKS(LED_DIAG_EVENT_ON_MS);
}

void LedDiagnostic_FlashWriteFailed(void)
{
    s_flash_error_until = xTaskGetTickCount() + pdMS_TO_TICKS(LED_DIAG_FLASH_ERROR_DISPLAY_MS);
}

void LedDiagnostic_FlashInitFailed(void)
{
    s_fatal = LED_DIAG_FATAL_FLASH_INIT;
}

void LedDiagnostic_EspLinkOnline(void)
{
    s_esp_link_online = true;
    s_link_retry_until = 0U;
}

void LedDiagnostic_EspLinkRetry(void)
{
    s_esp_link_online = false;
    s_link_retry_until = xTaskGetTickCount() + pdMS_TO_TICKS(LED_DIAG_RETRY_DISPLAY_MS);
}

void LedDiagnostic_EspLinkInitFailed(void)
{
    s_fatal = LED_DIAG_FATAL_ESP_LINK_INIT;
}

void LedDiagnostic_LinkAckReceived(void)
{
    s_link_ack_off_until = xTaskGetTickCount() + pdMS_TO_TICKS(LED_DIAG_EVENT_ON_MS);
}

void LedDiagnostic_RunFatalPattern(void)
{
    uint8_t pulse_count;

    if (s_fatal == LED_DIAG_FATAL_NONE)
    {
        LedDiagnostic_SetRed(true);
        LedDiagnostic_SetYellow(false);
        LedDiagnostic_SetGreen(false);
        for (;;) { }
    }

    pulse_count = s_fatal == LED_DIAG_FATAL_ESP_LINK_INIT ? 3U : 2U;

    LedDiagnostic_SetRed(false);
    LedDiagnostic_SetYellow(false);
    LedDiagnostic_SetGreen(false);

    for (;;)
    {
        for (uint8_t pulse = 0U; pulse < pulse_count; pulse++)
        {
            if (s_fatal == LED_DIAG_FATAL_ESP_LINK_INIT) LedDiagnostic_SetGreen(true);
            else LedDiagnostic_SetYellow(true);
            LedDiagnostic_BusyWait();

            LedDiagnostic_SetGreen(false);
            LedDiagnostic_SetYellow(false);
            LedDiagnostic_BusyWait();
        }

        for (uint8_t pause = 0U; pause < 5U; pause++) LedDiagnostic_BusyWait();
    }
}

static void LedDiagnostic_Task(void *argument)
{
    TickType_t now;

    (void)argument;
    for (;;)
    {
        now = xTaskGetTickCount();

        LedDiagnostic_SetRed((now % pdMS_TO_TICKS(LED_DIAG_HEARTBEAT_PERIOD_MS)) <
                             pdMS_TO_TICKS(LED_DIAG_HEARTBEAT_ON_MS));

        if (LedDiagnostic_IsBefore(now, s_flash_error_until))
        {
            LedDiagnostic_SetYellow(LedDiagnostic_IsPulsePatternActive(now, 2U));
        }
        else if (LedDiagnostic_IsBefore(now, s_flash_commit_until))
        {
            LedDiagnostic_SetYellow(true);
        }
        else
        {
            LedDiagnostic_SetYellow(false);
        }

        if (LedDiagnostic_IsBefore(now, s_link_retry_until))
        {
            LedDiagnostic_SetGreen(LedDiagnostic_IsPulsePatternActive(now, 3U));
        }
        else if (s_esp_link_online)
        {
            LedDiagnostic_SetGreen(!LedDiagnostic_IsBefore(now, s_link_ack_off_until));
        }
        else
        {
            LedDiagnostic_SetGreen((now % pdMS_TO_TICKS(LED_DIAG_HEARTBEAT_PERIOD_MS)) <
                                   pdMS_TO_TICKS(LED_DIAG_EVENT_ON_MS));
        }

        vTaskDelay(pdMS_TO_TICKS(LED_DIAG_TASK_PERIOD_MS));
    }
}

static void LedDiagnostic_SetRed(bool on)
{
    HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void LedDiagnostic_SetYellow(bool on)
{
    HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void LedDiagnostic_SetGreen(bool on)
{
    HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static bool LedDiagnostic_IsBefore(TickType_t now, TickType_t deadline)
{
    return (deadline != 0U) && ((TickType_t)(deadline - now) < (TickType_t)0x80000000UL);
}

static bool LedDiagnostic_IsPulsePatternActive(TickType_t now, uint8_t pulse_count)
{
    TickType_t phase = now % pdMS_TO_TICKS(LED_DIAG_PATTERN_PERIOD_MS);
    TickType_t pulse_span = pdMS_TO_TICKS(LED_DIAG_PATTERN_ON_MS + LED_DIAG_PATTERN_GAP_MS);

    for (uint8_t pulse = 0U; pulse < pulse_count; pulse++)
    {
        TickType_t start = pulse * pulse_span;
        if ((phase >= start) && (phase < (start + pdMS_TO_TICKS(LED_DIAG_PATTERN_ON_MS)))) return true;
    }
    return false;
}

static void LedDiagnostic_BusyWait(void)
{
    volatile uint32_t count;

    for (count = 0U; count < 1500000U; count++)
    {
        __NOP();
    }
}
