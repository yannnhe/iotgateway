#ifndef IOTGATEWAY_LED_DIAGNOSTIC_H
#define IOTGATEWAY_LED_DIAGNOSTIC_H

#include <stdbool.h>

/* Temporary board-level indicators used only during ESPLink/Flash bring-up. */
void LedDiagnostic_Init(void);
bool LedDiagnostic_StartTask(void);

void LedDiagnostic_FlashScanStarted(void);
void LedDiagnostic_FlashScanProgress(void);
void LedDiagnostic_FlashScanFinished(void);
void LedDiagnostic_FlashWriteCommitted(void);
void LedDiagnostic_FlashWriteFailed(void);
void LedDiagnostic_FlashInitFailed(void);

void LedDiagnostic_EspLinkOnline(void);
void LedDiagnostic_EspLinkRetry(void);
void LedDiagnostic_EspLinkInitFailed(void);
void LedDiagnostic_LinkAckReceived(void);

/* Call only after the system has entered Error_Handler(); this function never returns. */
void LedDiagnostic_RunFatalPattern(void);

#endif /* IOTGATEWAY_LED_DIAGNOSTIC_H */
