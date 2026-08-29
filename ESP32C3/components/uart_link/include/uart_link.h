#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize UART1 on GPIO20/GPIO21 and start the protocol tasks. */
esp_err_t uart_link_init(void);

#ifdef __cplusplus
}
#endif
