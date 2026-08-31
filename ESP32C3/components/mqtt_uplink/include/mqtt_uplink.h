#pragma once

#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Register the MQTT client and start the uplink task. Call before network_start(). */
esp_err_t mqtt_uplink_init(void);

/** True only after the broker has accepted the MQTT session. */
bool mqtt_uplink_is_connected(void);

#ifdef __cplusplus
}
#endif
