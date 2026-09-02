#ifndef IOTGATEWAY_TOUCH_SPI_H
#define IOTGATEWAY_TOUCH_SPI_H

#include <stdbool.h>
#include <stdint.h>

void TouchSpi_Init(void);
bool TouchSpi_GetPoint(uint16_t *x, uint16_t *y);

#endif /* IOTGATEWAY_TOUCH_SPI_H */
