#ifndef IOTGATEWAY_LCD_ILI9341_H
#define IOTGATEWAY_LCD_ILI9341_H

#include <stdbool.h>
#include <stdint.h>

#define LCD_ILI9341_WIDTH  320U
#define LCD_ILI9341_HEIGHT 240U

bool LCD_ILI9341_Init(void);
bool LCD_ILI9341_WritePixels(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                              const uint8_t *pixels, uint32_t byte_count);
bool LCD_ILI9341_Fill(uint16_t rgb565);

#endif /* IOTGATEWAY_LCD_ILI9341_H */
