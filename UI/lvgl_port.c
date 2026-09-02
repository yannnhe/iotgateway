#include "lvgl_port.h"

#include "lcd_ili9341.h"
#include "touch_spi.h"

#include "main.h"
#include "lvgl.h"

// 定义 LVGL 绘制缓冲区一次容纳 20 行像素
#define LVGL_DRAW_LINES 20U

// LVGL 的单绘制缓冲区：LVGL 先把某个待更新区域绘制到这里，随后调用 lvgl_flush() 将这块像素发送给 LCD
static uint8_t s_draw_buffer[LCD_ILI9341_WIDTH * LVGL_DRAW_LINES * 2U];

static uint32_t lvgl_tick_get(void)
{
    return HAL_GetTick();
}

// LVGL 的显示刷新回调函数：LVGL 绘制完一个矩形区域后调用它
static void lvgl_flush(lv_display_t *display, const lv_area_t *area, uint8_t *pixels)
{
    const uint32_t width = (uint32_t)(area->x2 - area->x1 + 1);
    const uint32_t height = (uint32_t)(area->y2 - area->y1 + 1);

    // 设定 LCD 显存窗口并写入该区域的 RGB565 像素
    (void)LCD_ILI9341_WritePixels((uint16_t)area->x1, (uint16_t)area->y1,
                                   (uint16_t)area->x2, (uint16_t)area->y2,
                                   pixels, width * height * 2U);

    // 通知 LVGL 显示刷新完成
    lv_display_flush_ready(display);
}

// LVGL 的指针输入读取回调函数：LVGL 定期调用它获取当前触摸状态
static void lvgl_touch_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    static uint16_t last_x;
    static uint16_t last_y;
    uint16_t x;
    uint16_t y;

    (void)indev;
    if (TouchSpi_GetPoint(&x, &y)) {
        last_x = x;
        last_y = y;
        data->state = LV_INDEV_STATE_PRESSED;
    }
    else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
    data->point.x = (lv_coord_t)last_x;
    data->point.y = (lv_coord_t)last_y;
}

bool LvglPort_Init(void)
{
    lv_display_t *display;
    lv_indev_t *touch;

    if (!LCD_ILI9341_Init()) return false;
    TouchSpi_Init();
    lv_init();
    lv_tick_set_cb(lvgl_tick_get);

    display = lv_display_create(LCD_ILI9341_WIDTH, LCD_ILI9341_HEIGHT);
    if (display == NULL) return false;

    // 配置为字节交换的 RGB565，使 LVGL 像素字节顺序匹配 ILI9341 经 SPI 接收的高字节在前格式
    lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565_SWAPPED);

    // 注册 s_draw_buffer，使用 LV_DISPLAY_RENDER_MODE_PARTIAL 局部渲染
    lv_display_set_buffers(display, s_draw_buffer, NULL, sizeof(s_draw_buffer), LV_DISPLAY_RENDER_MODE_PARTIAL);
    
    // 注册 LCD 刷新回调
    lv_display_set_flush_cb(display, lvgl_flush);

    touch = lv_indev_create(); // 创建 LVGL 输入设备
    if (touch == NULL) return false;

    // 设备类型设为 LV_INDEV_TYPE_POINTER，并注册触摸读取回调
    lv_indev_set_type(touch, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(touch, lvgl_touch_read);
    
    return true;
}
