#include "ui_app.h"

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "ESPLink.h"
#include "flash.h"
#include "lvgl.h"
#include "lvgl_port.h"
#include "main.h"
#include "modbus.h"
#include "task.h"

#define UI_REFRESH_PERIOD_MS   5U   // UI 任务循环周期
#define UI_LOG_LINES           10U  // 日志屏幕显示的行数

// LVGL 对象指针
static lv_obj_t *s_main_screen;     // 主屏幕对象
static lv_obj_t *s_log_screen;      // 日志屏幕对象
static lv_obj_t *s_temp_value;      // 温度值标签对象
static lv_obj_t *s_humidity_value;  // 湿度值标签对象
static lv_obj_t *s_light_value;     // 光强值标签对象
static lv_obj_t *s_temp_valid;      // 温度值状态对象
static lv_obj_t *s_humidity_valid;  // 湿度值状态对象
static lv_obj_t *s_light_valid;     // 光强值状态对象
static lv_obj_t *s_uptime;          // 系统运行时间标签对象
static lv_obj_t *s_link_state;      // 页脚的 ESP32 在线状态标签
static lv_obj_t *s_log_list;        // Logs 页中的日志列表对象

static void ui_show_logs(lv_event_t *event);
static void ui_show_main(lv_event_t *event);
static lv_obj_t *ui_make_card(lv_obj_t *parent, const char *title, int32_t x, 
                              lv_color_t accent, lv_obj_t **value, lv_obj_t **valid);
static void ui_refresh_logs(void);
static const char *ui_log_message(FlashLogEventType_t type);
static void ui_update_uptime(uint32_t milliseconds);

// 统一设置数据卡片样式
static void ui_style_card(lv_obj_t *card)
{
    lv_obj_set_style_bg_color(card, lv_color_hex(0xFFFFFFU), 0); // 白色背景
    lv_obj_set_style_border_color(card, lv_color_hex(0xC9D8E8U), 0); // 边框颜色
    lv_obj_set_style_border_width(card, 1, 0); // 边框宽度
    lv_obj_set_style_radius(card, 4, 0); // 圆角半径
    lv_obj_set_style_pad_all(card, 4, 0); // 内边距
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE); // 禁止卡片自身滚动
}

// 创建一个“传感器数据卡片”，参数：父对象、标题、横向位置、强调色、值标签指针、状态标签指针
static lv_obj_t *ui_make_card(lv_obj_t *parent, const char *title, int32_t x, lv_color_t accent, lv_obj_t **value, lv_obj_t **valid)
{
    lv_obj_t *card = lv_obj_create(parent); // 创建卡片父对象
    lv_obj_t *label;     

    lv_obj_set_size(card, 104, 98);
    lv_obj_set_pos(card, x, 74);
    ui_style_card(card);

    // 创建标题标签
    label = lv_label_create(card);
    lv_label_set_text(label, title);
    lv_obj_align(label, LV_ALIGN_TOP_MID, 0, 2);
    lv_obj_set_style_text_color(label, accent, 0);

    // 创建值标签
    *value = lv_label_create(card);
    lv_label_set_text(*value, "--");
    lv_obj_align(*value, LV_ALIGN_CENTER, 0, -6);
    lv_obj_set_style_text_font(*value, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(*value, accent, 0);

    // 创建状态标签
    *valid = lv_label_create(card);
    lv_label_set_text(*valid, "Invalid");
    lv_obj_align(*valid, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_text_color(*valid, lv_color_hex(0xD64545U), 0);
    return card;
}

// 创建主屏幕 UI 元素
static void ui_create_main_screen(void)
{
    lv_obj_t *title;
    lv_obj_t *logs_button;
    lv_obj_t *button_label;
    lv_obj_t *footer;
    lv_obj_t *time_title;

    // 创建主屏幕对象
    s_main_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_main_screen, lv_color_hex(0xE8EEF5U), 0);
    lv_obj_clear_flag(s_main_screen, LV_OBJ_FLAG_SCROLLABLE); // 禁止主屏幕滚动

    // 创建标题：Edge Gateway
    title = lv_label_create(s_main_screen);
    lv_label_set_text(title, "Edge Gateway");
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 7);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0x233A58U), 0);

    // 创建日志按钮：点击后触发 ui_show_logs()
    logs_button = lv_button_create(s_main_screen);
    lv_obj_set_size(logs_button, 64, 32);
    lv_obj_align(logs_button, LV_ALIGN_TOP_RIGHT, -5, 5);
    lv_obj_set_style_bg_color(logs_button, lv_color_hex(0x3478C9U), 0);
    lv_obj_add_event_cb(logs_button, ui_show_logs, LV_EVENT_CLICKED, NULL);
    button_label = lv_label_create(logs_button);
    lv_label_set_text(button_label, "Logs");
    lv_obj_center(button_label);

    // 创建三个传感器数据卡片：温度、光强、湿度
    (void)ui_make_card(s_main_screen, "Temperature", 3, lv_color_hex(0xD64545U), &s_temp_value, &s_temp_valid);
    (void)ui_make_card(s_main_screen, "Illuminance", 108, lv_color_hex(0xBB8300U), &s_light_value, &s_light_valid);
    (void)ui_make_card(s_main_screen, "Humidity", 213, lv_color_hex(0x138A8AU), &s_humidity_value, &s_humidity_valid);

    // 创建采样时间标签：显示自开机以来的时间，格式为 HH:MM:SS
    time_title = lv_label_create(s_main_screen);
    lv_label_set_text(time_title, "Time Since Boot");
    lv_obj_align(time_title, LV_ALIGN_TOP_LEFT, 8, 184);
    lv_obj_set_style_text_color(time_title, lv_color_hex(0x53657DU), 0);
    s_uptime = lv_label_create(s_main_screen);
    lv_label_set_text(s_uptime, "00:00:00");
    lv_obj_align(s_uptime, LV_ALIGN_TOP_RIGHT, -9, 184);

    // 创建页脚：显示 ESP32 在线状态
    footer = lv_obj_create(s_main_screen);
    lv_obj_set_size(footer, 320, 34);
    lv_obj_align(footer, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(footer, lv_color_hex(0x17233AU), 0);
    lv_obj_set_style_border_width(footer, 0, 0);
    lv_obj_set_style_radius(footer, 0, 0);
    lv_obj_clear_flag(footer, LV_OBJ_FLAG_SCROLLABLE);
    s_link_state = lv_label_create(footer);
    lv_label_set_text(s_link_state, "ESP32 Offline");
    lv_obj_align(s_link_state, LV_ALIGN_LEFT_MID, 8, 0);
    lv_obj_set_style_text_color(s_link_state, lv_color_hex(0xFF7777U), 0);
}

// 创建日志屏幕 UI 元素
static void ui_create_log_screen(void)
{
    lv_obj_t *title;
    lv_obj_t *back_button;
    lv_obj_t *label;

    // 创建日志屏幕对象
    s_log_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_log_screen, lv_color_hex(0xF7F9FCU), 0);
    lv_obj_clear_flag(s_log_screen, LV_OBJ_FLAG_SCROLLABLE);

    // 创建标题：Latest Logs
    title = lv_label_create(s_log_screen);
    lv_label_set_text(title, "Latest Logs");
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 7);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);

    // 创建返回按钮：点击后触发 ui_show_main()
    back_button = lv_button_create(s_log_screen);
    lv_obj_set_size(back_button, 66, 30);
    lv_obj_align(back_button, LV_ALIGN_TOP_LEFT, 5, 5);
    lv_obj_add_event_cb(back_button, ui_show_main, LV_EVENT_CLICKED, NULL);
    label = lv_label_create(back_button);
    lv_label_set_text(label, "Back");
    lv_obj_center(label);

    // 创建日志列表对象：用于显示日志条目(10 行)
    s_log_list = lv_list_create(s_log_screen);
    lv_obj_set_size(s_log_list, 310, 190);
    lv_obj_align(s_log_list, LV_ALIGN_BOTTOM_MID, 0, -5);
    lv_obj_clear_flag(s_log_list, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_pad_all(s_log_list, 2, 0);
}

// 忽略事件参数，先读取最新日志，再切换到 Logs 页
static void ui_show_logs(lv_event_t *event)
{
    (void)event;
    ui_refresh_logs();
    lv_screen_load(s_log_screen);
}

// 忽略事件参数，切换回主屏幕
static void ui_show_main(lv_event_t *event)
{
    (void)event;
    lv_screen_load(s_main_screen);
}

// 根据日志事件类型返回对应的字符串
static const char *ui_log_message(FlashLogEventType_t type)
{
    switch (type)
    {
        case FLASH_LOG_EVENT_OUTBOX_OVERWRITE: return "Outbox overwrite";
        case FLASH_LOG_EVENT_SYSTEM_BOOT: return "System boot";
        case FLASH_LOG_EVENT_MODBUS_TEMP_HUMI_FAILED: return "Temp/Humi read failed";
        case FLASH_LOG_EVENT_MODBUS_TEMP_HUMI_RECOVERED: return "Temp/Humi recovered";
        case FLASH_LOG_EVENT_MODBUS_LIGHT_FAILED: return "Light read failed";
        case FLASH_LOG_EVENT_MODBUS_LIGHT_RECOVERED: return "Light recovered";
        case FLASH_LOG_EVENT_OUTBOX_WRITE_FAILED: return "Outbox write failed";
        case FLASH_LOG_EVENT_ESP_LINK_ONLINE: return "ESPLink online";
        case FLASH_LOG_EVENT_ESP_LINK_OFFLINE: return "ESPLink offline";
        case FLASH_LOG_EVENT_ESP_LINK_ACK_TIMEOUT: return "ESPLink ACK timeout";
        case FLASH_LOG_EVENT_MQTT_CONNECTED: return "MQTT connected";
        case FLASH_LOG_EVENT_MQTT_DISCONNECTED: return "MQTT disconnected";
        case FLASH_LOG_EVENT_MQTT_RECONNECTING: return "MQTT reconnecting";
        case FLASH_LOG_EVENT_MQTT_PUBLISH_FAILED: return "MQTT publish failed";
        case FLASH_LOG_EVENT_MQTT_PUBACK: return "MQTT PUBACK";
        default: return "Unknown event";
    }
}

// 刷新日志列表：显示最新的日志条目
static void ui_refresh_logs(void)
{
    FlashLogEntry_t entries[UI_LOG_LINES];
    uint32_t count;
    uint32_t index;
    char text[64];

    lv_obj_clean(s_log_list); // 清空旧日志列表
    count = Flash_LogGetLatest(entries, UI_LOG_LINES); // 获取最新日志条目数量
    if (count == 0U)
    {
        (void)lv_list_add_text(s_log_list, "No logs yet");
        return;
    }
    for (index = 0U; index < count; index++)
    {
        // 将日志条目格式化为字符串：HH:MM:SS 消息
        const uint32_t seconds = entries[index].tick / 1000U;
        (void)snprintf(text, sizeof(text), "%02lu:%02lu:%02lu %s",
                       (unsigned long)(seconds / 3600U),
                       (unsigned long)((seconds % 3600U) / 60U),
                       (unsigned long)(seconds % 60U), ui_log_message(entries[index].type));

        (void)lv_list_add_text(s_log_list, text);
    }
}

// 根据传感器数据更新主屏幕的显示
static void ui_update_uptime(uint32_t milliseconds)
{
    const uint32_t seconds = milliseconds / 1000U;

    lv_label_set_text_fmt(s_uptime, "%02lu:%02lu:%02lu",
                          (unsigned long)(seconds / 3600U),
                          (unsigned long)((seconds % 3600U) / 60U),
                          (unsigned long)(seconds % 60U));
}

static void ui_update_sensor(const SensorData_t *data)
{
    const bool temp_humi_valid = (data->valid_mask & SENSOR_VALID_TEMP_HUMI) != 0U;
    const bool light_valid = (data->valid_mask & SENSOR_VALID_LIGHT) != 0U;

    if (temp_humi_valid)
    {
        lv_label_set_text_fmt(s_temp_value, "%.1f C", (double)data->temperature);
        lv_label_set_text_fmt(s_humidity_value, "%.1f %%", (double)data->humidity);
        lv_label_set_text(s_temp_valid, "Valid");
        lv_label_set_text(s_humidity_valid, "Valid");
        lv_obj_set_style_text_color(s_temp_valid, lv_color_hex(0x23964BU), 0);
        lv_obj_set_style_text_color(s_humidity_valid, lv_color_hex(0x23964BU), 0);
    }
    else
    {
        lv_label_set_text(s_temp_value, "--");
        lv_label_set_text(s_humidity_value, "--");
        lv_label_set_text(s_temp_valid, "Invalid");
        lv_label_set_text(s_humidity_valid, "Invalid");
        lv_obj_set_style_text_color(s_temp_valid, lv_color_hex(0xD64545U), 0);
        lv_obj_set_style_text_color(s_humidity_valid, lv_color_hex(0xD64545U), 0);
    }
    if (light_valid)
    {
        lv_label_set_text_fmt(s_light_value, "%.0f lx", (double)data->illuminance);
        lv_label_set_text(s_light_valid, "Valid");
        lv_obj_set_style_text_color(s_light_valid, lv_color_hex(0x23964BU), 0);
    }
    else
    {
        lv_label_set_text(s_light_value, "--");
        lv_label_set_text(s_light_valid, "Invalid");
        lv_obj_set_style_text_color(s_light_valid, lv_color_hex(0xD64545U), 0);
    }
}

// FreeRTOS 中唯一调用 LVGL API 的任务
void UiApp_Task(void *argument)
{
    SensorData_t sample;
    bool previous_link_online = false; // 保存上一次 ESPLink 在线状态
    uint32_t previous_sample_sequence = 0U; // 保存上一次已显示的 Modbus 数据序号
    uint32_t previous_uptime_second = UINT32_MAX;

    (void)argument;
    if (!LvglPort_Init()) vTaskDelete(NULL);

    ui_create_main_screen();
    ui_create_log_screen();
    lv_screen_load(s_main_screen);

    for (;;)
    {
        const uint32_t uptime_milliseconds = HAL_GetTick();
        const uint32_t uptime_second = uptime_milliseconds / 1000U;

        if (uptime_second != previous_uptime_second)
        {
            previous_uptime_second = uptime_second;
            ui_update_uptime(uptime_milliseconds);
        }
        if (Modbus_GetLatestData(&sample) && (sample.sequence != previous_sample_sequence)) // 防止重复显示
        {
            previous_sample_sequence = sample.sequence;
            ui_update_sensor(&sample);
        }
        if (ESPLink_IsOnline() != previous_link_online) // 更新 ESPLink 在线状态
        {
            previous_link_online = ESPLink_IsOnline();
            lv_label_set_text(s_link_state, previous_link_online ? "ESP32 Online" : "ESP32 Offline");
            lv_obj_set_style_text_color(s_link_state, previous_link_online ? lv_color_hex(0x55D69EU) : lv_color_hex(0xFF7777U), 0);
        }
        lv_timer_handler();
        vTaskDelay(pdMS_TO_TICKS(UI_REFRESH_PERIOD_MS));
    }
}
