#include "lcd_ili9341.h"

#include "main.h"
#include "spi.h"

#define LCD_SPI_TIMEOUT_MS  100U

static bool lcd_write_command(uint8_t command);
static bool lcd_write_data(const uint8_t *data, uint16_t length);
static bool lcd_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2);

// 控制 LCD 片选，CS 为低表示选中设备
static void lcd_cs(bool selected)
{
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin,
                      selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

// 控制 D/C 引脚：低表示寄存器，高表示数据
static void lcd_dc(bool data)
{
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin,
                      data ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// 发送命令字节
static bool lcd_write_command(uint8_t command)
{
    HAL_StatusTypeDef status;

    lcd_cs(true);
    lcd_dc(false);
    status = HAL_SPI_Transmit(&hspi2, &command, 1U, LCD_SPI_TIMEOUT_MS);
    lcd_cs(false);
    return status == HAL_OK;
}

// 发送数据字节序列
static bool lcd_write_data(const uint8_t *data, uint16_t length)
{
    HAL_StatusTypeDef status;

    if ((data == NULL) || (length == 0U)) return false;
    lcd_cs(true);
    lcd_dc(true);
    status = HAL_SPI_Transmit(&hspi2, (uint8_t *)data, length, LCD_SPI_TIMEOUT_MS);
    lcd_cs(false);
    return status == HAL_OK;
}

// 对“先写命令、再写参数”的常见流程做封装
static bool lcd_write_command_data(uint8_t command, const uint8_t *data, uint16_t length)
{
    // 若 length == 0，只发送命令
    return lcd_write_command(command) && ((length == 0U) || lcd_write_data(data, length));
}

// 设置后续显存写入的矩形范围
static bool lcd_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    const uint8_t column[] = {(uint8_t)(x1 >> 8U), (uint8_t)x1, (uint8_t)(x2 >> 8U), (uint8_t)x2};
    const uint8_t page[] = {(uint8_t)(y1 >> 8U), (uint8_t)y1, (uint8_t)(y2 >> 8U), (uint8_t)y2};

    return lcd_write_command_data(0x2AU, column, sizeof(column)) // 设置 X 起止坐标
    && lcd_write_command_data(0x2BU, page, sizeof(page)) // 设置 Y 起止坐标
    && lcd_write_command(0x2CU); // 0x2C（Memory Write），使控制器接收后续 RGB565 像素流
}

// 完成硬件复位和 ILI9341 寄存器初始化
bool LCD_ILI9341_Init(void)
{   
    static const uint8_t cf[] = {0x00U, 0xC1U, 0x30U};
    static const uint8_t ed[] = {0x64U, 0x03U, 0x12U, 0x81U};
    static const uint8_t e8[] = {0x85U, 0x00U, 0x7AU};
    static const uint8_t cb[] = {0x39U, 0x2CU, 0x00U, 0x34U, 0x02U};
    static const uint8_t ea[] = {0x00U, 0x00U};
    static const uint8_t c5[] = {0x45U, 0x15U};
    static const uint8_t b1[] = {0x00U, 0x1AU};
    static const uint8_t b6[] = {0x0AU, 0xA2U};
    static const uint8_t gamma_p[] = {0x0FU, 0x29U, 0x24U, 0x0CU, 0x0EU, 0x09U, 0x4EU,
                                      0x78U, 0x3CU, 0x09U, 0x14U, 0x05U, 0x17U, 0x11U, 0x00U};
    static const uint8_t gamma_n[] = {0x00U, 0x16U, 0x1BU, 0x04U, 0x11U, 0x07U, 0x31U,
                                      0x33U, 0x42U, 0x05U, 0x0FU, 0x0BU, 0x28U, 0x2FU, 0x0FU};
    const uint8_t one_10 = 0x10U;
    const uint8_t one_20 = 0x20U;
    const uint8_t one_90 = 0x90U;
    const uint8_t madctl_landscape_bgr = 0x68U;
    const uint8_t pixel_format_rgb565 = 0x55U;
    const uint8_t zero = 0x00U;
    const uint8_t gamma_curve = 0x01U;

    HAL_GPIO_WritePin(LCD_LED_GPIO_Port, LCD_LED_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(20U);
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(120U);

    if (!lcd_write_command_data(0xCFU, cf, sizeof(cf)) ||
        !lcd_write_command_data(0xEDU, ed, sizeof(ed)) ||
        !lcd_write_command_data(0xE8U, e8, sizeof(e8)) ||
        !lcd_write_command_data(0xCBU, cb, sizeof(cb)) ||
        !lcd_write_command_data(0xF7U, &one_20, 1U) ||
        !lcd_write_command_data(0xEAU, ea, sizeof(ea)) ||
        !lcd_write_command_data(0xC0U, &one_10, 1U) ||
        !lcd_write_command_data(0xC1U, &one_10, 1U) ||
        !lcd_write_command_data(0xC5U, c5, sizeof(c5)) ||
        !lcd_write_command_data(0xC7U, &one_90, 1U) ||
        !lcd_write_command_data(0x36U, &madctl_landscape_bgr, 1U) ||
        !lcd_write_command_data(0x3AU, &pixel_format_rgb565, 1U) ||
        !lcd_write_command_data(0xB1U, b1, sizeof(b1)) ||
        !lcd_write_command_data(0xB6U, b6, sizeof(b6)) ||
        !lcd_write_command_data(0xF2U, &zero, 1U) ||
        !lcd_write_command_data(0x26U, &gamma_curve, 1U) ||
        !lcd_write_command_data(0xE0U, gamma_p, sizeof(gamma_p)) ||
        !lcd_write_command_data(0xE1U, gamma_n, sizeof(gamma_n)) ||
        !lcd_write_command(0x11U)) // 退出休眠
    {
        return false;
    }

    HAL_Delay(120U);
    if (!lcd_write_command(0x29U)) return false; // 打开显示
    HAL_GPIO_WritePin(LCD_LED_GPIO_Port, LCD_LED_Pin, GPIO_PIN_SET);
    return true;
}

// 向一个指定矩形写入完整像素块
bool LCD_ILI9341_WritePixels(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                              const uint8_t *pixels, uint32_t byte_count)
{
    HAL_StatusTypeDef status;

    if ((pixels == NULL) || (x1 > x2) || (y1 > y2) || // 检查坐标顺序
        (x2 >= LCD_ILI9341_WIDTH) || (y2 >= LCD_ILI9341_HEIGHT) || // 检查坐标范围
        (byte_count != ((uint32_t)(x2 - x1 + 1U) * (uint32_t)(y2 - y1 + 1U) * 2U)) || // byte_count 是否严格等于区域像素数 × 2
        !lcd_set_window(x1, y1, x2, y2)) {
        return false;
    }

    lcd_cs(true);
    lcd_dc(true);
    status = HAL_SPI_Transmit(&hspi2, (uint8_t *)pixels, (uint16_t)byte_count, HAL_MAX_DELAY);
    lcd_cs(false);
    return status == HAL_OK;
}

// 全屏纯色填充测试接口
bool LCD_ILI9341_Fill(uint16_t rgb565)
{
    uint8_t pixel[2] = {(uint8_t)(rgb565 >> 8U), (uint8_t)rgb565};
    uint32_t index;

    if (!lcd_set_window(0U, 0U, LCD_ILI9341_WIDTH - 1U, LCD_ILI9341_HEIGHT - 1U)) return false;
    lcd_cs(true);
    lcd_dc(true);
    for (index = 0U; index < ((uint32_t)LCD_ILI9341_WIDTH * LCD_ILI9341_HEIGHT); index++) {
        if (HAL_SPI_Transmit(&hspi2, pixel, sizeof(pixel), LCD_SPI_TIMEOUT_MS) != HAL_OK) {
            lcd_cs(false);
            return false;
        }
    }
    lcd_cs(false);
    return true;
}
