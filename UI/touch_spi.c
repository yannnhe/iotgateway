#include "touch_spi.h"

#include "main.h"
#include "spi.h"

// SPI 单字节收发的超时
#define TOUCH_SPI_TIMEOUT_MS  20U

// 触摸屏坐标读取命令
#define TOUCH_CMD_X            0xD0U
#define TOUCH_CMD_Y            0x90U

// 压力/接触检测相关 ADC 通道命令；代码通过二者阈值判断是否真的按下
#define TOUCH_CMD_Z1           0xB1U
#define TOUCH_CMD_Z2           0xC1U

// 校准得到的XY范围
#define TOUCH_X_MIN            170U
#define TOUCH_X_MAX            1900U
#define TOUCH_Y_MIN            190U
#define TOUCH_Y_MAX            1900U

// 单字节收发封装
static uint8_t touch_transfer(uint8_t tx)
{
    uint8_t rx = 0U;
    (void)HAL_SPI_TransmitReceive(&hspi5, &tx, &rx, 1U, TOUCH_SPI_TIMEOUT_MS);
    return rx;
}

// 读取一次触摸控制器的 12-bit ADC 通道值
static uint16_t touch_read_adc(uint8_t command)
{
    uint16_t value;

    HAL_GPIO_WritePin(TP_CS_GPIO_Port, TP_CS_Pin, GPIO_PIN_RESET);
    (void)touch_transfer(command);
    value = (uint16_t)touch_transfer(0xFFU) << 8U;
    value |= touch_transfer(0xFFU);
    HAL_GPIO_WritePin(TP_CS_GPIO_Port, TP_CS_Pin, GPIO_PIN_SET);
    return value >> 4U;
}

// 读取 Z1、Z2 两个压力相关通道值，判断是否真的按下
static bool touch_pressed(void)
{
    const uint16_t z1 = touch_read_adc(TOUCH_CMD_Z1);
    const uint16_t z2 = touch_read_adc(TOUCH_CMD_Z2);

    return (z1 > 50U) && (z2 < 3000U);
}

// 初始化触摸 SPI 接口，读取一次 X 通道值起到一次 SPI/控制器预热或丢弃初始读数的作用
void TouchSpi_Init(void)
{
    HAL_GPIO_WritePin(TP_CS_GPIO_Port, TP_CS_Pin, GPIO_PIN_SET);
    (void)touch_read_adc(TOUCH_CMD_X);
}

// 读取触摸屏坐标，返回 true 表示按下且坐标有效，返回 false 表示未按下或坐标无效
bool TouchSpi_GetPoint(uint16_t *x, uint16_t *y)
{
    const uint16_t raw_x = touch_read_adc(TOUCH_CMD_X);
    const uint16_t raw_y = touch_read_adc(TOUCH_CMD_Y);
    int32_t mapped_x;
    int32_t mapped_y;

    if ((x == NULL) || (y == NULL) || !touch_pressed()) return false;

    /* The module is used in landscape: swap X/Y, then mirror both axes. */
    mapped_x = ((int32_t)raw_y - TOUCH_Y_MIN) * 319L / ((int32_t)TOUCH_Y_MAX - TOUCH_Y_MIN);
    mapped_y = ((int32_t)raw_x - TOUCH_X_MIN) * 239L / ((int32_t)TOUCH_X_MAX - TOUCH_X_MIN);
    mapped_x = 319L - mapped_x;
    mapped_y = 239L - mapped_y;

    if (mapped_x < 0L) mapped_x = 0L;
    if (mapped_x > 319L) mapped_x = 319L;
    if (mapped_y < 0L) mapped_y = 0L;
    if (mapped_y > 239L) mapped_y = 239L;
    *x = (uint16_t)mapped_x;
    *y = (uint16_t)mapped_y;
    return true;
}
