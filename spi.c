#include "spi.h"

/* SPI2 的配置和运行状态 */
static SPI_HandleTypeDef spi2;
static uint8_t spi_ready = 0;

/* 初始化 SPI2 */
HAL_StatusTypeDef TrainingSPI_Init(void)
{
    GPIO_InitTypeDef gpio = { 0 };
    HAL_StatusTypeDef result;

    spi_ready = 0;

    /* 开启 GPIOB 和 SPI2 的时钟 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    /*
     * PB12：片选。
     * 先设置为高电平，不主动选中传感器。
     */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB13：SCLK；PB15：MOSI */
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB14：MISO */
    gpio.Pin = GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 配置 SPI2 */
    spi2.Instance = SPI2;
    spi2.Init.Mode = SPI_MODE_MASTER;
    spi2.Init.Direction = SPI_DIRECTION_2LINES;
    spi2.Init.DataSize = SPI_DATASIZE_8BIT;
    /*
     * XV7001BB 要求 SCLK 空闲为高，并在第二个边沿采样数据，
     * 对应 SPI 模式 3（CPOL = 1，CPHA = 1）。
     */
    spi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
    spi2.Init.CLKPhase = SPI_PHASE_2EDGE;
    spi2.Init.NSS = SPI_NSS_SOFT;
    spi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    spi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi2.Init.TIMode = SPI_TIMODE_DISABLE;
    spi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    spi2.Init.CRCPolynomial = 7;

    result = HAL_SPI_Init(&spi2);

    if (result == HAL_OK)
    {
        spi_ready = 1;
    }

    return result;
}

/* 发送一个字节 */
HAL_StatusTypeDef TrainingSPI_SendByte(uint8_t data)
{
    if (spi_ready == 0)
    {
        return HAL_ERROR;
    }

    return HAL_SPI_Transmit(&spi2, &data, 1, 100);
}
/* 同时发送和接收 SPI 数据 */
HAL_StatusTypeDef TrainingSPI_Transfer(
    uint8_t* tx, uint8_t* rx, uint16_t length)
{
    if ((spi_ready == 0U) ||
        (tx == NULL) ||
        (rx == NULL) ||
        (length == 0U))
    {
        return HAL_ERROR;
    }

    return HAL_SPI_TransmitReceive(&spi2, tx, rx, length, 100U);
}
/* 选中陀螺仪，完成一次 SPI 收发后释放片选 */
HAL_StatusTypeDef TrainingSPI_TransferSelected(
    uint8_t* tx, uint8_t* rx, uint16_t length)
{
    HAL_StatusTypeDef result;

    if ((spi_ready == 0U) ||
        (tx == NULL) ||
        (rx == NULL) ||
        (length == 0U))
    {
        return HAL_ERROR;
    }

    /* PB12/SS 拉低：选中芯片 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);

    result = TrainingSPI_Transfer(tx, rx, length);

    /* 无论成功还是失败，都释放片选 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    return result;
}
