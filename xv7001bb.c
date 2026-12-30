#include "xv7001bb.h"
#include "spi.h"

#define XV7001BB_SPI_READ_BIT 0x80U
#define XV7001BB_I2C_DISABLE  0x00U

/*
 * 初始化诊断变量，仅供调试器 Watch 窗口观察：
 * stage = 1：正在初始化 SPI
 * stage = 2：正在发送软件复位
 * stage = 3：正在写 IFCtl
 * stage = 4：正在回读 IFCtl
 * stage = 5：IFCtl 回读值不匹配
 * stage = 6：正在发送 Sleep-out
 * stage = 7：正在轮询状态寄存器
 * stage = 8：初始化完成
 * stage = 9：等待状态就绪超时
 */
volatile uint8_t xv_init_stage = 0U;
volatile uint8_t xv_ifctl_readback = 0xFFU;
volatile uint8_t xv_status_readback = 0xFFU;
volatile uint8_t xv_status_poll_count = 0U;

/* 只允许访问手册定义的用户寄存器，避免误写保留地址 */
static uint8_t XV7001bb_IsReadableRegister(uint8_t reg)
{
    switch (reg)
    {
    case XV7001BB_REG_DSPCTL1:
    case XV7001BB_REG_DSPCTL2:
    case XV7001BB_REG_DSPCTL3:
    case XV7001BB_REG_STATUS:
    case XV7001BB_REG_OUTCTL1:
    case XV7001BB_REG_TS_FORMAT:
    case XV7001BB_REG_IFCTL:
        return 1U;

    default:
        return 0U;
    }
}

static uint8_t XV7001bb_IsWritableRegister(uint8_t reg)
{
    switch (reg)
    {
    case XV7001BB_REG_DSPCTL1:
    case XV7001BB_REG_DSPCTL2:
    case XV7001BB_REG_DSPCTL3:
    case XV7001BB_REG_OUTCTL1:
    case XV7001BB_REG_TS_FORMAT:
    case XV7001BB_REG_IFCTL:
        return 1U;

    default:
        return 0U;
    }
}

/* 发送只包含命令地址的单字节命令 */
static HAL_StatusTypeDef XV7001bb_WriteCommand(uint8_t command)
{
    uint8_t tx[1] = { command };
    uint8_t rx[1] = { 0U };

    return TrainingSPI_TransferSelected(tx, rx, 1U);
}

HAL_StatusTypeDef XV7001bb_WriteData(uint8_t reg, uint8_t value)
{
    uint8_t tx[2];
    uint8_t rx[2] = { 0U };

    if (XV7001bb_IsWritableRegister(reg) == 0U)
    {
        return HAL_ERROR;
    }

    /* 第一字节最高位为 0 表示写，第二字节为写入的数据 */
    tx[0] = reg;
    tx[1] = value;

    return TrainingSPI_TransferSelected(tx, rx, 2U);
}

HAL_StatusTypeDef XV7001bb_ReadReg(uint8_t reg, uint8_t* value)
{
    uint8_t tx[2];
    uint8_t rx[2] = { 0U };
    HAL_StatusTypeDef result;

    if ((XV7001bb_IsReadableRegister(reg) == 0U) || (value == NULL))
    {
        return HAL_ERROR;
    }

    /*
     * 第一字节：读命令 + 寄存器地址
     * 第二字节：提供时钟，接收返回数据
     */
    tx[0] = XV7001BB_SPI_READ_BIT | reg;
    tx[1] = 0x00U;

    result = TrainingSPI_TransferSelected(tx, rx, 2U);

    if (result == HAL_OK)
    {
        *value = rx[1];
    }

    return result;
}

HAL_StatusTypeDef XV7001bb_ReadTmp(int16_t* raw_code)
{
    uint8_t tx[3] = {
        XV7001BB_SPI_READ_BIT | XV7001BB_REG_TEMP_READ, 0x00U, 0x00U
    };
    uint8_t rx[3] = { 0U };
    HAL_StatusTypeDef result;
    int16_t packed;

    if (raw_code == NULL)
    {
        return HAL_ERROR;
    }

    result = TrainingSPI_TransferSelected(tx, rx, 3U);
    if (result != HAL_OK)
    {
        return result;
    }

    /*
     * 默认 12 位输出：rx[1] = D[11:4]，rx[2] 高 4 位 = D[3:0]。
     * 合成为原始 16 位补码后除以 16，得到有符号 12 位码值。
     */
    packed = (int16_t)(((uint16_t)rx[1] << 8U) | (uint16_t)rx[2]);
    *raw_code = (int16_t)(packed / 16);

    return HAL_OK;
}

HAL_StatusTypeDef XV7001bb_ReadAngle(int32_t* raw_rate)
{
    uint8_t tx[4] = {
        XV7001BB_SPI_READ_BIT | XV7001BB_REG_RATE_READ, 0x00U, 0x00U, 0x00U
    };
    uint8_t rx[4] = { 0U };
    HAL_StatusTypeDef result;
    uint32_t raw24;

    if (raw_rate == NULL)
    {
        return HAL_ERROR;
    }

    result = TrainingSPI_TransferSelected(tx, rx, 4U);
    if (result != HAL_OK)
    {
        return result;
    }

    /* 24-bit normal read: rx[1]=D[23:16], rx[2]=D[15:8], rx[3]=D[7:0]. */
    raw24 = ((uint32_t)rx[1] << 16U) |
            ((uint32_t)rx[2] << 8U) |
            (uint32_t)rx[3];
    if ((raw24 & 0x00800000UL) != 0UL)
        raw24 |= 0xFF000000UL;
    *raw_rate = (int32_t)raw24;

    return HAL_OK;
}

HAL_StatusTypeDef XV7001bb_SleepIn(void)
{
    HAL_StatusTypeDef result;

    result = XV7001bb_WriteCommand(XV7001BB_REG_SLEEP_IN);
    if (result == HAL_OK)
    {
        HAL_Delay(1U); /* tSLPIN 最小 10 us */
    }

    return result;
}

HAL_StatusTypeDef XV7001bb_SleepOut(void)
{
    HAL_StatusTypeDef result;

    result = XV7001bb_WriteCommand(XV7001BB_REG_SLEEP_OUT);
    if (result == HAL_OK)
    {
        HAL_Delay(1U); /* tSLPOUT 最小 10 us */
    }

    return result;
}

HAL_StatusTypeDef XV7001bb_Reset(void)
{
    HAL_StatusTypeDef result;

    result = XV7001bb_WriteCommand(XV7001BB_REG_RESET);
    if (result == HAL_OK)
    {
        HAL_Delay(1U); /* tSWRST 最小 10 us */
    }

    return result;
}

HAL_StatusTypeDef XV7001bb_Init(void)
{
    HAL_StatusTypeDef result;
    uint8_t ifctl = 0U;
    uint8_t status = 0U;
    uint8_t lpf_readback = 0U;
    uint8_t outctl_readback = 0U;
    uint8_t retry;

    xv_init_stage = 1U;
    result = TrainingSPI_Init();
    if (result != HAL_OK)
    {
        return result;
    }

    HAL_Delay(1U); /* 上电后串口通信等待时间 tIF 为 1 ms */

    /* 复位到手册默认配置，避免之前调试留下的模式影响本次初始化 */
    xv_init_stage = 2U;
    result = XV7001bb_Reset();
    if (result != HAL_OK)
    {
        return result;
    }

    /* SPISel = 0 选择 4 线 SPI，I2C_EN = 0 关闭 I2C */
    xv_init_stage = 3U;
    result = XV7001bb_WriteData(XV7001BB_REG_IFCTL, XV7001BB_I2C_DISABLE);
    if (result != HAL_OK)
    {
        return result;
    }

    HAL_Delay(1U);
    xv_init_stage = 4U;
    result = XV7001bb_ReadReg(XV7001BB_REG_IFCTL, &ifctl);
    if (result != HAL_OK)
    {
        return result;
    }

    xv_ifctl_readback = ifctl;
    xv_init_stage = 5U;
    if (ifctl != XV7001BB_I2C_DISABLE)
    {
        return HAL_ERROR;
    }

    /* 硬件数字低通：二阶，截止频率35 Hz。 */
    result = XV7001bb_WriteData(
        XV7001BB_REG_DSPCTL2, XV7001BB_DSPCTL2_LPF_2ND_35HZ);
    if (result != HAL_OK)
    {
        return result;
    }
    HAL_Delay(1U);
    result = XV7001bb_ReadReg(XV7001BB_REG_DSPCTL2, &lpf_readback);
    if (result != HAL_OK ||
        lpf_readback != XV7001BB_DSPCTL2_LPF_2ND_35HZ)
    {
        return HAL_ERROR;
    }

    /* 角速度24位二进制补码输出，保留bit0默认值1，故写0x05。 */
    result = XV7001bb_WriteData(
        XV7001BB_REG_OUTCTL1, XV7001BB_OUTCTL1_24BIT);
    if (result != HAL_OK)
    {
        return result;
    }
    HAL_Delay(1U);
    result = XV7001bb_ReadReg(XV7001BB_REG_OUTCTL1, &outctl_readback);
    if (result != HAL_OK || outctl_readback != XV7001BB_OUTCTL1_24BIT)
    {
        return HAL_ERROR;
    }

    /* 退出休眠或待机，进入正常工作状态 */
    xv_init_stage = 6U;
    result = XV7001bb_SleepOut();
    if (result != HAL_OK)
    {
        return result;
    }

    /*
     * 上电后温度数据最长 80 ms 可用，角速度输出最长 200 ms 稳定。
     * 轮询状态寄存器，直到温度可读且芯片已退出休眠、进入正常工作状态。
     */
    xv_init_stage = 7U;
    for (retry = 0U; retry < 30U; retry++)
    {
        HAL_Delay(10U);

        xv_status_poll_count = (uint8_t)(retry + 1U);
        result = XV7001bb_ReadReg(XV7001BB_REG_STATUS, &status);
        if (result != HAL_OK)
        {
            return result;
        }

        xv_status_readback = status;
        if (((status & XV7001BB_STATUS_TEMP_READY) != 0U) &&
            ((status & XV7001BB_STATUS_MODE_MASK) == XV7001BB_STATUS_ACTIVE))
        {
            xv_init_stage = 8U;
            return HAL_OK;
        }
    }

    xv_init_stage = 9U;
    return HAL_TIMEOUT;
}
