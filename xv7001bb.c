#include "xv7001bb.h"
#include "spi.h"

/* 当前阶段：只读取状态寄存器 */
HAL_StatusTypeDef XV7001bb_ReadReg(uint8_t reg, uint8_t* value)
{
    uint8_t tx[2] = { 0 };
    uint8_t rx[2] = { 0 };
    HAL_StatusTypeDef result;

    if ((reg != XV7001BB_REG_STATUS) || (value == NULL))
    {
        return HAL_ERROR;
    }

    /*
     * 第一字节：读命令 + 寄存器地址
     * 第二字节：提供时钟，接收返回数据
     */
    tx[0] = 0x80U | reg;
    tx[1] = 0x00U;

    result = TrainingSPI_TransferSelected(tx, rx, 2U);

    if (result == HAL_OK)
    {
        *value = rx[1];
    }

    return result;
}