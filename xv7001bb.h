#ifndef XV7001BB_H
#define XV7001BB_H

#include <stdint.h>
#include <stm32f1xx_hal.h>

/* 状态寄存器地址 */
#define XV7001BB_REG_STATUS 0x04U

/* 当前阶段：只支持读取状态寄存器 */
HAL_StatusTypeDef XV7001bb_ReadReg(uint8_t reg, uint8_t* value);

#endif
