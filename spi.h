#ifndef TRAINING_SPI_H
#define TRAINING_SPI_H

#include <stdint.h>
#include <stm32f1xx_hal.h>

/* 初始化 SPI */
HAL_StatusTypeDef TrainingSPI_Init(void);

/* 发送一个字节 */
HAL_StatusTypeDef TrainingSPI_SendByte(uint8_t data);
HAL_StatusTypeDef TrainingSPI_Transfer(
    uint8_t* tx, uint8_t* rx, uint16_t length);
HAL_StatusTypeDef TrainingSPI_TransferSelected(
    uint8_t* tx, uint8_t* rx, uint16_t length);
#endif
