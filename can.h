#ifndef TRAINING_CAN_H
#define TRAINING_CAN_H

#include <stdint.h>
#include <stm32f1xx_hal.h>

/* 初始化 CAN */
HAL_StatusTypeDef TrainingCAN_Init(void);

/* 使用标准帧发送一个字节，id 范围为 0～0x7FF */
HAL_StatusTypeDef TrainingCAN_SendByte(uint32_t id, uint8_t data);
HAL_StatusTypeDef TrainingCAN_ReceiveByte(uint32_t* id, uint8_t* data);
#endif
