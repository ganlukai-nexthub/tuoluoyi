#ifndef TRAINING_CAN_H
#define TRAINING_CAN_H

#include <stdint.h>
#include <stm32f1xx_hal.h>

/* 初始化 CAN1：标准数据帧，波特率 1 Mbps */
HAL_StatusTypeDef TrainingCAN_Init(void);

/* 发送标准数据帧：id 范围为 0～0x7FF，length 范围为 0～8 */
HAL_StatusTypeDef TrainingCAN_SendFrame(
    uint32_t id, const uint8_t* data, uint8_t length);

/* 非阻塞接收标准数据帧；没有报文时返回 HAL_BUSY */
HAL_StatusTypeDef TrainingCAN_ReceiveFrame(
    uint32_t* id, uint8_t* data, uint8_t* length);

/* 兼容第四步测试的单字节收发接口 */
HAL_StatusTypeDef TrainingCAN_SendByte(uint32_t id, uint8_t data);
HAL_StatusTypeDef TrainingCAN_ReceiveByte(uint32_t* id, uint8_t* data);

#endif
