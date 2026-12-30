#ifndef XV7001BB_H
#define XV7001BB_H

#include <stdint.h>
#include <stm32f1xx_hal.h>

/* 用户命令寄存器地址 */
#define XV7001BB_REG_DSPCTL1   0x01U
#define XV7001BB_REG_DSPCTL2   0x02U
#define XV7001BB_REG_DSPCTL3   0x03U
#define XV7001BB_REG_STATUS    0x04U
#define XV7001BB_REG_SLEEP_IN  0x05U
#define XV7001BB_REG_SLEEP_OUT 0x06U
#define XV7001BB_REG_STANDBY   0x07U
#define XV7001BB_REG_TEMP_READ 0x08U
#define XV7001BB_REG_RESET     0x09U
#define XV7001BB_REG_RATE_READ 0x0AU
#define XV7001BB_REG_OUTCTL1   0x0BU
#define XV7001BB_REG_TS_FORMAT 0x1CU
#define XV7001BB_REG_IFCTL     0x1FU

/* 状态寄存器位定义 */
#define XV7001BB_STATUS_TEMP_READY 0x08U
#define XV7001BB_STATUS_MODE_MASK  0x07U
#define XV7001BB_STATUS_POWER_ON   0x04U
#define XV7001BB_STATUS_STANDBY    0x02U
#define XV7001BB_STATUS_SLEEP      0x00U
#define XV7001BB_STATUS_ACTIVE     0x01U

/* 默认输出格式下的典型换算参数 */
#define XV7001BB_RATE_LSB_PER_DPS_16 280
#define XV7001BB_RATE_LSB_PER_DPS_24 71680
#define XV7001BB_OUTCTL1_24BIT 0x05U
#define XV7001BB_DSPCTL2_LPF_2ND_35HZ 0x01U
#define XV7001BB_TEMP_25C_CODE    400
#define XV7001BB_TEMP_LSB_PER_C   16

/* 初始化 SPI 和传感器，并等待温度、角速度数据可用 */
HAL_StatusTypeDef XV7001bb_Init(void);

/* 向可写寄存器写入一个字节 */
HAL_StatusTypeDef XV7001bb_WriteData(uint8_t reg, uint8_t value);

/* 从可读寄存器读取一个字节 */
HAL_StatusTypeDef XV7001bb_ReadReg(uint8_t reg, uint8_t* value);

/*
 * 读取温度原始码值。
 * 默认 12 位输出，25 摄氏度附近典型值为 400，
 * 每变化 16 个码值约对应当前温度变化 1 摄氏度。
 */
HAL_StatusTypeDef XV7001bb_ReadTmp(int16_t* raw_code);

/*
 * 读取角速度原始码值。
 * 默认 16 位二进制补码输出，280 LSB 对应 1 deg/s。
 */
HAL_StatusTypeDef XV7001bb_ReadAngle(int32_t* raw_rate);

/* 模式控制和软件复位命令 */
HAL_StatusTypeDef XV7001bb_SleepIn(void);
HAL_StatusTypeDef XV7001bb_SleepOut(void);
HAL_StatusTypeDef XV7001bb_Reset(void);

#endif
