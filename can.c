#include "can.h"

/* CAN 控制器和初始化状态 */
static CAN_HandleTypeDef hcan;
static uint8_t can_ready = 0;

/* 初始化 CAN1：标准帧，1 Mbps */
HAL_StatusTypeDef TrainingCAN_Init(void)
{
    CAN_FilterTypeDef filter = { 0 };
    HAL_StatusTypeDef result;
    GPIO_InitTypeDef can_gpio = { 0 };

    can_ready = 0;

    /* 本配置只适用于 APB1 为 8 MHz */
    if (HAL_RCC_GetPCLK1Freq() != 8000000U)
    {
        return HAL_ERROR;
    }

    /* 开启 GPIOA、AFIO 和 CAN1 时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();

    /* PA11：CAN 接收 */
    can_gpio.Pin = GPIO_PIN_11;
    can_gpio.Mode = GPIO_MODE_INPUT;
    can_gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &can_gpio);

    /* PA12：CAN 发送 */
    can_gpio.Pin = GPIO_PIN_12;
    can_gpio.Mode = GPIO_MODE_AF_PP;
    can_gpio.Pull = GPIO_NOPULL;
    can_gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &can_gpio);

    hcan.Instance = CAN1;

    /* 8 MHz / 1 / (1 + 5 + 2) = 1 Mbps */
    hcan.Init.Prescaler = 1;
    hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1 = CAN_BS1_5TQ;
    hcan.Init.TimeSeg2 = CAN_BS2_2TQ;

    hcan.Init.Mode = CAN_MODE_NORMAL;
    hcan.Init.TimeTriggeredMode = DISABLE;
    hcan.Init.AutoBusOff = DISABLE;
    hcan.Init.AutoWakeUp = DISABLE;
    hcan.Init.AutoRetransmission = DISABLE;
    hcan.Init.ReceiveFifoLocked = DISABLE;
    hcan.Init.TransmitFifoPriority = DISABLE;

    result = HAL_CAN_Init(&hcan);
    if (result != HAL_OK)
    {
        return result;
    }

    /* 接收过滤器允许所有标准帧，后续由任务按 ID 处理 */
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0;
    filter.FilterIdLow = 0;
    filter.FilterMaskIdHigh = 0;
    filter.FilterMaskIdLow = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    result = HAL_CAN_ConfigFilter(&hcan, &filter);
    if (result != HAL_OK)
    {
        return result;
    }

    result = HAL_CAN_Start(&hcan);
    if (result == HAL_OK)
    {
        can_ready = 1U;
    }

    return result;
}

HAL_StatusTypeDef TrainingCAN_SendFrame(
    uint32_t id, const uint8_t* data, uint8_t length)
{
    CAN_TxHeaderTypeDef header = { 0 };
    uint32_t mailbox;
    uint8_t empty = 0U;

    if ((can_ready == 0U) || (id > 0x7FFU) || (length > 8U) ||
        ((length > 0U) && (data == NULL)))
    {
        return HAL_ERROR;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U)
    {
        return HAL_BUSY;
    }

    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = length;
    header.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(
        &hcan, &header, (length > 0U) ? data : &empty, &mailbox);
}

HAL_StatusTypeDef TrainingCAN_ReceiveFrame(
    uint32_t* id, uint8_t* data, uint8_t* length)
{
    CAN_RxHeaderTypeDef header = { 0 };
    uint8_t received[8] = { 0U };
    HAL_StatusTypeDef result;
    uint8_t i;

    if ((can_ready == 0U) ||
        (id == NULL) || (data == NULL) || (length == NULL))
    {
        return HAL_ERROR;
    }

    /* 没有收到报文时立即返回，不阻塞任务 */
    if (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) == 0U)
    {
        return HAL_BUSY;
    }

    result = HAL_CAN_GetRxMessage(
        &hcan, CAN_RX_FIFO0, &header, received);
    if (result != HAL_OK)
    {
        return result;
    }

    /* 只处理标准数据帧 */
    if ((header.IDE != CAN_ID_STD) ||
        (header.RTR != CAN_RTR_DATA) || (header.DLC > 8U))
    {
        return HAL_ERROR;
    }

    *id = header.StdId;
    *length = (uint8_t)header.DLC;

    for (i = 0U; i < (uint8_t)header.DLC; i++)
    {
        data[i] = received[i];
    }

    return HAL_OK;
}

HAL_StatusTypeDef TrainingCAN_SendByte(uint32_t id, uint8_t data)
{
    return TrainingCAN_SendFrame(id, &data, 1U);
}

HAL_StatusTypeDef TrainingCAN_ReceiveByte(uint32_t* id, uint8_t* data)
{
    uint32_t frame_id = 0U;
    uint8_t frame_data[8] = { 0U };
    uint8_t length = 0U;
    HAL_StatusTypeDef result;

    if ((id == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    result = TrainingCAN_ReceiveFrame(&frame_id, frame_data, &length);
    if (result != HAL_OK)
    {
        return result;
    }

    if (length != 1U)
    {
        return HAL_ERROR;
    }

    *id = frame_id;
    *data = frame_data[0];

    return HAL_OK;
}
