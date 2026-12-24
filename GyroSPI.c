#include <stm32f1xx_hal.h>
#include <../CMSIS_RTOS/cmsis_os.h>
#include "spi.h"
#include "can.h"

/* 便于后续在调试窗口查看执行结果 */
volatile HAL_StatusTypeDef spi_init_result = HAL_ERROR;
volatile HAL_StatusTypeDef spi_send_result = HAL_ERROR;
volatile uint32_t apb1_hz = 0;
volatile HAL_StatusTypeDef can_init_result = HAL_ERROR;
volatile HAL_StatusTypeDef can_send_result = HAL_ERROR;
volatile HAL_StatusTypeDef can_rx_result = HAL_BUSY;

volatile uint32_t can_rx_id = 0;
volatile uint8_t can_rx_data = 0;
volatile uint32_t can_rx_count = 0;

/* 声明两个任务 */
static void LED_Thread(void const* argument);
static void task_main(void const* argument);

int main(void)
{
    HAL_Init();
    apb1_hz = HAL_RCC_GetPCLK1Freq();
    /* 开启 GPIOB 时钟 */
    __GPIOB_CLK_ENABLE();

    /* 配置 PB9，控制板载 LED */
    GPIO_InitTypeDef gpio = { 0 };
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 定义并创建闪灯任务 */
    osThreadDef(LED, LED_Thread, osPriorityNormal, 0,
        configMINIMAL_STACK_SIZE);
    if (osThreadCreate(osThread(LED), NULL) == NULL)
    {
        while (1) {}
    }

    /* 定义并创建主任务 */
    osThreadDef(MainTask, task_main, osPriorityNormal, 0, 1024);
    if (osThreadCreate(osThread(MainTask), NULL) == NULL)
    {
        while (1) {}
    }

    /* 启动任务调度器 */
    osKernelStart();

    while (1) {}
}

/* 系统节拍中断 */
void SysTick_Handler(void)
{
    HAL_IncTick();
    osSystickHandler();
}

/* 闪灯任务：每 0.5 秒改变一次状态 */
static void LED_Thread(void const* argument)
{
    (void)argument;

    for (;;)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
        osDelay(500);

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
        osDelay(500);
    }
}

static void task_main(void const* argument)
{
    (void)argument;

    for (;;)
    {
        osDelay(1000);
    }
}// {
//    uint32_t received_id = 0;
//    uint8_t received_data = 0;
//
//    (void)argument;
//
//    /* 初始化 SPI */
//    spi_init_result = TrainingSPI_Init();
//    if (spi_init_result != HAL_OK)
//    {
//        for (;;)
//        {
//            osDelay(1000);
//        }
//    }
//
//    /* 初始化 CAN 静默回环 */
//    can_init_result = TrainingCAN_Init();
//    if (can_init_result != HAL_OK)
//    {
//        for (;;)
//        {
//            osDelay(1000);
//        }
//    }
//
//    for (;;)
//    {
//        /* 保留之前的 SPI 测试 */
//        spi_send_result = TrainingSPI_SendByte(0xAA);
//
//        /* 向 CAN 内部回环发送一个字节 */
//        can_send_result = TrainingCAN_SendByte(0x123, 0xAA);
//
//        /* 给内部传输一点时间 */
//        osDelay(10);
//
//        /* 尝试接收回环报文 */
//        can_rx_result = TrainingCAN_ReceiveByte(
//            &received_id, &received_data);
//
//        if (can_rx_result == HAL_OK)
//        {
//            can_rx_id = received_id;
//            can_rx_data = received_data;
//            can_rx_count++;
//        }
//
//        osDelay(490);
//    }
//}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t* file, uint32_t line)
{
    (void)file;
    (void)line;

    while (1) {}
}
#endif