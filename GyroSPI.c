#include <stm32f1xx_hal.h>
#include <../CMSIS_RTOS/cmsis_os.h>
#include "spi.h"
#include "can.h"
#include "xv7001bb.h"

/* 第六步采样和控制参数 */
#define GYRO_SAMPLE_PERIOD_MS       10U
#define GYRO_CAL_SAMPLE_COUNT       100U
#define GYRO_CAL_MAX_ATTEMPTS       200U
#define GYRO_STATUS_DIVIDER         100U
#define GYRO_HALF_TURN_MDEG         180000L
#define GYRO_FULL_TURN_MDEG         360000L
#define GYRO_INTEGRATOR_DIVISOR     28L

/*
 * 角速度积分关系：
 * 280 LSB/(deg/s) * 10 ms = 0.28 LSB/0.001 deg
 * 所以每个采样周期，角度增量（0.001 deg）= 校准后的原始值 / 28。
 */

/* CAN 应用层协议，可按上位机要求统一修改 */
#define CAN_ID_GYRO_DATA            0x120U
#define CAN_ID_GYRO_COMMAND         0x121U
#define CAN_ID_GYRO_COMMAND_LEGACY  0x123U
#define CAN_CMD_ZERO_CALIBRATE      0x01U
#define CAN_GYRO_DATA_LENGTH        8U

/*
 * 启动阶段诊断：
 * 1 = 开始创建任务，2 = LED 任务创建成功，3 = 主任务创建成功，
 * 4 = CAN 初始化结束，5 = CAN 发送任务创建成功，
 * 6 = CAN 接收任务创建成功，7 = 启动调度器。
 */
volatile uint8_t app_start_stage = 0U;

/* 保留第四步的调试变量 */
volatile HAL_StatusTypeDef spi_init_result = HAL_ERROR;
volatile HAL_StatusTypeDef spi_send_result = HAL_ERROR;
volatile uint32_t apb1_hz = 0;
volatile HAL_StatusTypeDef can_init_result = HAL_ERROR;
volatile HAL_StatusTypeDef can_send_result = HAL_ERROR;
volatile HAL_StatusTypeDef can_rx_result = HAL_BUSY;

/* CAN 收发诊断变量 */
volatile uint32_t can_rx_id = 0;
volatile uint8_t can_rx_data = 0;
volatile uint8_t can_rx_length = 0;
volatile uint8_t can_rx_frame[8] = { 0 };
volatile uint32_t can_rx_count = 0;
volatile uint32_t can_rx_error_count = 0;
volatile uint8_t can_rx_last_command = 0;
volatile uint32_t can_tx_count = 0;
volatile uint32_t can_tx_error_count = 0;

/* XV7001BB 初始化诊断变量，可在调试器 Watch 窗口观察 */
volatile uint32_t xv_init_attempts = 0;
volatile HAL_StatusTypeDef xv_init_result = HAL_ERROR;
volatile HAL_StatusTypeDef xv_status_result = HAL_ERROR;
volatile HAL_StatusTypeDef xv_tmp_result = HAL_ERROR;
volatile HAL_StatusTypeDef xv_angle_result = HAL_ERROR;
volatile uint8_t xv_status_value = 0;
volatile int16_t xv_tmp_raw = 0;
volatile int16_t xv_angle_raw = 0;
volatile uint32_t xv_sample_count = 0;

/* 姿态计算和零点校准变量 */
volatile HAL_StatusTypeDef gyro_cal_result = HAL_ERROR;
volatile uint8_t gyro_ready = 0;
volatile uint8_t gyro_calibrated = 0;
volatile uint8_t gyro_zero_cal_samples = 0;
volatile int16_t gyro_zero_offset_raw = 0;
volatile int16_t gyro_rate_raw_calibrated = 0;
volatile int32_t gyro_angle_mdeg = 0;
volatile int32_t gyro_angle_display_mdeg = 0;
volatile int32_t gyro_integrator_remainder = 0;
volatile uint32_t gyro_cal_count = 0;
volatile uint32_t gyro_read_error_count = 0;
volatile uint8_t gyro_zero_cal_request = 0;

static void LED_Thread(void const* argument);
static void task_main(void const* argument);
static void task_can_tx(void const* argument);
static void task_can_rx(void const* argument);

/* 将连续累计角度换算到 -180.000～+180.000 deg */
static int32_t Gyro_NormalizeAngleMdeg(int32_t angle_mdeg)
{
    int32_t wrapped = angle_mdeg % GYRO_FULL_TURN_MDEG;

    if (wrapped > GYRO_HALF_TURN_MDEG)
    {
        wrapped -= GYRO_FULL_TURN_MDEG;
    }
    else if (wrapped < -GYRO_HALF_TURN_MDEG)
    {
        wrapped += GYRO_FULL_TURN_MDEG;
    }

    return wrapped;
}

static int16_t Gyro_RoundAverage(int32_t sum, uint32_t count)
{
    int32_t average;

    if (count == 0U)
    {
        return 0;
    }

    if (sum >= 0)
    {
        average = (sum + (int32_t)(count / 2U)) / (int32_t)count;
    }
    else
    {
        average = (sum - (int32_t)(count / 2U)) / (int32_t)count;
    }

    if (average > 32767)
    {
        average = 32767;
    }
    else if (average < -32768)
    {
        average = -32768;
    }

    return (int16_t)average;
}

/*
 * 使用 10 ms 固定采样周期做梯形/矩形积分。
 * remainder 保存不足 1 个 0.001 deg 的余量，避免整数截断长期累积误差。
 */
static int16_t Gyro_UpdateAngle(
    int16_t raw_rate,
    int16_t zero_offset,
    int32_t* angle_mdeg,
    int32_t* remainder)
{
    int32_t corrected = (int32_t)raw_rate - (int32_t)zero_offset;
    int32_t total;

    if (corrected > 32767L)
    {
        corrected = 32767L;
    }
    else if (corrected < -32768L)
    {
        corrected = -32768L;
    }

    total = corrected + *remainder;
    *angle_mdeg += total / GYRO_INTEGRATOR_DIVISOR;
    *remainder = total % GYRO_INTEGRATOR_DIVISOR;

    return (int16_t)corrected;
}

/* 静止采样 100 次并求平均，作为陀螺仪零点原始值 */
static HAL_StatusTypeDef Gyro_CalibrateZeroOffset(uint32_t* last_wake)
{
    int32_t sum = 0;
    uint16_t valid_count = 0U;
    uint16_t attempts = 0U;
    int16_t raw_rate = 0;
    HAL_StatusTypeDef result;

    gyro_ready = 0U;
    gyro_calibrated = 0U;
    gyro_zero_cal_samples = 0U;
    gyro_cal_result = HAL_BUSY;
    gyro_rate_raw_calibrated = 0;

    while ((valid_count < GYRO_CAL_SAMPLE_COUNT) &&
           (attempts < GYRO_CAL_MAX_ATTEMPTS))
    {
        result = XV7001bb_ReadAngle(&raw_rate);
        xv_angle_result = result;
        attempts++;

        if (result == HAL_OK)
        {
            xv_angle_raw = raw_rate;
            sum += (int32_t)raw_rate;
            valid_count++;
            gyro_zero_cal_samples = (uint8_t)valid_count;
        }
        else
        {
            gyro_read_error_count++;
        }

        osDelayUntil(last_wake, GYRO_SAMPLE_PERIOD_MS);
    }

    if (valid_count < GYRO_CAL_SAMPLE_COUNT)
    {
        gyro_cal_result = HAL_TIMEOUT;
        return HAL_TIMEOUT;
    }

    gyro_zero_offset_raw = Gyro_RoundAverage(sum, valid_count);
    gyro_rate_raw_calibrated = 0;
    gyro_angle_mdeg = 0;
    gyro_angle_display_mdeg = 0;
    gyro_integrator_remainder = 0;
    gyro_calibrated = 1U;
    gyro_ready = 1U;
    gyro_cal_result = HAL_OK;
    gyro_cal_count++;

    return HAL_OK;
}

static void Gyro_SendInt16Le(uint8_t* destination, int16_t value)
{
    uint16_t bits = (uint16_t)value;

    destination[0] = (uint8_t)(bits & 0xFFU);
    destination[1] = (uint8_t)((bits >> 8U) & 0xFFU);
}

static void Gyro_SendInt32Le(uint8_t* destination, int32_t value)
{
    uint32_t bits = (uint32_t)value;

    destination[0] = (uint8_t)(bits & 0xFFU);
    destination[1] = (uint8_t)((bits >> 8U) & 0xFFU);
    destination[2] = (uint8_t)((bits >> 16U) & 0xFFU);
    destination[3] = (uint8_t)((bits >> 24U) & 0xFFU);
}

static uint8_t Gyro_IsZeroCalibrationCommand(
    uint32_t id, uint8_t length, const uint8_t* data)
{
    if ((data == NULL) || (length < 1U))
    {
        return 0U;
    }

    if (((id == CAN_ID_GYRO_COMMAND) ||
         (id == CAN_ID_GYRO_COMMAND_LEGACY)) &&
        (data[0] == CAN_CMD_ZERO_CALIBRATE))
    {
        return 1U;
    }

    return 0U;
}

int main(void)
{
    GPIO_InitTypeDef gpio = { 0 };

    HAL_Init();
    apb1_hz = HAL_RCC_GetPCLK1Freq();
    __GPIOB_CLK_ENABLE();

    /* PB9 控制板载 LED */
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);

    app_start_stage = 1U;

    osThreadDef(LED, LED_Thread, osPriorityNormal, 0,
        configMINIMAL_STACK_SIZE);
    if (osThreadCreate(osThread(LED), NULL) == NULL)
    {
        while (1) {}
    }
    app_start_stage = 2U;

    osThreadDef(MainTask, task_main, osPriorityAboveNormal, 0, 512);
    if (osThreadCreate(osThread(MainTask), NULL) == NULL)
    {
        while (1) {}
    }
    app_start_stage = 3U;

    can_init_result = TrainingCAN_Init();
    app_start_stage = 4U;

    osThreadDef(CanTx, task_can_tx, osPriorityNormal, 0, 256);
    if (osThreadCreate(osThread(CanTx), NULL) == NULL)
    {
        while (1) {}
    }
    app_start_stage = 5U;

    osThreadDef(CanRx, task_can_rx, osPriorityNormal, 0, 256);
    if (osThreadCreate(osThread(CanRx), NULL) == NULL)
    {
        while (1) {}
    }
    app_start_stage = 6U;

    app_start_stage = 7U;
    osKernelStart();

    while (1) {}
}

void SysTick_Handler(void)
{
    HAL_IncTick();
    osSystickHandler();
}

/* 每 0.5 秒翻转一次 PB9 LED */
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
    uint32_t last_wake;
    uint32_t status_divider = 0U;
    uint8_t status = 0U;
    int16_t tmp_raw = 0;
    int16_t rate_raw = 0;
    int16_t corrected_rate = 0;
    int32_t local_angle_mdeg = 0;
    int32_t local_remainder = 0;
    int32_t display_angle_mdeg;
    HAL_StatusTypeDef result;

    (void)argument;

    /* 初始化传感器，失败时每秒重试 */
    for (;;)
    {
        xv_init_attempts++;
        xv_init_result = XV7001bb_Init();
        if (xv_init_result == HAL_OK)
        {
            break;
        }

        osDelay(1000);
    }

    last_wake = osKernelSysTick();

    for (;;)
    {
        if (gyro_zero_cal_request != 0U)
        {
            gyro_zero_cal_request = 0U;
            gyro_ready = 0U;
        }

        /* 上电自动校准，或收到 CAN 命令后重新校准 */
        result = Gyro_CalibrateZeroOffset(&last_wake);
        if (result != HAL_OK)
        {
            osDelay(1000);
            last_wake = osKernelSysTick();
            continue;
        }

        local_angle_mdeg = 0;
        local_remainder = 0;
        status_divider = 0U;

        for (;;)
        {
            if (gyro_zero_cal_request != 0U)
            {
                gyro_zero_cal_request = 0U;
                gyro_ready = 0U;
                break;
            }

            /* 核心角速度采样：固定 10 ms 周期 */
            result = XV7001bb_ReadAngle(&rate_raw);
            xv_angle_result = result;

            if (result == HAL_OK)
            {
                corrected_rate = Gyro_UpdateAngle(
                    rate_raw,
                    gyro_zero_offset_raw,
                    &local_angle_mdeg,
                    &local_remainder);
                display_angle_mdeg =
                    Gyro_NormalizeAngleMdeg(local_angle_mdeg);

                taskENTER_CRITICAL();
                xv_angle_raw = rate_raw;
                gyro_rate_raw_calibrated = corrected_rate;
                gyro_angle_mdeg = local_angle_mdeg;
                gyro_angle_display_mdeg = display_angle_mdeg;
                gyro_integrator_remainder = local_remainder;
                xv_sample_count++;
                taskEXIT_CRITICAL();
            }
            else
            {
                gyro_read_error_count++;
            }

            /* 温度每 10 ms 读取一次，供 CAN 实时上传 */
            result = XV7001bb_ReadTmp(&tmp_raw);
            xv_tmp_result = result;
            if (result == HAL_OK)
            {
                xv_tmp_raw = tmp_raw;
            }

            /* 状态寄存器每 100 ms 检查一次，降低总线占用 */
            if (status_divider == 0U)
            {
                result = XV7001bb_ReadReg(
                    XV7001BB_REG_STATUS, &status);
                xv_status_result = result;
                if (result == HAL_OK)
                {
                    xv_status_value = status;
                }
            }

            status_divider++;
            if (status_divider >= GYRO_STATUS_DIVIDER)
            {
                status_divider = 0U;
            }

            osDelayUntil(&last_wake, GYRO_SAMPLE_PERIOD_MS);
        }
    }
}

/*
 * CAN 发送帧，标准帧 ID = 0x120，DLC = 8，小端字节序：
 * byte 0..3：-180.000～+180.000 deg 的显示角度，单位 0.001 deg
 * byte 4..5：减去零点后的角速度原始值，除以 280 得到 deg/s
 * byte 6..7：温度原始值，换算约为 25 + (raw - 400) / 16 摄氏度
 */
static void task_can_tx(void const* argument)
{
    uint8_t frame[CAN_GYRO_DATA_LENGTH] = { 0U };
    uint32_t tx_wake;
    int32_t angle_mdeg;
    int16_t rate_raw;
    int16_t temperature_raw;

    (void)argument;
    tx_wake = osKernelSysTick();

    for (;;)
    {
        if ((can_init_result == HAL_OK) && (gyro_ready != 0U))
        {
            taskENTER_CRITICAL();
            angle_mdeg = gyro_angle_display_mdeg;
            rate_raw = gyro_rate_raw_calibrated;
            temperature_raw = xv_tmp_raw;
            taskEXIT_CRITICAL();

            Gyro_SendInt32Le(&frame[0], angle_mdeg);
            Gyro_SendInt16Le(&frame[4], rate_raw);
            Gyro_SendInt16Le(&frame[6], temperature_raw);

            can_send_result = TrainingCAN_SendFrame(
                CAN_ID_GYRO_DATA, frame, CAN_GYRO_DATA_LENGTH);

            if (can_send_result == HAL_OK)
            {
                can_tx_count++;
            }
            else
            {
                can_tx_error_count++;
            }
        }

        osDelayUntil(&tx_wake, GYRO_SAMPLE_PERIOD_MS);
    }
}

/*
 * CAN 接收：
 * 记录任意收到的标准数据帧；
 * ID = 0x121（兼容旧测试 ID 0x123）且 byte0 = 0x01 时，
 * 请求主任务重新执行静止零点校准。
 */
static void task_can_rx(void const* argument)
{
    uint32_t frame_id = 0U;
    uint8_t frame_data[8] = { 0U };
    uint8_t frame_length = 0U;
    uint8_t i;
    HAL_StatusTypeDef result;

    (void)argument;

    for (;;)
    {
        if (can_init_result == HAL_OK)
        {
            result = TrainingCAN_ReceiveFrame(
                &frame_id, frame_data, &frame_length);
            can_rx_result = result;

            if (result == HAL_OK)
            {
                can_rx_id = frame_id;
                can_rx_length = frame_length;
                can_rx_data = (frame_length > 0U) ? frame_data[0] : 0U;

                taskENTER_CRITICAL();
                for (i = 0U; i < 8U; i++)
                {
                    can_rx_frame[i] =
                        (i < frame_length) ? frame_data[i] : 0U;
                }
                can_rx_count++;
                taskEXIT_CRITICAL();

                if ((frame_id == CAN_ID_GYRO_COMMAND) ||
                    (frame_id == CAN_ID_GYRO_COMMAND_LEGACY))
                {
                    can_rx_last_command = frame_data[0];
                }

                if (Gyro_IsZeroCalibrationCommand(
                        frame_id, frame_length, frame_data) != 0U)
                {
                    gyro_zero_cal_request = 1U;
                }
            }
            else if (result != HAL_BUSY)
            {
                can_rx_error_count++;
            }
        }

        osDelay(1U);
    }
}

/*
 * 第四步的 SPI/CAN 单字节测试任务已经移除并保留在注释中，
 * 当前 task_main 只执行第六步的采样、积分和零点校准。
 */
// {
//    uint32_t received_id = 0;
//    uint8_t received_data = 0;
//
//    (void)argument;
//
//    spi_init_result = TrainingSPI_Init();
//    can_init_result = TrainingCAN_Init();
//    for (;;)
//    {
//        spi_send_result = TrainingSPI_SendByte(0xAA);
//        can_send_result = TrainingCAN_SendByte(0x123, 0xAA);
//        osDelay(10);
//        can_rx_result = TrainingCAN_ReceiveByte(
//            &received_id, &received_data);
//        if (can_rx_result == HAL_OK)
//        {
//            can_rx_id = received_id;
//            can_rx_data = received_data;
//            can_rx_count++;
//        }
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
