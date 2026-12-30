#include <stm32f1xx_hal.h>
#include <../CMSIS_RTOS/cmsis_os.h>
#include <task.h>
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
#define GYRO_RATE_Q8_SCALE          256LL
/* Raw 24-bit output is still compared on the physical rate scale:
 * 0.5 deg/s = 140*256 raw24 counts. The requested calibration factor
 * 71680/4 = 17920 only changes the angle-per-raw integration scale. */
#define GYRO_ZERO_LOCK_RAW          (140LL * 256LL)
#define GYRO_ZERO_LOCK_Q8           (GYRO_ZERO_LOCK_RAW * GYRO_RATE_Q8_SCALE)
#define GYRO_ZERO_TRACK_DIVISOR     64LL
#define GYRO_INTEGRATOR_DIVISOR_Q8  (28LL * 64LL * GYRO_RATE_Q8_SCALE)
#define GYRO_MOTION_CONFIRM_SAMPLES 10U

/*
 * Motor holding current can inject large, bipolar rate spikes into the
 * shaft-mounted gyro even when the encoder is stationary. Do not integrate
 * a sample until ten consecutive samples above the zero-lock band agree
 * in sign. Pending samples are retained and integrated together when the
 * motion is confirmed, so genuine rotation keeps its full angular travel.
 */
static int8_t gyro_motion_sign = 0;
static uint8_t gyro_motion_confirm_count = 0U;
static uint8_t gyro_motion_confirmed = 0U;
static int64_t gyro_pending_q8 = 0;

/*
 * 角速度积分关系：
 * 280 LSB/(deg/s) * 10 ms = 0.28 LSB/0.001 deg
 * 所以每个采样周期，角度增量（0.001 deg）= 校准后的原始值 / 28。
 * 零点偏移和积分余量使用 Q8 定点数，保留 1/256 个原始计数的精度。
 * 静止时角速度落在 ±140 个原始计数内，角度锁定且零点持续跟踪，防止温漂累积。
 */

/* CAN 应用层协议，可按上位机要求统一修改 */
#define CAN_ID_GYRO_DATA            0x120U
#define CAN_ID_GYRO_COMMAND         0x121U
#define CAN_ID_GYRO_COMMAND_LEGACY  0x123U
#define CAN_CMD_ZERO_CALIBRATE      0x01U
#define CAN_CMD_PRECISION_TRIM_ON   0x02U
#define CAN_CMD_PRECISION_TRIM_OFF  0x03U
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

/* HardFault/栈溢出诊断变量，可在调试器 Watch 中查看 */
volatile uint32_t hardfault_r0 = 0;
volatile uint32_t hardfault_r1 = 0;
volatile uint32_t hardfault_r2 = 0;
volatile uint32_t hardfault_r3 = 0;
volatile uint32_t hardfault_r12 = 0;
volatile uint32_t hardfault_lr = 0;
volatile uint32_t hardfault_pc = 0;
volatile uint32_t hardfault_psr = 0;
volatile uint32_t hardfault_cfsr = 0;
volatile uint32_t hardfault_hfsr = 0;
volatile uint32_t hardfault_dfsr = 0;
volatile uint32_t hardfault_afsr = 0;
volatile uint32_t hardfault_bfar = 0;
volatile uint32_t hardfault_mmfar = 0;
volatile TaskHandle_t stack_overflow_task = NULL;
volatile const char* stack_overflow_task_name = NULL;

/* XV7001BB 初始化诊断变量，可在调试器 Watch 窗口观察 */
volatile uint32_t xv_init_attempts = 0;
volatile HAL_StatusTypeDef xv_init_result = HAL_ERROR;
volatile HAL_StatusTypeDef xv_status_result = HAL_ERROR;
volatile HAL_StatusTypeDef xv_tmp_result = HAL_ERROR;
volatile HAL_StatusTypeDef xv_angle_result = HAL_ERROR;
volatile uint8_t xv_status_value = 0;
volatile int16_t xv_tmp_raw = 0;
volatile int32_t xv_angle_raw = 0;
volatile uint32_t xv_sample_count = 0;

/* 姿态计算和零点校准变量 */
volatile HAL_StatusTypeDef gyro_cal_result = HAL_ERROR;
volatile uint8_t gyro_ready = 0;
volatile uint8_t gyro_calibrated = 0;
volatile uint8_t gyro_zero_cal_samples = 0;
volatile int32_t gyro_zero_offset_raw = 0;
volatile int64_t gyro_zero_offset_q8 = 0;
volatile uint8_t gyro_stationary = 0;
volatile uint32_t gyro_zero_tracking_updates = 0;
volatile int16_t gyro_rate_raw_calibrated = 0;
volatile int32_t gyro_angle_mdeg = 0;
volatile int32_t gyro_angle_display_mdeg = 0;
volatile int32_t gyro_integrator_remainder = 0;
volatile uint32_t gyro_cal_count = 0;
volatile uint32_t gyro_read_error_count = 0;
volatile uint8_t gyro_zero_cal_request = 0;
volatile uint32_t gyro_precision_trim_until_tick = 0;

static void LED_Thread(void const* argument);
static void task_main(void const* argument);
static void task_can_tx(void const* argument);
static void task_can_rx(void const* argument);
static void HardFault_HandlerC(uint32_t* stack);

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

static int16_t Gyro_RoundDivideToInt16(int64_t value, int32_t divisor)
{
    int64_t rounded;

    if (divisor <= 0)
    {
        return 0;
    }

    if (value >= 0)
    {
        rounded = (value + divisor / 2) / divisor;
    }
    else
    {
        rounded = (value - divisor / 2) / divisor;
    }

    if (rounded > 32767)
    {
        rounded = 32767;
    }
    else if (rounded < -32768)
    {
        rounded = -32768;
    }

    return (int16_t)rounded;
}

static int32_t Gyro_RoundDivideToInt32(int64_t value, int32_t divisor)
{
    int64_t rounded;
    if (divisor <= 0) return 0;
    rounded = (value >= 0)
        ? (value + divisor / 2) / divisor
        : (value - divisor / 2) / divisor;
    if (rounded > 2147483647LL) rounded = 2147483647LL;
    if (rounded < -2147483648LL) rounded = -2147483648LL;
    return (int32_t)rounded;
}

static int64_t Gyro_RoundAverageQ8(int64_t sum, uint32_t count)
{
    int64_t scaled;

    if (count == 0U)
    {
        return 0;
    }

    scaled = (int64_t)sum * (int64_t)GYRO_RATE_Q8_SCALE;
    if (scaled >= 0)
    {
        return (scaled + (int64_t)(count / 2U)) / (int64_t)count;
    }

    return (scaled - (int64_t)(count / 2U)) / (int64_t)count;
}

/*
 * 使用 10 ms 固定采样周期积分。
 * remainder 以 Q8 原始计数为单位保存不足 1 个 0.001 deg 的余量。
 *
 * 静止锁定：
 * - 当扣除零点后的值落在 ±140 个原始计数（约 ±0.5 deg/s）内时，
 *   认为角速度是零漂/噪声，本次不积分，角度保持不变。
 * - 每个静止周期按 1/64 的比例让 Q8 零点逼近当前原始值，
 *   可以跟踪温度引起的零偏变化；最大跟踪速度约 0.78 deg/s 每秒。
 * - 一旦角速度超过锁定阈值，立即恢复正常积分。
 * - 约 0.5 deg/s 以下的极慢真实转动会与温漂一起被抑制。
 */
static int16_t Gyro_UpdateAngle(
    int32_t raw_rate,
    int32_t* angle_mdeg,
    int64_t* remainder_q8)
{
    int64_t raw_q8 = (int64_t)raw_rate * GYRO_RATE_Q8_SCALE;
    int64_t corrected_q8 = raw_q8 - gyro_zero_offset_q8;
    int64_t sample_q8 = corrected_q8;
    int64_t total_q8;
    int64_t tracking_step;
    int8_t sample_sign;
    uint32_t now_tick = osKernelSysTick();
    uint8_t confirm_samples =
        ((int32_t)(gyro_precision_trim_until_tick - now_tick) > 0)
        ? 1U : GYRO_MOTION_CONFIRM_SAMPLES;

    if ((corrected_q8 >= -GYRO_ZERO_LOCK_Q8) &&
        (corrected_q8 <= GYRO_ZERO_LOCK_Q8))
    {
        gyro_stationary = 1U;
        *remainder_q8 = 0;
        gyro_motion_sign = 0;
        gyro_motion_confirm_count = 0U;
        gyro_motion_confirmed = 0U;
        gyro_pending_q8 = 0;

        tracking_step = corrected_q8 / GYRO_ZERO_TRACK_DIVISOR;
        gyro_zero_offset_q8 += tracking_step;
        gyro_zero_tracking_updates++;
        gyro_zero_offset_raw = Gyro_RoundDivideToInt32(
            gyro_zero_offset_q8, GYRO_RATE_Q8_SCALE);
        gyro_rate_raw_calibrated = 0;
        return 0;
    }

    sample_sign = (corrected_q8 > 0) ? 1 : -1;
    if (gyro_motion_confirmed == 0U)
    {
        if (sample_sign != gyro_motion_sign)
        {
            gyro_motion_sign = sample_sign;
            gyro_motion_confirm_count = 1U;
            gyro_pending_q8 = sample_q8;
        }
        else
        {
            gyro_motion_confirm_count++;
            gyro_pending_q8 += sample_q8;
        }

        if (gyro_motion_confirm_count < confirm_samples)
        {
            gyro_stationary = 1U;
            *remainder_q8 = 0;
            gyro_rate_raw_calibrated = 0;
            return 0;
        }

        /*
         * Motion is confirmed: integrate all pending same-sign samples
         * together. This preserves real rotation instead of discarding the
         * confirmation interval.
         */
        corrected_q8 = gyro_pending_q8;
        gyro_pending_q8 = 0;
        gyro_motion_confirm_count = 0U;
        gyro_motion_confirmed = 1U;
    }
    else if (sample_sign != gyro_motion_sign)
    {
        /*
         * Opposite direction after confirmed motion: stop integrating,
         * retain this sample as the first candidate for the new direction,
         * and require confirmation again.
         */
        gyro_motion_sign = sample_sign;
        gyro_motion_confirm_count = 1U;
        gyro_motion_confirmed = 0U;
        gyro_pending_q8 = sample_q8;
        gyro_stationary = 1U;
        *remainder_q8 = 0;
        gyro_rate_raw_calibrated = 0;
        return 0;
    }

    gyro_stationary = 0U;
    total_q8 = corrected_q8 + *remainder_q8;
    *angle_mdeg += total_q8 / GYRO_INTEGRATOR_DIVISOR_Q8;
    *remainder_q8 = total_q8 % GYRO_INTEGRATOR_DIVISOR_Q8;

    /* CAN rate field remains int16 in the existing protocol: report the
     * 24-bit calibrated rate scaled down by 256 (16-bit-equivalent units).
     * Angle integration above keeps the full 24-bit fractional resolution. */
    return Gyro_RoundDivideToInt16(sample_q8, 256 * (int32_t)GYRO_RATE_Q8_SCALE);
}

/* 静止采样 100 次并求平均，作为陀螺仪零点原始值 */
static HAL_StatusTypeDef Gyro_CalibrateZeroOffset(uint32_t* last_wake)
{
    int64_t sum = 0;
    uint16_t valid_count = 0U;
    uint16_t attempts = 0U;
    int32_t raw_rate = 0;
    HAL_StatusTypeDef result;

    gyro_ready = 0U;
    gyro_calibrated = 0U;
    gyro_zero_cal_samples = 0U;
    gyro_cal_result = HAL_BUSY;
    gyro_rate_raw_calibrated = 0;
    gyro_stationary = 0U;
    gyro_motion_sign = 0;
    gyro_motion_confirm_count = 0U;
    gyro_motion_confirmed = 0U;
    gyro_pending_q8 = 0;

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

    gyro_zero_offset_q8 = Gyro_RoundAverageQ8(sum, valid_count);
    gyro_zero_offset_raw = Gyro_RoundDivideToInt32(
        gyro_zero_offset_q8, GYRO_RATE_Q8_SCALE);
    gyro_zero_tracking_updates = 0;
    gyro_stationary = 1U;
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
    int32_t rate_raw = 0;
    int16_t corrected_rate = 0;
    int32_t local_angle_mdeg = 0;
    int64_t local_remainder = 0;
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
                else if (((frame_id == CAN_ID_GYRO_COMMAND) ||
                          (frame_id == CAN_ID_GYRO_COMMAND_LEGACY)) &&
                         (frame_length >= 1U))
                {
                    if (frame_data[0] == CAN_CMD_PRECISION_TRIM_ON)
                    {
                        gyro_precision_trim_until_tick =
                            osKernelSysTick() + 1500U;
                    }
                    else if (frame_data[0] == CAN_CMD_PRECISION_TRIM_OFF)
                    {
                        gyro_precision_trim_until_tick = 0U;
                        gyro_motion_sign = 0;
                        gyro_motion_confirm_count = 0U;
                        gyro_motion_confirmed = 0U;
                        gyro_pending_q8 = 0;
                    }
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

void vApplicationStackOverflowHook(TaskHandle_t xTask, char* pcTaskName)
{
    stack_overflow_task = xTask;
    stack_overflow_task_name = pcTaskName;
    taskDISABLE_INTERRUPTS();
    while (1) {}
}

void HardFault_Handler(void) __attribute__((naked));
void HardFault_Handler(void)
{
    __asm volatile
    (
        "tst lr, #4      \n"
        "ite eq          \n"
        "mrseq r0, msp   \n"
        "mrsne r0, psp   \n"
        "b HardFault_HandlerC \n"
    );
}

static void HardFault_HandlerC(uint32_t* stack)
{
    hardfault_r0 = stack[0];
    hardfault_r1 = stack[1];
    hardfault_r2 = stack[2];
    hardfault_r3 = stack[3];
    hardfault_r12 = stack[4];
    hardfault_lr = stack[5];
    hardfault_pc = stack[6];
    hardfault_psr = stack[7];

    hardfault_cfsr = SCB->CFSR;
    hardfault_hfsr = SCB->HFSR;
    hardfault_dfsr = SCB->DFSR;
    hardfault_afsr = SCB->AFSR;
    hardfault_bfar = SCB->BFAR;
    hardfault_mmfar = SCB->MMFAR;

    taskDISABLE_INTERRUPTS();
    while (1) {}
}
