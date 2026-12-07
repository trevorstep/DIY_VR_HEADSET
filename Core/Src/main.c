
#include "main.h"
#include "cmsis_os.h"

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================
   CONFIGURATION
   ============================================================ */

#define MPU6050_ADDRESS             (0x68 << 1)

#define MPU6050_REG_PWR_MGMT_1      0x6B
#define MPU6050_REG_SMPLRT_DIV      0x19
#define MPU6050_REG_CONFIG          0x1A
#define MPU6050_REG_GYRO_CONFIG     0x1B
#define MPU6050_REG_ACCEL_CONFIG    0x1C
#define MPU6050_REG_ACCEL_XOUT_H    0x3B
#define MPU6050_REG_WHO_AM_I        0x75

#define MPU6050_WHO_AM_I_VALUE      0x68

#define RAD_TO_DEG                  57.2957795f

#define GYRO_CALIBRATION_SAMPLES    300
#define SAMPLE_INTERVAL_MS          10

#define FILTER_ALPHA                0.98f

#define UART_TIMEOUT                20

/* ============================================================
   HARDWARE HANDLES
   ============================================================ */

I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* ============================================================
   GLOBAL SENSOR STATE
   ============================================================ */

static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;

static float pitch = 0.0f;
static float yaw = 0.0f;
static float roll = 0.0f;

static uint8_t filter_initialized = 0;

/* ============================================================
   FUNCTION DECLARATIONS
   ============================================================ */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);

static HAL_StatusTypeDef MPU6050_WakeAndVerify(void);
static HAL_StatusTypeDef MPU6050_ReadRaw(int16_t *data);
static HAL_StatusTypeDef MPU6050_Recover(void);
static HAL_StatusTypeDef MPU6050_CalibrateGyro(void);

static void MPU6050_UpdateOrientation(int16_t *data, float dt);

static void FormatAngle(float angle, char *buffer);

static uint8_t CheckSerialCommand(void);
static void SendOrientation(void);
static void SendText(const char *message);

void StartDefaultTask(void *argument);
void StartHeartbeatTask(void *argument);

/* ============================================================
   MAIN
   ============================================================ */

int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();

    SendText("BOOT: UART initialized\r\n");

    MX_I2C1_Init();

    osKernelInitialize();

    const osThreadAttr_t defaultTask_attributes = {
        .name = "defaultTask",
        .stack_size = 1024 * 4,
        .priority = osPriorityNormal
    };

    const osThreadAttr_t heartbeatTask_attributes = {
        .name = "heartbeatTask",
        .stack_size = 128 * 4,
        .priority = osPriorityNormal
    };

    osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
    osThreadNew(StartHeartbeatTask, NULL, &heartbeatTask_attributes);

    osKernelStart();

    while (1)
    {
    }
}

/* ============================================================
   MPU6050 INITIALIZATION
   ============================================================ */

static HAL_StatusTypeDef MPU6050_WakeAndVerify(void)
{
    uint8_t data;
    uint8_t who_am_i;

    /* Wake sensor */
    data = 0x00;

    if (HAL_I2C_Mem_Write(
            &hi2c1,
            MPU6050_ADDRESS,
            MPU6050_REG_PWR_MGMT_1,
            I2C_MEMADD_SIZE_8BIT,
            &data,
            1,
            100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    osDelay(50);

    /* Configure digital low-pass filter */
    data = 0x03;

    if (HAL_I2C_Mem_Write(
            &hi2c1,
            MPU6050_ADDRESS,
            MPU6050_REG_CONFIG,
            I2C_MEMADD_SIZE_8BIT,
            &data,
            1,
            100) != HAL_OK)
    {
        return HAL_ERROR;
    }if (HAL_I2C_Mem_Write(
            &hi2c1, MPU6050_ADDRESS,
            MPU6050_REG_PWR_MGMT_1,
            I2C_MEMADD_SIZE_8BIT,
            &data, 1, 100) != HAL_OK)
    {
        char message[64];

        uint32_t error = HAL_I2C_GetError(&hi2c1);

        snprintf(
            message,
            sizeof(message),
            "MPU: Wake failed. I2C error: 0x%08lX\r\n",
            (unsigned long)error
        );

        SendText(message);

        return HAL_ERROR;
    }

    /* Configure sample rate to approximately 100 Hz */
    data = 0x09;

    if (HAL_I2C_Mem_Write(
            &hi2c1,
            MPU6050_ADDRESS,
            MPU6050_REG_SMPLRT_DIV,
            I2C_MEMADD_SIZE_8BIT,
            &data,
            1,
            100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Gyroscope range: +/- 250 degrees/second */
    data = 0x00;

    if (HAL_I2C_Mem_Write(
            &hi2c1,
            MPU6050_ADDRESS,
            MPU6050_REG_GYRO_CONFIG,
            I2C_MEMADD_SIZE_8BIT,
            &data,
            1,
            100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Accelerometer range: +/- 2g */
    data = 0x00;

    if (HAL_I2C_Mem_Write(
            &hi2c1,
            MPU6050_ADDRESS,
            MPU6050_REG_ACCEL_CONFIG,
            I2C_MEMADD_SIZE_8BIT,
            &data,
            1,
            100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Verify device identity */
    if (HAL_I2C_Mem_Read(
            &hi2c1,
            MPU6050_ADDRESS,
            MPU6050_REG_WHO_AM_I,
            I2C_MEMADD_SIZE_8BIT,
            &who_am_i,
            1,
            100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (who_am_i != MPU6050_WHO_AM_I_VALUE)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/* ============================================================
   MPU6050 READ
   ============================================================ */

static HAL_StatusTypeDef MPU6050_ReadRaw(int16_t *data)
{
    uint8_t buffer[14];

    for (int attempt = 0; attempt < 3; attempt++)
    {
        if (HAL_I2C_Mem_Read(
                &hi2c1,
                MPU6050_ADDRESS,
                MPU6050_REG_ACCEL_XOUT_H,
                I2C_MEMADD_SIZE_8BIT,
                buffer,
                14,
                10) == HAL_OK)
        {
            for (int i = 0; i < 7; i++)
            {
                data[i] =
                    (int16_t)((buffer[i * 2] << 8) |
                              buffer[i * 2 + 1]);
            }

            return HAL_OK;
        }

        osDelay(2);
    }

    return HAL_ERROR;
}

/* ============================================================
   MPU6050 RECOVERY

   Does not recalibrate the gyroscope.
   Preserves existing bias and orientation.
   ============================================================ */

static HAL_StatusTypeDef MPU6050_Recover(void)
{
    HAL_I2C_DeInit(&hi2c1);

    osDelay(10);

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_I2CEx_ConfigAnalogFilter(
            &hi2c1,
            I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
    {
        return HAL_ERROR;
    }

    osDelay(20);

    return MPU6050_WakeAndVerify();
}

/* ============================================================
   GYROSCOPE CALIBRATION

   Takes approximately 3 seconds.
   Keep the headset completely stationary.

   Bias values are only updated after all samples succeed.
   ============================================================ */

static HAL_StatusTypeDef MPU6050_CalibrateGyro(void)
{
    int16_t data[7];

    int64_t sum_x = 0;
    int64_t sum_y = 0;
    int64_t sum_z = 0;

    for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++)
    {
        if (MPU6050_ReadRaw(data) != HAL_OK)
        {
            char message[64];

            snprintf(
                message,
                sizeof(message),
                "CALIBRATION FAILED at sample %d\r\n",
                i
            );

            SendText(message);

            return HAL_ERROR;
        }

        sum_x += data[4];
        sum_y += data[5];
        sum_z += data[6];

        osDelay(SAMPLE_INTERVAL_MS);
    }

    /* Update bias only after all samples succeed */
    gyro_bias_x = (float)sum_x / GYRO_CALIBRATION_SAMPLES;
    gyro_bias_y = (float)sum_y / GYRO_CALIBRATION_SAMPLES;
    gyro_bias_z = (float)sum_z / GYRO_CALIBRATION_SAMPLES;

    SendText("CALIBRATION SUCCESSFUL\r\n");

    return HAL_OK;
}

/* ============================================================
   ORIENTATION CALCULATION
   ============================================================ */

static void MPU6050_UpdateOrientation(int16_t *data, float dt)
{
    float ax = (float)data[0] / 16384.0f;
    float ay = (float)data[1] / 16384.0f;
    float az = (float)data[2] / 16384.0f;

    float gx = ((float)data[4] - gyro_bias_x) / 131.0f;
    float gy = ((float)data[5] - gyro_bias_y) / 131.0f;
    float gz = ((float)data[6] - gyro_bias_z) / 131.0f;

    float accel_pitch =
        atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;

    float accel_roll =
        atan2f(-ax, az) * RAD_TO_DEG;

    if (!filter_initialized)
    {
        pitch = accel_pitch;
        roll = accel_roll;
        yaw = 0.0f;

        filter_initialized = 1;

        return;
    }

    /* Complementary filter */
    pitch =
        FILTER_ALPHA * (pitch + gy * dt) +
        (1.0f - FILTER_ALPHA) * accel_pitch;

    roll =
        FILTER_ALPHA * (roll + gx * dt) +
        (1.0f - FILTER_ALPHA) * accel_roll;

    /* Yaw is gyro-integrated.
       Python will handle AprilTag drift correction. */
    yaw += gz * dt;
}

/* ============================================================
   SERIAL OUTPUT FORMATTING
   ============================================================ */

static void FormatAngle(float angle, char *buffer)
{
    int32_t value =
        (int32_t)(angle * 100.0f +
                  (angle >= 0.0f ? 0.5f : -0.5f));

    int32_t whole = value / 100;
    int32_t decimal = abs(value % 100);

    snprintf(
        buffer,
        20,
        "%ld.%02ld",
        (long)whole,
        (long)decimal
    );
}

/* ============================================================
   SERIAL COMMAND HANDLING

   Python can send:
       CALIBRATE\n

   Triggers a fresh calibration.
   ============================================================ */

static uint8_t CheckSerialCommand(void)
{
    static char command_buffer[32];
    static uint8_t command_index = 0;

    uint8_t received_byte;

    while (HAL_UART_Receive(
               &huart2,
               &received_byte,
               1,
               0) == HAL_OK)
    {
        if (received_byte == '\n' || received_byte == '\r')
        {
            command_buffer[command_index] = '\0';

            if (strcmp(command_buffer, "CALIBRATE") == 0)
            {
                command_index = 0;
                memset(command_buffer, 0, sizeof(command_buffer));

                return 1;
            }

            command_index = 0;
            memset(command_buffer, 0, sizeof(command_buffer));
        }
        else
        {
            if (command_index < sizeof(command_buffer) - 1)
            {
                command_buffer[command_index++] =
                    (char)received_byte;
            }
            else
            {
                command_index = 0;
                memset(command_buffer, 0, sizeof(command_buffer));
            }
        }
    }

    return 0;
}

/* ============================================================
   SEND ORIENTATION

   Packet format:
       pitch,yaw,roll

   Units: degrees
   ============================================================ */

static void SendOrientation(void)
{
    char pitch_buffer[20];
    char yaw_buffer[20];
    char roll_buffer[20];

    char output[80];

    FormatAngle(pitch, pitch_buffer);
    FormatAngle(yaw, yaw_buffer);
    FormatAngle(roll, roll_buffer);

    int length = snprintf(
        output,
        sizeof(output),
        "%s,%s,%s\r\n",
        pitch_buffer,
        yaw_buffer,
        roll_buffer
    );

    if (length > 0 && length < sizeof(output))
    {
        HAL_UART_Transmit(
            &huart2,
            (uint8_t *)output,
            length,
            UART_TIMEOUT
        );
    }
}

/* ============================================================
   SEND TEXT
   ============================================================ */

static void SendText(const char *message)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)message,
        strlen(message),
        100
    );
}

/* ============================================================
   DEFAULT TASK
   ============================================================ */

void StartDefaultTask(void *argument)
{
    int16_t data[7];

    uint32_t previous_tick;
    uint32_t current_tick;

    float dt;

    (void)argument;

    /* INITIAL SENSOR CONNECTION */

    SendText("IMU: Waiting for sensor...\r\n");

    while (MPU6050_WakeAndVerify() != HAL_OK)
    {
        SendText("IMU: Connection failed. Retrying...\r\n");
        osDelay(500);
    }

    SendText("IMU: Connected successfully!\r\n");

    /* ONE-TIME STARTUP CALIBRATION */

    SendText("IMU: Starting 3-second calibration...\r\n");

    while (MPU6050_CalibrateGyro() != HAL_OK)
    {
        SendText("IMU: Attempting sensor recovery...\r\n");

        while (MPU6050_Recover() != HAL_OK)
        {
            SendText("IMU: Recovery failed. Retrying...\r\n");
            osDelay(500);
        }
    }

    SendText("IMU: Ready! Sending orientation data.\r\n");

    previous_tick = HAL_GetTick();

    /* MAIN LOOP */

    for (;;)
    {
        /* Check for manual recalibration command */
        if (CheckSerialCommand())
        {
            SendText("IMU: Manual calibration requested...\r\n");

            if (MPU6050_CalibrateGyro() == HAL_OK)
            {
                SendText("IMU: Manual calibration complete!\r\n");
            }
            else
            {
                SendText("IMU: Manual calibration failed. Keeping previous bias.\r\n");
            }

            previous_tick = HAL_GetTick();
        }

        /* Read IMU */
        if (MPU6050_ReadRaw(data) == HAL_OK)
        {
        	current_tick = osKernelGetTickCount();

        	dt = (float)(current_tick - previous_tick) / 1000.0f;

        	previous_tick = current_tick;

            if (dt > 0.0f)
            {
                MPU6050_UpdateOrientation(data, dt);

                SendOrientation();
            }
            else
            {
            	char message[64];

            	snprintf(message, sizeof(message),
            	         "DEBUG: dt = %lu ms\r\n",
            	         (unsigned long)(dt * 1000.0f));

            	SendText(message);
            }
        }
        else
        {
            SendText("IMU: Read failed. Recovering sensor...\r\n");

            while (MPU6050_Recover() != HAL_OK)
            {
                SendText("IMU: Recovery failed. Retrying...\r\n");
                osDelay(500);
            }

            SendText("IMU: Recovered. Continuing without recalibration.\r\n");

            previous_tick = osKernelGetTickCount();
        }

        osDelay(SAMPLE_INTERVAL_MS);
    }
}

/* ============================================================
   HEARTBEAT TASK
   ============================================================ */

void StartHeartbeatTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);

        osDelay(500);
    }
}

/* ============================================================
   SYSTEM CLOCK CONFIGURATION
   80 MHz using HSI + PLL
   ============================================================ */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 1;
    RCC_OscInitStruct.PLL.PLLN = 10;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ============================================================
   I2C1 CONFIGURATION
   ============================================================ */

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;

    hi2c1.Init.Timing = 0x10D19CE4;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigAnalogFilter(
            &hi2c1,
            I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ============================================================
   USART2 CONFIGURATION
   115200 baud, 8-N-1
   ============================================================ */

static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ============================================================
   GPIO CONFIGURATION
   ============================================================ */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* ============================================================
   ERROR HANDLER
   ============================================================ */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}
