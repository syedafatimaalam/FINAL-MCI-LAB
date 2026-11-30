#include "gyroscope.h"

extern SPI_HandleTypeDef hspi1;

#define GYRO_CTRL_REG1  0x20U
#define GYRO_CTRL_REG4  0x23U
#define GYRO_SENSITIVITY 0.00875f

#define CALIBRATION_SAMPLES 500

static float y_dps = 0.0f;
static float gyro_y_bias = 0.0f;


// Write gyroscope register
static HAL_StatusTypeDef gyro_write_register(
    uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value};

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3,
                      GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(&hspi1, tx, 2, 100);

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3,
                      GPIO_PIN_SET);

    return status;
}


// Initialize gyroscope
HAL_StatusTypeDef Gyroscope_Init(void)
{
    if (gyro_write_register(GYRO_CTRL_REG1,
                            0x8F) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (gyro_write_register(GYRO_CTRL_REG4,
                            0x80) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(500);

    return HAL_OK;
}


// Read Y-axis angular velocity
HAL_StatusTypeDef gyro_read_y(void)
{
    uint8_t tx[3] = {0x2AU | 0xC0U, 0, 0};
    uint8_t rx[3] = {0};

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3,
                      GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(
            &hspi1, tx, rx, 3, 3);

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3,
                      GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        int16_t raw =
            (int16_t)(((uint16_t)rx[2] << 8)
                      | rx[1]);

        y_dps = raw * GYRO_SENSITIVITY;
    }

    return status;
}


// Calibrate stationary gyroscope bias
HAL_StatusTypeDef calibrate_gyro_y(void)
{
    float sum = 0.0f;

    gyro_y_bias = 0.0f;

    // Allow sensor to settle
    HAL_Delay(500);

    for (unsigned int i = 0;
         i < CALIBRATION_SAMPLES;
         i++)
    {
        if (gyro_read_y() != HAL_OK)
        {
            return HAL_ERROR;
        }

        sum += y_dps;

        HAL_Delay(10);
    }

    gyro_y_bias =
        sum / (float)CALIBRATION_SAMPLES;

    return HAL_OK;
}


// Return calibrated angular velocity
float Gyroscope_Rate(void)
{
    return -(y_dps - gyro_y_bias);
}