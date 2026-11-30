#include "accelerometer.h"
#include <math.h>
extern I2C_HandleTypeDef hi2c1;
// Accelerometer definitions, retained from Lab 9
#define LSM303_ADDR (0x19U << 1)
#define WHO_AM_I_REG 0x0FU
#define CTRL_REG1_A 0x20U
#define CTRL_REG4_A 0x23U
#define OUT_X_L_A 0x28U
#define ACC_G_PER_LSB 0.004f
#define RAD_TO_DEG 57.2957795f


HAL_StatusTypeDef Init_LSM(void)
  {
      uint8_t config = 0x67;  // 200 Hz, all axes enabled, normal mode
      if (HAL_I2C_Mem_Write(&hi2c1, LSM303_ADDR, CTRL_REG1_A,
                            I2C_MEMADD_SIZE_8BIT, &config, 1, 100) != HAL_OK)
          return HAL_ERROR;

      config = 0x00;         // +/-2g, normal resolution
      if (HAL_I2C_Mem_Write(&hi2c1, LSM303_ADDR, CTRL_REG4_A,
                            I2C_MEMADD_SIZE_8BIT, &config, 1, 100) != HAL_OK)
          return HAL_ERROR;

      HAL_Delay(50);
      return HAL_OK;
  }


  HAL_StatusTypeDef Read_LSM(LSM_Data *s)
  {
      uint8_t data[6];
      // Bit 7 requests sequential register-address increment.
      if (HAL_I2C_Mem_Read(&hi2c1, LSM303_ADDR, OUT_X_L_A | 0x80U,
                          I2C_MEMADD_SIZE_8BIT, data, 6, 3) != HAL_OK)
          return HAL_ERROR;

      int16_t raw_x = (int16_t)(((uint16_t)data[1] << 8) | data[0]);
      int16_t raw_y = (int16_t)(((uint16_t)data[3] << 8) | data[2]);
      int16_t raw_z = (int16_t)(((uint16_t)data[5] << 8) | data[4]);

      // LSM303DLHC normal mode: signed 10-bit values left-aligned in 16 bits.
      // Integer division by 64 is used to avoid implementation-specific right
      // shifting of negative signed integers.
      s->ax = (raw_x / 64) * ACC_G_PER_LSB - s->offset_x;
      s->ay = (raw_y / 64) * ACC_G_PER_LSB - s->offset_y;
      s->az = (raw_z / 64) * ACC_G_PER_LSB - s->offset_z;

      s->roll = atan2f(s->ay, sqrtf(s->ax*s->ax + s->az*s->az)) * RAD_TO_DEG;
      s->pitch = atan2f(-s->ax, sqrtf(s->ay*s->ay + s->az*s->az)) * RAD_TO_DEG;
      return HAL_OK;
  }


HAL_StatusTypeDef Accelerometer_Check(void) { uint8_t id=0; return (HAL_I2C_Mem_Read(&hi2c1, LSM303_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id, 1, 100)==HAL_OK && id==0x33) ? HAL_OK : HAL_ERROR; }