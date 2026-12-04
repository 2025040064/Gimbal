#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f1xx_hal.h"
#include "oled.h"
#include "math.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
#define MPU6050_ADDR 0x68
#define MPU6050_WHO_AM_I_VALUE 0x68

#define GYRO_SENSITIVITY  131.0f
#define ACC_SENSITIVITY   16384.0f

#define MPU_READ_OK          0u
#define MPU_READ_I2C_FAIL    1u
#define MPU_READ_IMPLAUSIBLE 2u

typedef struct {
    int16_t acc_x;
    int16_t acc_y;
    int16_t acc_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    float temp;
    float pitch;
    float roll;
    float yaw;
} MPU6050_Data_TypeDef;

typedef struct {
    int16_t gx, gy, gz;
    uint8_t calibrated;
} MPU6050_Bias_TypeDef;

uint8_t MPU6050_Init(void);

uint8_t MPU6050_CalibrateGyro(MPU6050_Bias_TypeDef *bias, uint16_t samples);

uint8_t MPU6050_ReadData(MPU6050_Data_TypeDef *data, float dt_s);

uint8_t MPU6050_GetOpticalPitch(const MPU6050_Data_TypeDef *data, float *pitch_deg);

uint8_t MPU6050_AccelPlausible(const MPU6050_Data_TypeDef *data);

void MPU6050_Display(MPU6050_Data_TypeDef *data);

#endif
