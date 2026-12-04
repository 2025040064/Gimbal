#include "mpu6050.h"
#include "contest_config.h"
#include <stdio.h>
#include <string.h>

#define SCL_PIN GPIO_PIN_6
#define SDA_PIN GPIO_PIN_7
#define I2C_PORT GPIOB

#define COMPLEMENTARY_FILTER 0.96f
#define ACCEL_MIN_G 0.70f
#define ACCEL_MAX_G 1.30f

static float pitch = 0.0f;
static float roll = 0.0f;
static float yaw = 0.0f;
static uint8_t filter_ready;
static uint32_t last_dt_ms;

static void I2C_Delay(void) {
    for (volatile uint32_t i = 0; i < 12; i++) {
        __NOP();
    }
}

static void I2C_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitStruct.Pin = SCL_PIN | SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(I2C_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
}

static void I2C_Start(void) {
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
    I2C_Delay();
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_RESET);
    I2C_Delay();
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_RESET);
    I2C_Delay();
}

static void I2C_Stop(void) {
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
    I2C_Delay();
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
    I2C_Delay();
}

static uint8_t I2C_SendByte(uint8_t byte) {
    for (uint8_t i = 0; i < 8; i++) {
        if (byte & 0x80) HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
        else HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_RESET);
        I2C_Delay();
        HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
        I2C_Delay();
        HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_RESET);
        byte <<= 1;
    }
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
    I2C_Delay();
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
    I2C_Delay();
    uint8_t ack = HAL_GPIO_ReadPin(I2C_PORT, SDA_PIN);
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_RESET);
    return ack;
}

static uint8_t I2C_ReadByte(uint8_t ack) {
    uint8_t byte = 0;
    HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
    for (uint8_t i = 0; i < 8; i++) {
        byte <<= 1;
        HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
        I2C_Delay();
        if (HAL_GPIO_ReadPin(I2C_PORT, SDA_PIN)) byte |= 0x01;
        HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_RESET);
        I2C_Delay();
    }
    if (ack) HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_RESET);
    else HAL_GPIO_WritePin(I2C_PORT, SDA_PIN, GPIO_PIN_SET);
    I2C_Delay();
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_SET);
    I2C_Delay();
    HAL_GPIO_WritePin(I2C_PORT, SCL_PIN, GPIO_PIN_RESET);
    return byte;
}

static uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t data) {
    I2C_Start();
    if (I2C_SendByte(MPU6050_ADDR << 1)) { I2C_Stop(); return 1; }
    if (I2C_SendByte(reg)) { I2C_Stop(); return 1; }
    if (I2C_SendByte(data)) { I2C_Stop(); return 1; }
    I2C_Stop();
    return 0;
}

static uint8_t MPU6050_ReadReg(uint8_t reg, uint8_t *data, uint8_t len) {
    I2C_Start();
    if (I2C_SendByte(MPU6050_ADDR << 1)) { I2C_Stop(); return 1; }
    if (I2C_SendByte(reg)) { I2C_Stop(); return 1; }
    I2C_Start();
    if (I2C_SendByte((MPU6050_ADDR << 1) | 0x01)) { I2C_Stop(); return 1; }
    for (uint8_t i = 0; i < len; i++) {
        data[i] = I2C_ReadByte(i < len - 1);
    }
    I2C_Stop();
    return 0;
}

uint8_t MPU6050_Init(void) {
    uint8_t who = 0;
    I2C_GPIO_Init();
    HAL_Delay(100);
    if (MPU6050_ReadReg(0x75, &who, 1) || who != MPU6050_WHO_AM_I_VALUE) return 1;
    if (MPU6050_WriteReg(0x6B, 0x80)) return 1;
    HAL_Delay(100);
    if (MPU6050_WriteReg(0x6B, 0x00)) return 1;
    if (MPU6050_WriteReg(0x1B, 0x00)) return 1;
    if (MPU6050_WriteReg(0x1C, 0x00)) return 1;
    if (MPU6050_WriteReg(0x1A, 0x03)) return 1;
    pitch = roll = yaw = 0.0f;
    filter_ready = 0;
    last_dt_ms = 0;
    return 0;
}

uint8_t MPU6050_CalibrateGyro(MPU6050_Bias_TypeDef *bias, uint16_t samples) {
    MPU6050_Data_TypeDef d;
    int32_t gx = 0, gy = 0, gz = 0;
    uint16_t n;
    if (!bias || samples == 0) return 1;
    memset(bias, 0, sizeof(*bias));
    for (n = 0; n < samples; ++n) {
        if (MPU6050_ReadData(&d, 0.02f) != MPU_READ_OK) return 1;
        gx += d.gyro_x; gy += d.gyro_y; gz += d.gyro_z;
        HAL_Delay(5);
    }
    bias->gx = (int16_t)(gx / samples);
    bias->gy = (int16_t)(gy / samples);
    bias->gz = (int16_t)(gz / samples);
    bias->calibrated = 1;
    return 0;
}

uint8_t MPU6050_AccelPlausible(const MPU6050_Data_TypeDef *data) {
    float ax = (float)data->acc_x / ACC_SENSITIVITY;
    float ay = (float)data->acc_y / ACC_SENSITIVITY;
    float az = (float)data->acc_z / ACC_SENSITIVITY;
    float mag2 = ax * ax + ay * ay + az * az;
    return (mag2 >= ACCEL_MIN_G * ACCEL_MIN_G &&
            mag2 <= ACCEL_MAX_G * ACCEL_MAX_G) ? 1u : 0u;
}

uint8_t MPU6050_GetOpticalPitch(const MPU6050_Data_TypeDef *data, float *pitch_deg) {
    float ax, az, raw;
    if (!pitch_deg) return 1;
    if (!MPU6050_AccelPlausible(data)) return 1;
    ax = (float)data->acc_x / ACC_SENSITIVITY;
    az = (float)data->acc_z / ACC_SENSITIVITY;
    raw = atan2f(ax, az) * 180.0f / M_PI;
    *pitch_deg = (float)IMU_PITCH_SIGN * raw - IMU_LEVEL_BIAS_DEG;
    return 0;
}

uint8_t MPU6050_ReadData(MPU6050_Data_TypeDef *data, float dt_s) {
    uint8_t buf[14];
    float ax, ay, az, gx, gy, gz, dt, pitch_acc, roll_acc;
    if (MPU6050_ReadReg(0x3B, buf, 14)) return MPU_READ_I2C_FAIL;
    data->acc_x = (int16_t)((buf[0] << 8) | buf[1]);
    data->acc_y = (int16_t)((buf[2] << 8) | buf[3]);
    data->acc_z = (int16_t)((buf[4] << 8) | buf[5]);
    data->temp = ((int16_t)((buf[6] << 8) | buf[7])) / 340.0f + 36.53f;
    data->gyro_x = (int16_t)((buf[8] << 8) | buf[9]);
    data->gyro_y = (int16_t)((buf[10] << 8) | buf[11]);
    data->gyro_z = (int16_t)((buf[12] << 8) | buf[13]);
    if (!MPU6050_AccelPlausible(data)) return MPU_READ_IMPLAUSIBLE;

    dt = dt_s;
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.25f) { dt = 0.02f; filter_ready = 0; }
    (void)last_dt_ms;

    ax = (float)data->acc_x / ACC_SENSITIVITY;
    ay = (float)data->acc_y / ACC_SENSITIVITY;
    az = (float)data->acc_z / ACC_SENSITIVITY;
    gx = (float)data->gyro_x / GYRO_SENSITIVITY;
    gy = (float)data->gyro_y / GYRO_SENSITIVITY;
    gz = (float)data->gyro_z / GYRO_SENSITIVITY;

    pitch_acc = atan2f(ax, az) * 180.0f / M_PI;
    roll_acc  = atan2f(ay, az) * 180.0f / M_PI;

    if (!filter_ready) {
        pitch = pitch_acc; roll = roll_acc; yaw = 0.0f;
        filter_ready = 1;
    } else {
        pitch += gy * dt;
        roll  += gx * dt;
        yaw   += gz * dt;
        pitch = COMPLEMENTARY_FILTER * pitch + (1.0f - COMPLEMENTARY_FILTER) * pitch_acc;
        roll  = COMPLEMENTARY_FILTER * roll  + (1.0f - COMPLEMENTARY_FILTER) * roll_acc;
    }
    if (pitch > 90.0f) pitch = 90.0f;
    if (pitch < -90.0f) pitch = -90.0f;
    if (roll > 180.0f) roll -= 360.0f;
    if (roll < -180.0f) roll += 360.0f;
    if (yaw > 180.0f) yaw -= 360.0f;
    if (yaw < -180.0f) yaw += 360.0f;
    data->pitch = pitch;
    data->roll = roll;
    data->yaw = yaw;
    return MPU_READ_OK;
}

void MPU6050_Display(MPU6050_Data_TypeDef *data) {
    char buf[17];
    sprintf(buf, "Pitch:%+7.1f      ", data->pitch);
    OLED_ShowString(0, 0, (uint8_t*)buf, 16);
    sprintf(buf, "Roll :%+7.1f      ", data->roll);
    OLED_ShowString(0, 2, (uint8_t*)buf, 16);
    sprintf(buf, "Yaw  :%+7.1f      ", data->yaw);
    OLED_ShowString(0, 4, (uint8_t*)buf, 16);
    sprintf(buf, "Temp :%6.1f C     ", data->temp);
    OLED_ShowString(0, 6, (uint8_t*)buf, 16);
}
