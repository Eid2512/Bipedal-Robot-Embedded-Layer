/*
 * imu.c
 *
 *  Created on: Jun 27, 2026
 *      Author: Eid
 */

#include "imu.h"
#include <math.h>

extern SPI_HandleTypeDef ICM20689_SPI_PORT;

/* Configuration Registers */
#define REG_SMPLRT_DIV         0x19
#define REG_CONFIG             0x1A
#define REG_GYRO_CONFIG        0x1B
#define REG_ACCEL_CONFIG       0x1C
#define REG_ACCEL_CONFIG2      0x1D

/* Interrupt Registers */
#define REG_INT_PIN_CFG        0x37
#define REG_INT_ENABLE         0x38
#define REG_INT_STATUS         0x3A

/* Sensor Data Registers */
#define REG_ACCEL_XOUT_H       0x3B
#define REG_ACCEL_XOUT_L       0x3C
#define REG_ACCEL_YOUT_H       0x3D
#define REG_ACCEL_YOUT_L       0x3E
#define REG_ACCEL_ZOUT_H       0x3F
#define REG_ACCEL_ZOUT_L       0x40

#define REG_TEMP_OUT_H         0x41
#define REG_TEMP_OUT_L         0x42

#define REG_GYRO_XOUT_H        0x43
#define REG_GYRO_XOUT_L        0x44
#define REG_GYRO_YOUT_H        0x45
#define REG_GYRO_YOUT_L        0x46
#define REG_GYRO_ZOUT_H        0x47
#define REG_GYRO_ZOUT_L        0x48

/* Control Registers */
#define REG_USER_CTRL          0x6A
#define REG_PWR_MGMT_1         0x6B
#define REG_PWR_MGMT_2         0x6C

/* Identification Register */
#define REG_WHO_AM_I           0x75

#define ACCEL_SCALE_8G        4096.0f    // LSB/g for ±8g
#define GYRO_SCALE_1000DPS    32.8f
#define DEG_TO_RAD            0.01745329252f

static float offset_accel_x = 0.0f, offset_accel_y = 0.0f, offset_accel_z = 0.0f;
static float offset_gyro_x  = 0.0f, offset_gyro_y  = 0.0f, offset_gyro_z  = 0.0f;
static float current_yaw    = 0.0f;

typedef struct {
    float Q_angle; float Q_bias; float R_measure;
    float angle;   float bias;   float P[2][2];
} Kalman_t;

static Kalman_t kalmanRoll;
static Kalman_t kalmanPitch;

// ============================================================================
// PRIVATE HELPER FUNCTIONS
// ============================================================================
static void SPI_WriteReg(uint8_t reg, uint8_t value) {
    uint8_t tx_data[2] = {reg & 0x7F, value};
    HAL_GPIO_WritePin(ICM20689_CS_GPIO_PORT, ICM20689_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&ICM20689_SPI_PORT, tx_data, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(ICM20689_CS_GPIO_PORT, ICM20689_CS_PIN, GPIO_PIN_SET);
}

void SPI_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t tx_data = reg | 0x80;
    HAL_GPIO_WritePin(ICM20689_CS_GPIO_PORT, ICM20689_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&ICM20689_SPI_PORT, &tx_data, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&ICM20689_SPI_PORT, data, len, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(ICM20689_CS_GPIO_PORT, ICM20689_CS_PIN, GPIO_PIN_SET);
}

static void Internal_Kalman_Init(Kalman_t *kf) {
    kf->Q_angle = 0.001f;
    kf->Q_bias = 0.003f;
    kf->R_measure = 0.03f;
    kf->angle = 0.0f;
    kf->bias = 0.0f;
    kf->P[0][0] = 0.0f; kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f; kf->P[1][1] = 0.0f;
}

static float Internal_Kalman_Update(Kalman_t *kf, float newAngle, float newRate, float dt) {
    float rate = newRate - kf->bias;
    kf->angle += dt * rate;

    kf->P[0][0] += dt * (dt*kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_bias * dt;

    float S = kf->P[0][0] + kf->R_measure;
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;
    float y = newAngle - kf->angle;

    kf->angle += K0 * y;
    kf->bias += K1 * y;

    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];

    kf->P[0][0] -= K0 * P00_temp;
    kf->P[0][1] -= K0 * P01_temp;
    kf->P[1][0] -= K1 * P00_temp;
    kf->P[1][1] -= K1 * P01_temp;

    return kf->angle;
}

// ============================================================================
// PUBLIC HIGH-LEVEL FUNCTIONS
// ============================================================================
void ICM20689_Init(void)
{
    /* Software reset */
    SPI_WriteReg(REG_PWR_MGMT_1, 0x80);
    HAL_Delay(100);

    /* Auto-select best clock source */
    SPI_WriteReg(REG_PWR_MGMT_1, 0x01);
    HAL_Delay(10);

    /* Enable all sensors */
    SPI_WriteReg(REG_PWR_MGMT_2, 0x00);

    /* Disable I2C interface */
    SPI_WriteReg(REG_USER_CTRL, 0x10);

    /* Gyro LPF ≈ 184 Hz */
    SPI_WriteReg(REG_CONFIG, 0x01);

    /* 200 Hz output rate */
    SPI_WriteReg(REG_SMPLRT_DIV, 0x04);

    /* Gyroscope ±1000 dps */
    SPI_WriteReg(REG_GYRO_CONFIG, 0x10);

    /* Accelerometer ±8g */
    SPI_WriteReg(REG_ACCEL_CONFIG, 0x10);

    /* Accelerometer LPF */
    SPI_WriteReg(REG_ACCEL_CONFIG2, 0x03);

    /* Interrupt configuration */
    SPI_WriteReg(REG_INT_PIN_CFG, 0x20);

    /* Data Ready interrupt enable */
    SPI_WriteReg(REG_INT_ENABLE, 0x01);

    /* Initialize Kalman filters */
    Internal_Kalman_Init(&kalmanRoll);
    Internal_Kalman_Init(&kalmanPitch);
}

void ICM20689_Calibrate(void) {
    ICM20689_Data_t raw;
    float sum_ax = 0, sum_ay = 0, sum_az = 0;
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    const int num_samples = 200;

    for(int i = 0; i < 10; i++) {
        ICM20689_ReadAndFilter(&raw, 0.005f);
        HAL_Delay(5);
    }

    for (int i = 0; i < num_samples; i++) {
        ICM20689_ReadAndFilter(&raw, 0.005f);
        sum_ax += raw.accel.x; sum_ay += raw.accel.y; sum_az += raw.accel.z;
        sum_gx += raw.gyro.x;  sum_gy += raw.gyro.y;  sum_gz += raw.gyro.z;
        HAL_Delay(5);
    }

    offset_accel_x = sum_ax / num_samples;
    offset_accel_y = sum_ay / num_samples;
    offset_accel_z = (sum_az / num_samples) - 1.0f;

    offset_gyro_x = sum_gx / num_samples;
    offset_gyro_y = sum_gy / num_samples;
    offset_gyro_z = sum_gz / num_samples;

    /* Reset yaw after calibration */
    current_yaw = 0.0f;
}

void ICM20689_ReadAndFilter(ICM20689_Data_t *data, float dt) {
    uint8_t raw_data[14];

    SPI_ReadRegs(REG_ACCEL_XOUT_H, raw_data, 14);

    int16_t ax = (int16_t)((raw_data[0] << 8) | raw_data[1]);
    int16_t ay = (int16_t)((raw_data[2] << 8) | raw_data[3]);
    int16_t az = (int16_t)((raw_data[4] << 8) | raw_data[5]);

    int16_t gx = (int16_t)((raw_data[8] << 8) | raw_data[9]);
    int16_t gy = (int16_t)((raw_data[10] << 8) | raw_data[11]);
    int16_t gz = (int16_t)((raw_data[12] << 8) | raw_data[13]);

    data->accel.x = ((float)ax / ACCEL_SCALE_8G) - offset_accel_x;
    data->accel.y = ((float)ay / ACCEL_SCALE_8G) - offset_accel_y;
    data->accel.z = ((float)az / ACCEL_SCALE_8G) - offset_accel_z;

    data->gyro.x = (((float)gx / GYRO_SCALE_1000DPS) * DEG_TO_RAD) - offset_gyro_x;
    data->gyro.y = (((float)gy / GYRO_SCALE_1000DPS) * DEG_TO_RAD) - offset_gyro_y;
    data->gyro.z = (((float)gz / GYRO_SCALE_1000DPS) * DEG_TO_RAD) - offset_gyro_z;

    float accel_roll = atan2f(data->accel.y, data->accel.z);
    float accel_pitch = atan2f(-data->accel.x,
                        sqrtf(data->accel.y * data->accel.y + data->accel.z * data->accel.z));

    data->roll_angle  = Internal_Kalman_Update(&kalmanRoll, accel_roll, data->gyro.x, dt);
    data->pitch_angle = Internal_Kalman_Update(&kalmanPitch, accel_pitch, data->gyro.y, dt);

    data->roll_rate  = data->gyro.x;
    data->pitch_rate = data->gyro.y;
    data->yaw_rate   = data->gyro.z;

    current_yaw += data->yaw_rate * dt;
    data->yaw = current_yaw;
}
