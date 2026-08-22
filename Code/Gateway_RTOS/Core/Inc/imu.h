/*
 * imu.h
 *
 *  Created on: Jun 27, 2026
 *      Author: Eid
 */

#ifndef INC_IMU_H_
#define INC_IMU_H_

#include <stdint.h>
#include "main.h"

// ============================================================================
// HARDWARE CONFIGURATION MACROS
// ============================================================================
#define ICM20689_SPI_PORT      hspi2
#define ICM20689_CS_GPIO_PORT  GPIOB
#define ICM20689_CS_PIN        GPIO_PIN_0
#define ICM20689_INT_GPIO_PORT GPIOA
#define ICM20689_INT_PIN       GPIO_PIN_4

// ============================================================================
// DATA STRUCTURES
// ============================================================================
typedef struct {
    float x;
    float y;
    float z;
} IMU_Axis_t;

typedef struct {
    IMU_Axis_t accel;        // Raw Accel Output in g
    IMU_Axis_t gyro;         // Raw Gyro Output in rad/s

    float      roll_angle;   // Kalman Filtered Roll (radians)
    float      pitch_angle;  // Kalman Filtered Pitch (radians)
    float      yaw;          // Integrated Yaw (radians)

    float      roll_rate;    // Roll rate in rad/s
    float      pitch_rate;   // Pitch rate in rad/s
    float      yaw_rate;     // Yaw rate in rad/s
} ICM20689_Data_t;

void ICM20689_Init(void);
void ICM20689_Calibrate(void);
void ICM20689_ReadAndFilter(ICM20689_Data_t *data, float dt);
void SPI_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len);

#endif /* INC_IMU_H_ */
