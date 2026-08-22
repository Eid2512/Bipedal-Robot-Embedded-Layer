/*
 * app_tasks.h
 *
 *  Created on: Jul 4, 2026
 *      Author: Eid
 */

#ifndef INC_APP_TASKS_H_
#define INC_APP_TASKS_H_

#include "main.h"
#include <stdint.h>

/* FreeRTOS Event Flag Definitions */
#define EVENT_JETSON_RX_READY  (1 << 0)
#define EVENT_LEG_L_RX_READY   (1 << 1)
#define EVENT_LEG_R_RX_READY   (1 << 2)

/* Shared Command Structure (Written by JetsonTask, Read by Actuator Tasks) */
typedef struct {
    float leg_lin_ref[6];
    float leg_rmd_ref[2];
    float arm_servo_ref[3];
    int8_t gripper_speed[2];
    uint32_t last_update_tick; // Used for safety timeout
} RobotCommand_t;

/* Shared State Structure (Written by IMU/Legs, Read by JetsonTask) */
typedef struct {
    float leg_lin_actual[6];
    float leg_rmd_actual[2];
    float imu_roll;
    float imu_pitch;
    float imu_roll_rate;
    float imu_pitch_rate;
    float imu_yaw;
} RobotState_t;

/* Global External Variables */
extern RobotCommand_t g_RobotCmd;
extern RobotState_t g_RobotState;


#endif /* INC_APP_TASKS_H_ */
