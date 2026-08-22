/*
 * app_tasks.h
 *
 * Created on: Jul 2, 2026
 * Author: Eid
 */

#ifndef INC_APP_TASKS_H_
#define INC_APP_TASKS_H_

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "main.h"
#include "linear.h"
#include "motor.h"
#include "board1_comm.h"
#include "gateway_protocol.h"

/* Shared Data Structures ----------------------------------------------------*/
typedef struct
{
    float lin_ref[3];
    int32_t rmd_ref;

} ControlReference_t;

typedef struct
{
    float lin_actual[3];
    int32_t rmd_actual;
    uint16_t kp;
    uint16_t kd;

} FeedbackData_t;

#endif /* INC_APP_TASKS_H_ */
