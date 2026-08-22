/*
 * linear.h
 *
 *  Created on: Jun 3, 2026
 *      Author: Eid
 */

#ifndef INC_LINEAR_H_
#define INC_LINEAR_H_

/*=========== Libraries Include ===============*/

#include "stm32f4xx_hal.h"
#include "main.h"
#include <stdint.h>


/*============ Linear Actuators Configuration ================*/
#define LINEAR_ACT_ADC_ID			(&hadc1)
#define LINEAR_ACT_ADC_DMA			(&hdma_adc1)

// Actuator 1 Configuration
#define LINEAR_1_ACT_TIM			(&htim2)
#define LINEAR_1_ACT_TIM_CH1		TIM_CHANNEL_1
#define LINEAR_1_ACT_TIM_CH2		TIM_CHANNEL_2

// Actuator 2 Configuration
#define LINEAR_2_ACT_TIM			(&htim2)
#define LINEAR_2_ACT_TIM_CH1		TIM_CHANNEL_3
#define LINEAR_2_ACT_TIM_CH2		TIM_CHANNEL_4

// Actuator 3 Configuration
#define LINEAR_3_ACT_TIM			(&htim3)
#define LINEAR_3_ACT_TIM_CH1		TIM_CHANNEL_1
#define LINEAR_3_ACT_TIM_CH2		TIM_CHANNEL_2

// Actuator Limits
#define LINEAR_MAX_SPEED			4499
#define LINEAR_MIN_SPEED			0
#define LINEAR_MIN_ADC_VALUE		0U
#define LINEAR_MAX_ADC_VALUE		4095U
#define LINEAR_MAX_STROKE_MM		100.0f
#define LINEAR_MIN_STROKE_MM		0
#define LINEAR_POSITION_TOLERANCE   1.0f // mm


/*================ Driver Enums ==================*/
typedef enum{
	LINEAR_1,
	LINEAR_2,
	LINEAR_3
}Linear_ID;

typedef enum{
	Linear_State_Idle,
	Linear_State_Extend,
	Linear_State_Retract,
	Linear_State_Error
}Linear_state;

/*================= Driver Structure ==========================*/
typedef struct{

	TIM_HandleTypeDef	*htim;
	Linear_ID			linear_id;
	uint32_t			channel_fwd;
	uint32_t			channel_rev;

	ADC_HandleTypeDef	*hadc;
	DMA_HandleTypeDef	*hdma_adc;

	float 				current_position;
	float				target_position;
	float				previous_position;

	// Three Channels from ADC1 (Ch0,Ch1,Ch4)
	uint8_t				adc_indx;

	int32_t				current_speed;
	Linear_state		state;

	// PID Control Parameters
	float Kp;
	float Ki;
	float Kd;

	float previous_error;
	float integral_error;

	// Limits to prevent integral windup and clamp max speed
	float integral_max;
	int32_t max_pwm_output;

}Linear_HandleTypeDef;

/*================ Function Prototypes ========================*/
HAL_StatusTypeDef Linear_Act_Init(Linear_HandleTypeDef *lin_act, Linear_ID lin_id);

// High Level Functions
void Linear_Act_Set_Pos(Linear_HandleTypeDef *lin_act, float target_postion, uint32_t lin_pwm);
float Linear_Act_Get_Pos(Linear_HandleTypeDef *lin_act);
void Linear_Act_Stop(Linear_HandleTypeDef *lin_act);

// Control Functions
/*Gains
 * kp:
 * ki:
 * kd:
 * */
void Linear_Act_Set_Gains(Linear_HandleTypeDef *lin_act, float kp, float ki, float kd);
void Linear_Act_Reset_PID(Linear_HandleTypeDef *lin_act);
// Execution (Call from Timer Interrupt)
void Linear_Act_PID_Compute(Linear_HandleTypeDef *lin_act);

// Low Level Functions
void Linear_Act_Extend(Linear_HandleTypeDef *lin_act, uint32_t act_speed);
void Linear_Act_Retract(Linear_HandleTypeDef *lin_act, uint32_t act_speed);


#endif /* INC_LINEAR_H_ */

