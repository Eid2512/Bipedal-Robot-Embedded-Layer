/*
 * arm_actuators.h
 *
 *  Created on: Jul 2, 2026
 *      Author: Eid
 */

#ifndef INC_ARM_ACTUATORS_H_
#define INC_ARM_ACTUATORS_H_


/*=========== Libraries Include ===============*/

#include "stm32f4xx_hal.h"
#include "main.h"
#include <stdint.h>


/*============ Servo PWM Timing Assumption ================*/
/*
 * Hardware Timer Settings (Servo Timers)
	Prescaler (PSC): set so the timer counts at 1 MHz (1 tick = 1 us)
	Auto-Reload Register (ARR): 19999
	(This gives a 20 ms period -> 50 Hz servo refresh rate).
	Counter Mode: Up
	Auto-Reload Preload: Enable

	With this configuration, the CCR value written equals the pulse
	width in microseconds directly, so no extra scaling is needed.
 * */

/*============ Servo Motors Configuration ================*/

// Neck Servo Configuration
#define NECK_SERVO_TIM				(&htim5)
#define NECK_SERVO_TIM_CH			TIM_CHANNEL_1
#define NECK_SERVO_MIN_PULSE_US		500U
#define NECK_SERVO_MAX_PULSE_US		2500U
#define NECK_SERVO_MAX_ANGLE		180.0f

// Elbow Servos Configuration (shared timer, separate channels)
// Angle Sensor: Carbon-Film Potentiometer, 220 deg, 100000 cycles min
// Horn: 25T/5.9mm, Operating Travel: 180 +/-5 deg (at 500->2500us)
#define ELBOW_SERVO_TIM				(&htim4)
#define ELBOW_L_SERVO_TIM_CH		TIM_CHANNEL_1
#define ELBOW_R_SERVO_TIM_CH		TIM_CHANNEL_2
#define ELBOW_SERVO_MIN_PULSE_US	500U
#define ELBOW_SERVO_MAX_PULSE_US	2500U
#define ELBOW_SERVO_MAX_ANGLE		180.0f


/*============ Gripper DC Motors (L298N) Configuration ================*/

// Gripper Left (L298N Motor Channel A: IN1/IN2 + ENA)
#define GRIPPER_L_PWM_TIM			(&htim2)
#define GRIPPER_L_PWM_CH			TIM_CHANNEL_1
#define GRIPPER_L_IN1_PORT			GPIOC
#define GRIPPER_L_IN1_PIN			GPIO_PIN_0
#define GRIPPER_L_IN2_PORT			GPIOC
#define GRIPPER_L_IN2_PIN			GPIO_PIN_1

// Gripper Right (L298N Motor Channel B: IN3/IN4 + ENB)
#define GRIPPER_R_PWM_TIM			(&htim2)
#define GRIPPER_R_PWM_CH			TIM_CHANNEL_2
#define GRIPPER_R_IN1_PORT			GPIOC
#define GRIPPER_R_IN1_PIN			GPIO_PIN_2
#define GRIPPER_R_IN2_PORT			GPIOC
#define GRIPPER_R_IN2_PIN			GPIO_PIN_3

// Gripper PWM Limits (match to your ARR on GRIPPER_x_PWM_TIM)
#define GRIPPER_MAX_SPEED			999U
#define GRIPPER_MIN_SPEED			0U


/*================ Driver Enums ==================*/
typedef enum{
	SERVO_NECK,
	SERVO_ELBOW_L,
	SERVO_ELBOW_R
}Servo_ID;

typedef enum{
	GRIPPER_LEFT,
	GRIPPER_RIGHT
}Gripper_ID;

typedef enum{
	Gripper_State_Idle,
	Gripper_State_Open,
	Gripper_State_Close
}Gripper_State;


/*================= Driver Structures ==========================*/
typedef struct{

	TIM_HandleTypeDef	*htim;
	Servo_ID			servo_id;
	uint32_t			channel;

	uint16_t			min_pulse_us;
	uint16_t			max_pulse_us;
	float				max_angle;

	float				current_angle;

}Servo_HandleTypeDef;

typedef struct{

	TIM_HandleTypeDef	*htim_pwm;
	uint32_t			pwm_channel;

	GPIO_TypeDef		*in1_port;
	uint16_t			in1_pin;
	GPIO_TypeDef		*in2_port;
	uint16_t			in2_pin;

	Gripper_ID			gripper_id;
	Gripper_State		state;
	int32_t				current_speed;

}Gripper_HandleTypeDef;


/*================ Function Prototypes ========================*/

// Servo Init
HAL_StatusTypeDef Servo_Init(Servo_HandleTypeDef *servo, Servo_ID servo_id);

// Servo High Level Functions
void Servo_Set_Angle(Servo_HandleTypeDef *servo, float angle_deg);
float Servo_Get_Angle(Servo_HandleTypeDef *servo);

// Gripper Init
HAL_StatusTypeDef Gripper_Init(Gripper_HandleTypeDef *gripper, Gripper_ID gripper_id);

// Gripper High Level Functions
void Gripper_Open(Gripper_HandleTypeDef *gripper, uint32_t speed);
void Gripper_Close(Gripper_HandleTypeDef *gripper, uint32_t speed);
void Gripper_Stop(Gripper_HandleTypeDef *gripper);

// Gripper Low Level Functions
void Gripper_Set_Forward(Gripper_HandleTypeDef *gripper, uint32_t speed);
void Gripper_Set_Reverse(Gripper_HandleTypeDef *gripper, uint32_t speed);


#endif /* INC_ARM_ACTUATORS_H_ */
