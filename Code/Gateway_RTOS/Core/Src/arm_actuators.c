/*
 * arm_actuators.c
 *
 *  Created on: Jul 2, 2026
 *      Author: Eid
 */


/*
 * arm_actuators.c
 *
 *  Created on: Jul 2, 2026
 *      Author: Eid
 */

#include "arm_actuators.h"

/*=========================================================
 *                       SERVO MOTORS
 * ========================================================*/

HAL_StatusTypeDef Servo_Init(Servo_HandleTypeDef *servo, Servo_ID servo_id){

	if(servo == NULL){
		return HAL_ERROR;
	}

	if(servo_id == SERVO_NECK){
		servo->htim = NECK_SERVO_TIM;
		servo->servo_id = SERVO_NECK;
		servo->channel = NECK_SERVO_TIM_CH;
		servo->min_pulse_us = NECK_SERVO_MIN_PULSE_US;
		servo->max_pulse_us = NECK_SERVO_MAX_PULSE_US;
		servo->max_angle = NECK_SERVO_MAX_ANGLE;
	}
	else if(servo_id == SERVO_ELBOW_L){
		servo->htim = ELBOW_SERVO_TIM;
		servo->servo_id = SERVO_ELBOW_L;
		servo->channel = ELBOW_L_SERVO_TIM_CH;
		servo->min_pulse_us = ELBOW_SERVO_MIN_PULSE_US;
		servo->max_pulse_us = ELBOW_SERVO_MAX_PULSE_US;
		servo->max_angle = ELBOW_SERVO_MAX_ANGLE;
	}
	else if(servo_id == SERVO_ELBOW_R){
		servo->htim = ELBOW_SERVO_TIM;
		servo->servo_id = SERVO_ELBOW_R;
		servo->channel = ELBOW_R_SERVO_TIM_CH;
		servo->min_pulse_us = ELBOW_SERVO_MIN_PULSE_US;
		servo->max_pulse_us = ELBOW_SERVO_MAX_PULSE_US;
		servo->max_angle = ELBOW_SERVO_MAX_ANGLE;
	}
	else{
		return HAL_ERROR;
	}

	HAL_TIM_PWM_Start(servo->htim, servo->channel);

	// Move to a safe, known starting position
	Servo_Set_Angle(servo, 0.0f);

	return HAL_OK;
}

// High Level Functions
void Servo_Set_Angle(Servo_HandleTypeDef *servo, float angle_deg){

	if(servo == NULL) return;

	if(angle_deg < 0.0f){
		angle_deg = 0.0f;
	}
	else if(angle_deg > servo->max_angle){
		angle_deg = servo->max_angle;
	}

	uint16_t pulse_us = servo->min_pulse_us +
			(uint16_t)((angle_deg / servo->max_angle) *
			(servo->max_pulse_us - servo->min_pulse_us));

	__HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse_us);

	servo->current_angle = angle_deg;
}

float Servo_Get_Angle(Servo_HandleTypeDef *servo){

	if(servo == NULL) return 0.0f;

	return servo->current_angle;
}


/*=========================================================
 *                  GRIPPER DC MOTORS (L298N)
 * ========================================================*/

HAL_StatusTypeDef Gripper_Init(Gripper_HandleTypeDef *gripper, Gripper_ID gripper_id){

	if(gripper == NULL){
		return HAL_ERROR;
	}

	if(gripper_id == GRIPPER_LEFT){
		gripper->htim_pwm = GRIPPER_L_PWM_TIM;
		gripper->pwm_channel = GRIPPER_L_PWM_CH;
		gripper->in1_port = GRIPPER_L_IN1_PORT;
		gripper->in1_pin = GRIPPER_L_IN1_PIN;
		gripper->in2_port = GRIPPER_L_IN2_PORT;
		gripper->in2_pin = GRIPPER_L_IN2_PIN;
		gripper->gripper_id = GRIPPER_LEFT;
	}
	else if(gripper_id == GRIPPER_RIGHT){
		gripper->htim_pwm = GRIPPER_R_PWM_TIM;
		gripper->pwm_channel = GRIPPER_R_PWM_CH;
		gripper->in1_port = GRIPPER_R_IN1_PORT;
		gripper->in1_pin = GRIPPER_R_IN1_PIN;
		gripper->in2_port = GRIPPER_R_IN2_PORT;
		gripper->in2_pin = GRIPPER_R_IN2_PIN;
		gripper->gripper_id = GRIPPER_RIGHT;
	}
	else{
		return HAL_ERROR;
	}

	HAL_TIM_PWM_Start(gripper->htim_pwm, gripper->pwm_channel);

	Gripper_Stop(gripper);

	return HAL_OK;
}

// High Level Functions
void Gripper_Open(Gripper_HandleTypeDef *gripper, uint32_t speed){

	if(gripper == NULL) return;

	if(speed > GRIPPER_MAX_SPEED){
		speed = GRIPPER_MAX_SPEED;
	}

	Gripper_Set_Forward(gripper, speed);

	gripper->state = Gripper_State_Open;
	gripper->current_speed = (int32_t)speed;
}

void Gripper_Close(Gripper_HandleTypeDef *gripper, uint32_t speed){

	if(gripper == NULL) return;

	if(speed > GRIPPER_MAX_SPEED){
		speed = GRIPPER_MAX_SPEED;
	}

	Gripper_Set_Reverse(gripper, speed);

	gripper->state = Gripper_State_Close;
	gripper->current_speed = -(int32_t)speed;
}

void Gripper_Stop(Gripper_HandleTypeDef *gripper){

	if(gripper == NULL) return;

	HAL_GPIO_WritePin(gripper->in1_port, gripper->in1_pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(gripper->in2_port, gripper->in2_pin, GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(gripper->htim_pwm, gripper->pwm_channel, GRIPPER_MIN_SPEED);

	gripper->state = Gripper_State_Idle;
	gripper->current_speed = 0;
}

// Low Level Functions
void Gripper_Set_Forward(Gripper_HandleTypeDef *gripper, uint32_t speed){
	HAL_GPIO_WritePin(gripper->in1_port, gripper->in1_pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(gripper->in2_port, gripper->in2_pin, GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(gripper->htim_pwm, gripper->pwm_channel, speed);
}

void Gripper_Set_Reverse(Gripper_HandleTypeDef *gripper, uint32_t speed){
	HAL_GPIO_WritePin(gripper->in1_port, gripper->in1_pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(gripper->in2_port, gripper->in2_pin, GPIO_PIN_SET);
	__HAL_TIM_SET_COMPARE(gripper->htim_pwm, gripper->pwm_channel, speed);
}
