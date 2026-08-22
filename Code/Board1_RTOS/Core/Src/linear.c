/*
 * linear.c
 *
 *  Created on: Jun 26, 2026
 *      Author: Eid
 */

#include "linear.h"
#include <math.h>

static uint16_t lin_adc_buffer[3];
static 	float dt = 0.001f;

HAL_StatusTypeDef Linear_Act_Init(Linear_HandleTypeDef *lin_act, Linear_ID lin_id){

	if(lin_act == NULL){
		return HAL_ERROR;
	}

	if(lin_id == LINEAR_1){
		lin_act->htim = LINEAR_1_ACT_TIM;
		lin_act->linear_id = LINEAR_1;
		lin_act->channel_fwd = LINEAR_1_ACT_TIM_CH1;
		lin_act->channel_rev = LINEAR_1_ACT_TIM_CH2;
		lin_act->hadc = LINEAR_ACT_ADC_ID;
		lin_act->hdma_adc = LINEAR_ACT_ADC_DMA;
		lin_act->adc_indx = LINEAR_1;
		lin_act->state = Linear_State_Idle;

	}
	else if(lin_id == LINEAR_2){
		lin_act->htim = LINEAR_2_ACT_TIM;
		lin_act->linear_id = LINEAR_2;
		lin_act->channel_fwd = LINEAR_2_ACT_TIM_CH1;
		lin_act->channel_rev = LINEAR_2_ACT_TIM_CH2;
		lin_act->hadc = LINEAR_ACT_ADC_ID;
		lin_act->hdma_adc = LINEAR_ACT_ADC_DMA;
		lin_act->adc_indx = LINEAR_2;
		lin_act->state = Linear_State_Idle;
	}
	else if(lin_id == LINEAR_3){
		lin_act->htim = LINEAR_3_ACT_TIM;
		lin_act->linear_id = LINEAR_3;
		lin_act->channel_fwd = LINEAR_3_ACT_TIM_CH1;
		lin_act->channel_rev = LINEAR_3_ACT_TIM_CH2;
		lin_act->hadc = LINEAR_ACT_ADC_ID;
		lin_act->hdma_adc = LINEAR_ACT_ADC_DMA;
		lin_act->adc_indx = LINEAR_3;
		lin_act->state = Linear_State_Idle;

		// The DMA will start at the end of initializing the last actuator
		HAL_ADC_Start_DMA(LINEAR_ACT_ADC_ID,
		                  (uint32_t *)lin_adc_buffer,
		                  3);
	}

	HAL_TIM_PWM_Start(lin_act->htim, lin_act->channel_fwd);
	HAL_TIM_PWM_Start(lin_act->htim, lin_act->channel_rev);

	return HAL_OK;
}

// High Level Functions
void Linear_Act_Set_Pos(Linear_HandleTypeDef *lin_act, float target_position, uint32_t lin_pwm){

	if((target_position < 0) || (target_position > 100)){
		Linear_Act_Stop(lin_act);
	}

	if(lin_pwm > LINEAR_MAX_SPEED){
		lin_pwm = LINEAR_MAX_SPEED;
	}

	lin_act->current_position = Linear_Act_Get_Pos(lin_act);
	lin_act->target_position = target_position;

	if((lin_act->current_position) < (lin_act->target_position)){
		Linear_Act_Extend(lin_act, lin_pwm);
	}

	if((lin_act->current_position) > (lin_act->target_position)){
		Linear_Act_Retract(lin_act, lin_pwm);
	}
}


float Linear_Act_Get_Pos(Linear_HandleTypeDef *lin_act){

	uint16_t adc_val = lin_adc_buffer[lin_act->adc_indx];

	return ((float)(adc_val - LINEAR_MIN_ADC_VALUE) /
	        (LINEAR_MAX_ADC_VALUE - LINEAR_MIN_ADC_VALUE))
	        * LINEAR_MAX_STROKE_MM;
}


void Linear_Act_Stop(Linear_HandleTypeDef *lin_act){
	  __HAL_TIM_SET_COMPARE(lin_act->htim, lin_act->channel_fwd, LINEAR_MIN_SPEED);
	  __HAL_TIM_SET_COMPARE(lin_act->htim, lin_act->channel_rev, LINEAR_MIN_SPEED);
}

// Control Functions


void Linear_Act_Set_Gains(Linear_HandleTypeDef *lin_act, float kp, float ki, float kd) {
    if (lin_act == NULL) return;

    lin_act->Kp = kp;
    lin_act->Ki = ki;
    lin_act->Kd = kd;

    // Set the limit for integral anti-windup
    lin_act->integral_max = LINEAR_MAX_SPEED / ki;
}

void Linear_Act_Reset_PID(Linear_HandleTypeDef *lin_act) {
    if (lin_act == NULL) return;

    lin_act->previous_error = 0.0f;
    lin_act->integral_error = 0.0f;
}

// Execution (Call from Timer Interrupt)
void Linear_Act_PID_Compute(Linear_HandleTypeDef *lin_act) {

	// Timer
	/*
	 * Hardware Timer Settings
		Prescaler (PSC): 89
		(This divides the 90 MHz clock by 90, resulting in a 1 MHz timer clock).

		Auto-Reload Register (ARR / Counter Period): 999
		(This counts 1000 ticks of the 1 MHz clock before firing the interrupt and resetting).
		Counter Mode: Up
		Auto-Reload Preload: Enable
	 * */

    // Prevent division by zero and null pointer dereference
    if (lin_act == NULL || dt <= 0.0f) return;

    // 1. Update Current Position
    lin_act->current_position = Linear_Act_Get_Pos(lin_act);

    // 2. Calculate Error
    float error = lin_act->target_position - lin_act->current_position;

    // 3. Proportional Term
    float p_term = lin_act->Kp * error;

    // 4. Derivative Term (Derivative on Measurement to avoid kick)
    float current_position_rate = (lin_act->current_position - lin_act->previous_position) / dt;
    float d_term = -lin_act->Kd * current_position_rate;

    // 5. Integral Term with Anti-Windup (Conditional Integration)
    // Estimate the output to check if the actuator is already saturated
    float tentative_output = p_term + d_term + (lin_act->Ki * lin_act->integral_error);

    // Only integrate if the estimated output is below maximum PWM limits
    if (fabsf(tentative_output) < lin_act->max_pwm_output) {
        lin_act->integral_error += (error * dt);
    }

    // Clamp the integral accumulator (Secondary safety bound)
    if (lin_act->integral_error > lin_act->integral_max) {
        lin_act->integral_error = lin_act->integral_max;
    } else if (lin_act->integral_error < -lin_act->integral_max) {
        lin_act->integral_error = -lin_act->integral_max;
    }

    float i_term = lin_act->Ki * lin_act->integral_error;

    // 6. Compute Total Output
    float output = p_term + i_term + d_term;

    // 7. Map Output to PWM and Direction
    int32_t final_pwm = (int32_t)output;

    // Clamp absolute PWM to your defined hardware maximum
    if (final_pwm > LINEAR_MAX_SPEED) {
        final_pwm = LINEAR_MAX_SPEED;
    } else if (final_pwm < -LINEAR_MAX_SPEED) {
        final_pwm = -LINEAR_MAX_SPEED;
    }

    // 8. Actuate Hardware
    if (final_pwm > 0) {
        // Positive output means we need to extend
        Linear_Act_Extend(lin_act, (uint32_t)final_pwm);
        lin_act->state = Linear_State_Extend;
    }
    else if (final_pwm < 0) {
        // Negative output means we need to retract
        Linear_Act_Retract(lin_act, (uint32_t)(-final_pwm));
        lin_act->state = Linear_State_Retract;
    }
    else {
        // Zero output, reached target or control effort is zero
        Linear_Act_Stop(lin_act);
        lin_act->state = Linear_State_Idle;
    }

    // 9. Save states for the next iteration
    lin_act->previous_error = error;
    lin_act->previous_position = lin_act->current_position; // Critical for Derivative on Measurement
}

// Low Level Functions
void Linear_Act_Extend(Linear_HandleTypeDef *lin_act, uint32_t act_speed){
	  __HAL_TIM_SET_COMPARE(lin_act->htim, lin_act->channel_fwd, act_speed);
	  __HAL_TIM_SET_COMPARE(lin_act->htim, lin_act->channel_rev, LINEAR_MIN_SPEED);
}
void Linear_Act_Retract(Linear_HandleTypeDef *lin_act, uint32_t act_speed){
	  __HAL_TIM_SET_COMPARE(lin_act->htim, lin_act->channel_fwd, LINEAR_MIN_SPEED);
	  __HAL_TIM_SET_COMPARE(lin_act->htim, lin_act->channel_rev, act_speed);
}
