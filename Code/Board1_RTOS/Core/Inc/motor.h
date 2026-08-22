/*
 * motor.h
 *
 *  Created on: Apr 23, 2026
 *      Author: Eid
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

/* ===================== Libraries Include ==========================*/
#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>

/* ===================== PID Commands ===================== */
#define CMD_READ_PID                     0x30
#define CMD_WRITE_PID_RAM                0x31
#define CMD_WRITE_PID_ROM                0x32

/* ===================== Acceleration ===================== */
#define CMD_READ_ACCELERATION            0x42
#define CMD_WRITE_ACCELERATION           0x43

/* ===================== Encoder Commands ===================== */
#define CMD_READ_MULTI_TURN_POS          0x60
#define CMD_READ_MULTI_TURN_ORIG         0x61
#define CMD_READ_MULTI_TURN_OFFSET       0x62
#define CMD_WRITE_MULTI_TURN_ZERO_ROM    0x63
#define CMD_WRITE_CURRENT_POS_ZERO_ROM   0x64

/* ===================== Angle / Encoder ===================== */
#define CMD_READ_SINGLE_TURN_ENCODER     0x90
#define CMD_READ_MULTI_TURN_ANGLE        0x92
#define CMD_READ_SINGLE_TURN_ANGLE       0x94

/* ===================== Motor Status ===================== */
#define CMD_READ_STATUS_1                0x9A
#define CMD_READ_STATUS_2                0x9C
#define CMD_READ_STATUS_3                0x9D

/* ===================== Motor Control ===================== */
#define CMD_MOTOR_SHUTDOWN               0x80
#define CMD_MOTOR_STOP                   0x81

#define CMD_TORQUE_CONTROL              0xA1
#define CMD_SPEED_CONTROL               0xA2
#define CMD_POSITION_ABSOLUTE           0xA4
#define CMD_POSITION_SINGLE_TURN        0xA6
#define CMD_POSITION_INCREMENTAL        0xA8

/* ===================== System Commands ===================== */
#define CMD_GET_OPERATING_MODE          0x70
#define CMD_SYSTEM_RESET                0x76
#define CMD_BRAKE_RELEASE               0x77
#define CMD_BRAKE_LOCK                  0x78

/* ===================== System Info ===================== */
#define CMD_READ_RUNTIME                0xB1
#define CMD_READ_SOFTWARE_VERSION       0xB2
#define CMD_SET_COMM_TIMEOUT            0xB3
#define CMD_SET_BAUDRATE                0xB4
#define CMD_READ_MOTOR_MODEL            0xB5
#define CMD_ACTIVE_REPLY                0xB6

/* ===================== Function Control ===================== */
#define CMD_FUNCTION_CONTROL            0x20

/* ===================== RS485 Special ===================== */
#define CMD_RS485_MULTI_MOTOR_BASE      0xCD    // (0xCD + command)
#define CMD_RS485_ID_SETTING            0x79


/* ================== RS485 Frame Header ======================= */
#define MOTOR_FRAME_HEADER     0x3E
#define DATA_LENGTH			   0x08
#define BUS_LENGTH			   13

/* ================== MOTOR CONFIGURATION ====================*/
#define MOTOR_PORT				GPIOA
#define MOTOR_PIN				GPIO_PIN_10
#define MOTOR_ID				0x01
#define MOTOR_MAX_SPEED			5


/* =============== Driver Structure =================== */
typedef struct {
    UART_HandleTypeDef *huart;   // UART Handle (&huart3)
    GPIO_TypeDef *de_port;       // RS485 DE/RE Pin Port
    uint16_t de_pin;             // RS485 DE/RE Pin Number
    uint8_t motor_id;            // Default Motor ID (0x01)

    // DMA Requires persistent buffers (not local buffers)
    uint8_t tx_buffer[BUS_LENGTH];
    uint8_t rx_buffer[BUS_LENGTH];


    // State Flags
    volatile uint8_t tx_busy;    // 1 = DMA is currently transmitting
    volatile uint8_t rx_ready;   // 1 = New reply received from motor
    uint32_t timeout;
    uint32_t last_tx_time;

    // Motor State
    int16_t current_temperature;
    int16_t current_torque;
    int16_t current_speed;
    int32_t current_position;

    // Motor Calibration
    int32_t software_zero_offset;
    uint8_t is_calibrated;

} MOTOR_HandleTypeDef;


/* ================ Initialization Functions =================*/
uint16_t MOTOR_CalculateCRC16(uint8_t *data, uint16_t len);
void MOTOR_Init(MOTOR_HandleTypeDef *hmotor,UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin, uint8_t motor_id);
HAL_StatusTypeDef MOTOR_SendCommand(MOTOR_HandleTypeDef *hmotor, uint8_t cmd, uint8_t *data_payload);
void MOTOR_Recovery(MOTOR_HandleTypeDef *hmotor);

/* =============== DMA Hardware Callbacks =================*/
void MOTOR_TxCpltHandler(MOTOR_HandleTypeDef *hmotor);
void MOTOR_RxCpltHandler(MOTOR_HandleTypeDef *hmotor);

/* ============== MOTOR FUNCTIONS ===================*/

HAL_StatusTypeDef MOTOR_SetAbsPosition(MOTOR_HandleTypeDef *hmotor, int32_t angle, int32_t max_speed);
HAL_StatusTypeDef MOTOR_SetIncPosition(MOTOR_HandleTypeDef *hmotor, int32_t angle, int32_t max_speed);
HAL_StatusTypeDef MOTOR_Stop(MOTOR_HandleTypeDef *hmotor);
HAL_StatusTypeDef MOTOR_SetTorque(MOTOR_HandleTypeDef *hmotor, int32_t torque_current);
HAL_StatusTypeDef MOTOR_SetSpeed(MOTOR_HandleTypeDef *hmotor, int32_t motor_speed);
HAL_StatusTypeDef MOTOR_Calibrate_Offset(MOTOR_HandleTypeDef *hmotor);

extern void Debug_Print(const char *fmt, ...);


#endif /* INC_MOTOR_H_ */
