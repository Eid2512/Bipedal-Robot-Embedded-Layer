/*
 * motor.c
 *
 *  Created on: Apr 23, 2026
 *      Author: Eid
 */
#include "motor.h"
#include <string.h>

uint16_t MOTOR_CalculateCRC16(uint8_t *data, uint16_t len){
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)data[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) { crc >>= 1; crc ^= 0xA001; }
            else { crc >>= 1; }
        }
    }
    return crc;
}
void MOTOR_Init(MOTOR_HandleTypeDef *hmotor, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin, uint8_t motor_id){
	hmotor->tx_busy = 0;
	hmotor->rx_ready = 0;
	hmotor->huart = huart;
	hmotor->de_port = de_port;
	hmotor->de_pin = de_pin;
	hmotor->motor_id = motor_id;
	hmotor->timeout = 15 + (BUS_LENGTH * 10 * 1000) / 115200;
	hmotor->last_tx_time = 0;

	// Ensuring the motor is in the receive mode (DE/RE is LOW)
	HAL_GPIO_WritePin(hmotor->de_port, hmotor->de_pin, GPIO_PIN_RESET);
}

HAL_StatusTypeDef MOTOR_SendCommand(MOTOR_HandleTypeDef *hmotor, uint8_t cmd, uint8_t *data_payload){

	// If DMA is already busy sending, reject the new command to prevent buffer corruption
	if(hmotor->tx_busy){
		return HAL_BUSY;
	}

	hmotor->tx_busy = 1;
	hmotor->rx_ready = 0;

	hmotor->tx_buffer[0] = MOTOR_FRAME_HEADER;
	hmotor->tx_buffer[1] = hmotor->motor_id;
	hmotor->tx_buffer[2] = DATA_LENGTH;
	hmotor->tx_buffer[3] = cmd;

	// Loading the 7-byte payload , 1 byte was for the cmd
	if(data_payload != NULL){
		for(uint8_t i=0; i < DATA_LENGTH-1 ; i++){
			hmotor->tx_buffer[4+i] = data_payload[i];
		}
	}
	else{
		memset(&hmotor->tx_buffer[4],0,DATA_LENGTH-1);
	}

	// Calculating CRC on first 11 bytes
	uint16_t crc = MOTOR_CalculateCRC16(hmotor->tx_buffer, 11);
	hmotor->tx_buffer[11] = (uint8_t)(crc & 0xFF);
	hmotor->tx_buffer[12] = (uint8_t)((crc >> 8) & 0xFF);


	// Making the motor is in the transmit mode (DE/RE is HIGH)
	HAL_GPIO_WritePin(hmotor->de_port, hmotor->de_pin, GPIO_PIN_SET);

	// Record time for recovery
	hmotor->last_tx_time = HAL_GetTick();



	// DMA to transmit the 13 byte
	HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(hmotor->huart, hmotor->tx_buffer, BUS_LENGTH);

	if(status != HAL_OK){
		hmotor->tx_busy = 0;
	}

	return status;

}

void MOTOR_TxCpltHandler(MOTOR_HandleTypeDef *hmotor){

	// Make the bus in Receive mode (DE/RE pin LOW)
	HAL_GPIO_WritePin(hmotor->de_port, hmotor->de_pin, GPIO_PIN_RESET);

	HAL_UART_AbortReceive(hmotor->huart);
	HAL_UART_Receive_DMA(hmotor->huart, hmotor->rx_buffer, BUS_LENGTH);


}
void MOTOR_RxCpltHandler(MOTOR_HandleTypeDef *hmotor){

	// Communication finished
	hmotor->tx_busy = 0;

	// Checking if the reply Header frame and CRC are correct
	if(hmotor->rx_buffer[0] == MOTOR_FRAME_HEADER){
		uint16_t calc_crc = MOTOR_CalculateCRC16(hmotor->rx_buffer, 11);
		uint16_t recv_crc = hmotor->rx_buffer[11] | (hmotor->rx_buffer[12] << 8);

		if(calc_crc == recv_crc){


			hmotor->rx_ready = 1;

			// --- CHECK WHICH COMMAND THE MOTOR IS REPLYING TO ---
			uint8_t reply_cmd = hmotor->rx_buffer[3];

			if (reply_cmd == CMD_READ_MULTI_TURN_ANGLE) {
			    // --- PARSE CALIBRATION REPLY (0x92) ---
			    // In a 13-byte RS485 frame, D4 to D7 (bytes 7, 8, 9, 10) hold the 32-bit angle
			    hmotor->software_zero_offset = (int32_t)(
			        hmotor->rx_buffer[7] |
			        (hmotor->rx_buffer[8] << 8) |
			        (hmotor->rx_buffer[9] << 16) |
			        (hmotor->rx_buffer[10] << 24)
			    );

			    hmotor->is_calibrated = 1;


			} else {
			    // --- PARSE NORMAL STATUS REPLY (e.g. 0x9C, 0xA4) ---
			    hmotor->current_temperature = (int8_t)hmotor->rx_buffer[4];

			    hmotor->current_torque = (int16_t)(
			        hmotor->rx_buffer[5] |
			        (hmotor->rx_buffer[6] << 8)
			    );

			    hmotor->current_speed = (int16_t)(
			        hmotor->rx_buffer[7] |
			        (hmotor->rx_buffer[8] << 8)
			    );

			    hmotor->current_position = (int16_t)(
			        hmotor->rx_buffer[9] |
			        (hmotor->rx_buffer[10] << 8)
			    );


			}

		}

	}


}
/*
void MOTOR_RxCpltHandler(MOTOR_HandleTypeDef *hmotor){

	// Communication finished
	hmotor->tx_busy = 0;

	// Checking if the reply Header frame and CRC are correct
	if(hmotor->rx_buffer[0] == MOTOR_FRAME_HEADER){
		uint16_t calc_crc = MOTOR_CalculateCRC16(hmotor->rx_buffer, 11);
		uint16_t recv_crc = hmotor->rx_buffer[11] | (hmotor->rx_buffer[12] << 8);

		if(calc_crc == recv_crc){

			Debug_Print("CRC OK\r\n");

			hmotor->rx_ready = 1;

			// Extracting Position from the REPLY MESSAGE
			hmotor->current_temperature = (int8_t)hmotor->rx_buffer[4];

			hmotor->current_torque = (int16_t)(
			    hmotor->rx_buffer[5] |
			    (hmotor->rx_buffer[6] << 8)
			);

			hmotor->current_speed = (int16_t)(
			    hmotor->rx_buffer[7] |
			    (hmotor->rx_buffer[8] << 8)
			);

			hmotor->current_position = (int16_t)(
			    hmotor->rx_buffer[9] |
			    (hmotor->rx_buffer[10] << 8)
			);
            Debug_Print("Position: %ld | Speed: %d | Torque: %d\r\n",
                        hmotor->current_position,
                        hmotor->current_speed,
                        hmotor->current_torque);

		}
		else{
			Debug_Print("CRC FAIL\r\n");
		}
	}
	Debug_Print("RX: ");
	for(int i = 0; i < BUS_LENGTH; i++){
	    Debug_Print("%02X ", hmotor->rx_buffer[i]);
	}
	Debug_Print("\r\n");
}
*/
/*
void MOTOR_Recovery(MOTOR_HandleTypeDef *hmotor){

	if(hmotor->tx_busy){
		uint32_t current_tick = HAL_GetTick();

		if((current_tick - hmotor->last_tx_time) > hmotor->timeout){

			Debug_Print("TIMEOUT!\r\n");
			// ABORT UART
			HAL_UART_Abort(hmotor->huart);

			// RESET BUS TO RECEIVE MODE
			HAL_GPIO_WritePin(hmotor->de_port, hmotor->de_pin, GPIO_PIN_RESET);

			// RESET STATES
			hmotor->tx_busy = 0;
			hmotor->rx_ready = 0;
		}

	}
}
*/
void MOTOR_Recovery(MOTOR_HandleTypeDef *hmotor){

	if(hmotor->tx_busy){
		uint32_t current_tick = HAL_GetTick();

		if((current_tick - hmotor->last_tx_time) > hmotor->timeout){



			// ABORT UART
			HAL_UART_Abort(hmotor->huart);

			// RESET BUS TO RECEIVE MODE
			HAL_GPIO_WritePin(hmotor->de_port, hmotor->de_pin, GPIO_PIN_RESET);

			// RESET STATES
			hmotor->tx_busy = 0;
			hmotor->rx_ready = 0;
		}
	}
}

HAL_StatusTypeDef MOTOR_SetAbsPosition(MOTOR_HandleTypeDef *hmotor, int32_t angle, int32_t max_speed){
	if(hmotor == NULL){
		return HAL_ERROR;
	}

	if(hmotor->is_calibrated == 0){
		return HAL_ERROR;
	}

	int32_t target_angle = (int32_t)(angle * 100) + hmotor->software_zero_offset;

	// NULL @ DATA FIELD DEFINITION
	uint8_t payload[7] = {0};

	// SPEED @ DATA FIELD DEFINITION
	payload[1] = (uint8_t)(max_speed & 0xFF);
	payload[2] = (uint8_t)((max_speed >> 8) & 0xFF);

	// POSITION @ DATA FIELD DEFINITION
	payload[3] = (uint8_t)(target_angle & 0xFF);
	payload[4] = (uint8_t)((target_angle >> 8) & 0xFF);
	payload[5] = (uint8_t)((target_angle >> 16) & 0xFF);
	payload[6] = (uint8_t)((target_angle >> 24) & 0xFF);

	if(hmotor->tx_busy){
		return HAL_BUSY;
	}

	return MOTOR_SendCommand(hmotor, CMD_POSITION_ABSOLUTE, payload);

}

HAL_StatusTypeDef MOTOR_SetIncPosition(MOTOR_HandleTypeDef *hmotor, int32_t angle, int32_t max_speed){
	if(hmotor == NULL){
		return HAL_ERROR;
	}

	// NULL @ DATA FIELD DEFINITION
	uint8_t payload[7] = {0};

	// SPEED @ DATA FIELD DEFINITION
	payload[1] = (uint8_t)(max_speed & 0xFF);
	payload[2] = (uint8_t)((max_speed >> 8) & 0xFF);

	// POSITION @ DATA FIELD DEFINITION
	payload[3] = (uint8_t)(angle & 0xFF);
	payload[4] = (uint8_t)((angle >> 8) & 0xFF);
	payload[5] = (uint8_t)((angle >> 16) & 0xFF);
	payload[6] = (uint8_t)((angle >> 24) & 0xFF);

	if(hmotor->tx_busy){
		return HAL_BUSY;
	}

	return MOTOR_SendCommand(hmotor, CMD_POSITION_INCREMENTAL, payload);

}
HAL_StatusTypeDef MOTOR_Stop(MOTOR_HandleTypeDef *hmotor){
	if(hmotor == NULL){
		return HAL_ERROR;
	}
	return MOTOR_SendCommand(hmotor, CMD_MOTOR_STOP, NULL);
}

HAL_StatusTypeDef MOTOR_SetTorque(MOTOR_HandleTypeDef *hmotor, int32_t torque_current){
	if(hmotor == NULL){
		return HAL_ERROR;
	}

	// NULL @ DATA FIELD DEFINITION
	uint8_t t_payload[7] = {0};
	t_payload[1] = 0x00;
	t_payload[2] = 0x00;

	// TORQUE CURRENT @ DATA FIELD
	t_payload[3] = (uint8_t)(torque_current & 0xFF);
	t_payload[4] = (uint8_t)((torque_current >> 8) & 0xFF);

	// NULL @ DATA FIELD
	t_payload[5] = 0x00;
	t_payload[6] = 0x00;

	if(hmotor->tx_busy){
		return HAL_BUSY;
	}

	return MOTOR_SendCommand(hmotor, CMD_TORQUE_CONTROL , t_payload);
}

HAL_StatusTypeDef MOTOR_SetSpeed(MOTOR_HandleTypeDef *hmotor, int32_t motor_speed){
	if(hmotor == NULL){
		return HAL_ERROR;
	}

	// NULL @ DATA FIELD DEFINITION
	uint8_t s_payload[7] = {0};
	s_payload[1] = 0x00;
	s_payload[2] = 0x00;

	// SPEED @ DATA FIELD
	s_payload[3] = (uint8_t)(motor_speed & 0xFF);
	s_payload[4] = (uint8_t)((motor_speed >> 8) & 0xFF);
	s_payload[5] = (uint8_t)((motor_speed >> 16) & 0xFF);
	s_payload[6] = (uint8_t)((motor_speed >> 24) & 0xFF);

	if(hmotor->tx_busy){
		return HAL_BUSY;
	}

	return MOTOR_SendCommand(hmotor, CMD_SPEED_CONTROL , s_payload);
}

HAL_StatusTypeDef MOTOR_Calibrate_Offset(MOTOR_HandleTypeDef *hmotor){
	if(hmotor == NULL){
		return HAL_ERROR;
	}

	if(hmotor->tx_busy){
			return HAL_BUSY;
		}

	return MOTOR_SendCommand(hmotor, CMD_READ_MULTI_TURN_ANGLE, NULL);
}
