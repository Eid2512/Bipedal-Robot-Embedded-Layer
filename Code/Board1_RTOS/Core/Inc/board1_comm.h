/*
 * board1_comm.h
 *
 *  Created on: Jul 1, 2026
 *      Author: Eid
 */

#ifndef INC_BOARD1_COMM_H_
#define INC_BOARD1_COMM_H_



#include "main.h"
#include "gateway_protocol.h"

#define LEG_RX_BUFFER_SIZE 64

void LegComm_Init(
            UART_HandleTypeDef *huart);

uint8_t LegComm_CommandAvailable(void);

void LegComm_GetCommand(
                GatewayCommandPacket_t *cmd);

HAL_StatusTypeDef LegComm_SendFeedback(
                int16_t lin1,
                int16_t lin2,
                int16_t lin3,
                int16_t rmd);

void LegComm_RxCallback(
                UART_HandleTypeDef *huart,
                uint16_t Size);

void LegComm_TxCallback(
                UART_HandleTypeDef *huart);

void LegComm_ErrorCallback(
                UART_HandleTypeDef *huart);


#endif /* INC_BOARD1_COMM_H_ */
