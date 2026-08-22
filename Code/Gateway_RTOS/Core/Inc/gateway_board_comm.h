/*
 * Leg_comm.h
 *
 *  Created on: Jul 1, 2026
 *      Author: Eid
 */

#ifndef INC_Gateway_BOARD_COMM_H_
#define INC_Gateway_BOARD_COMM_H_

#include "main.h"
#include "gateway_board_protocol.h"

#define Leg_RX_BUFFER_SIZE    64

typedef enum
{
    LEG_LEFT = 0,
    LEG_RIGHT

}LegID_t;


void BoardComm_Init(void);

HAL_StatusTypeDef BoardComm_SendCommand(
                                    LegID_t leg,
                                    int16_t lin1,
                                    int16_t lin2,
                                    int16_t lin3,
                                    int16_t rmd);

uint8_t BoardComm_FeedbackAvailable(
                                    LegID_t leg);

void BoardComm_GetFeedback(
                            LegID_t leg,
                            LegFeedbackPacket_t *feedback);

void BoardComm_RxCallback(
                            UART_HandleTypeDef *huart,
                            uint16_t Size);

void BoardComm_TxCallback(
                            UART_HandleTypeDef *huart);

void BoardComm_ErrorCallback(
                            UART_HandleTypeDef *huart);


#endif /* INC_Leg_BOARD_COMM_H_ */
