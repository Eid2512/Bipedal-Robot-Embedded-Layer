/*
 * gateway_jetson_comm.h
 *
 *  Created on: Jul 4, 2026
 *      Author: Eid
 */

#ifndef INC_GATEWAY_JETSON_COMM_H_
#define INC_GATEWAY_JETSON_COMM_H_


#include "main.h"
#include "gateway_jetson_protocol.h"

/* Ensure buffer is larger than GatewayCommandPacket_t to handle idle line clearing */
#define GATEWAY_RX_BUFFER_SIZE    128

void GatewayComm_Init(void);

HAL_StatusTypeDef GatewayComm_SendFeedback(
                                    float *lin_actual,
                                    float *rmd_actual,
                                    float roll,
                                    float pitch,
                                    float roll_rate,
                                    float pitch_rate,
                                    float yaw);

uint8_t GatewayComm_CommandAvailable(void);

void GatewayComm_GetCommand(
                            GatewayCommandPacket_t *command);

void GatewayComm_RxCallback(
                            UART_HandleTypeDef *huart,
                            uint16_t Size);

void GatewayComm_TxCallback(
                            UART_HandleTypeDef *huart);

void GatewayComm_ErrorCallback(
                            UART_HandleTypeDef *huart);



#endif /* INC_GATEWAY_JETSON_COMM_H_ */
