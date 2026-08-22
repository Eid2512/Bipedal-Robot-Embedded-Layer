/*
 * board2_comm.c
 *
 *  Created on: Jul 1, 2026
 *      Author: Eid
 */




#include "board2_comm.h"
#include <string.h>

static UART_HandleTypeDef *commUart;

static uint8_t rxBuffer[LEG_RX_BUFFER_SIZE];

static GatewayCommandPacket_t commandPacket;
static LegFeedbackPacket_t feedbackPacket;

static volatile uint8_t commandReady = 0;
static volatile uint8_t txBusy = 0;

volatile uint32_t txCounter = 0;
volatile uint32_t rxCounter = 0;
volatile uint32_t errorCounter = 0;


/**************** CHANGE ONLY THIS ****************/

#define LEG_BOARD_ID RIGHT_LEG_ID

/*************************************************/


void LegComm_Init(
            UART_HandleTypeDef *huart)
{
    commUart = huart;

    HAL_UARTEx_ReceiveToIdle_DMA(
                commUart,
                rxBuffer,
                LEG_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                commUart->hdmarx,
                DMA_IT_HT);
}


uint8_t LegComm_CommandAvailable(void)
{
    return commandReady;
}


void LegComm_GetCommand(
                GatewayCommandPacket_t *cmd)
{
    memcpy(cmd,
           &commandPacket,
           sizeof(GatewayCommandPacket_t));

    commandReady = 0;
}


HAL_StatusTypeDef LegComm_SendFeedback(
                int16_t lin1,
                int16_t lin2,
                int16_t lin3,
                int16_t rmd)
{
    if(txBusy)
        return HAL_BUSY;

    feedbackPacket.start = PACKET_START_BYTE;
    feedbackPacket.board_id = LEG_BOARD_ID;

    feedbackPacket.lin1_actual = lin1;
    feedbackPacket.lin2_actual = lin2;
    feedbackPacket.lin3_actual = lin3;

    feedbackPacket.rmd_actual = rmd;


    feedbackPacket.end = PACKET_END_BYTE;

    HAL_StatusTypeDef status;

    status = HAL_UART_Transmit_DMA(
                    commUart,
                    (uint8_t*)&feedbackPacket,
                    sizeof(LegFeedbackPacket_t));

    if(status == HAL_OK)
    {
        txBusy = 1;
        txCounter++;
    }

    return status;
}


void LegComm_RxCallback(
                UART_HandleTypeDef *huart,
                uint16_t Size)
{
    if(huart != commUart)
        return;

    if(Size == sizeof(GatewayCommandPacket_t))
    {
        memcpy(&commandPacket,
               rxBuffer,
               sizeof(GatewayCommandPacket_t));

        if(commandPacket.start == PACKET_START_BYTE &&
           commandPacket.end   == PACKET_END_BYTE &&
           commandPacket.board_id == LEG_BOARD_ID)
        {
            commandReady = 1;
            rxCounter++;
        }
    }

    HAL_UARTEx_ReceiveToIdle_DMA(
                commUart,
                rxBuffer,
                LEG_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                commUart->hdmarx,
                DMA_IT_HT);
}


void LegComm_TxCallback(
                UART_HandleTypeDef *huart)
{
    if(huart == commUart)
        txBusy = 0;
}


void LegComm_ErrorCallback(
                UART_HandleTypeDef *huart)
{
    if(huart != commUart)
        return;

    errorCounter++;
    txBusy = 0;

    __HAL_UART_CLEAR_OREFLAG(huart);

    HAL_UARTEx_ReceiveToIdle_DMA(
                commUart,
                rxBuffer,
                LEG_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                commUart->hdmarx,
                DMA_IT_HT);
}
