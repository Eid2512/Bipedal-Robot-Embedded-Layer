/*
 * gateway_comm.c
 *
 *  Created on: Jul 1, 2026
 *      Author: Eid
 */


#include "gateway_board_comm.h"
#include <string.h>

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;


typedef struct
{
    UART_HandleTypeDef *huart;

    uint8_t rxBuffer[Leg_RX_BUFFER_SIZE];

    BoardCommandPacket_t txPacket;
    LegFeedbackPacket_t feedbackPacket;

    volatile uint8_t txBusy;
    volatile uint8_t feedbackReady;

    volatile uint32_t txCounter;
    volatile uint32_t rxCounter;
    volatile uint32_t errorCounter;

} LegChannel_t;


static LegChannel_t leftLeg;
static LegChannel_t rightLeg;


static LegChannel_t* GetLeg(LegID_t leg)
{
    if(leg == LEG_LEFT)
        return &leftLeg;

    return &rightLeg;
}


void BoardComm_Init(void)
{
    leftLeg.huart = &huart1;
    rightLeg.huart = &huart3;

    HAL_UARTEx_ReceiveToIdle_DMA(
            leftLeg.huart,
            leftLeg.rxBuffer,
            Leg_RX_BUFFER_SIZE);

    HAL_UARTEx_ReceiveToIdle_DMA(
            rightLeg.huart,
            rightLeg.rxBuffer,
            Leg_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
            leftLeg.huart->hdmarx,
            DMA_IT_HT);

    __HAL_DMA_DISABLE_IT(
            rightLeg.huart->hdmarx,
            DMA_IT_HT);
}


HAL_StatusTypeDef BoardComm_SendCommand(
                                    LegID_t leg,
                                    int16_t lin1,
                                    int16_t lin2,
                                    int16_t lin3,
                                    int16_t rmd)
{
    LegChannel_t *channel = GetLeg(leg);

    if(channel->txBusy)
        return HAL_BUSY;

    channel->txPacket.start = PACKET_START_BYTE;

    if(leg == LEG_LEFT)
        channel->txPacket.board_id = LEFT_LEG_ID;
    else
        channel->txPacket.board_id = RIGHT_LEG_ID;

    channel->txPacket.lin1_ref = lin1;
    channel->txPacket.lin2_ref = lin2;
    channel->txPacket.lin3_ref = lin3;
    channel->txPacket.rmd_ref  = rmd;

    channel->txPacket.end = PACKET_END_BYTE;

    HAL_StatusTypeDef status;

    status = HAL_UART_Transmit_DMA(
                    channel->huart,
                    (uint8_t*)&channel->txPacket,
                    sizeof(BoardCommandPacket_t));

    if(status == HAL_OK)
    {
        channel->txBusy = 1;
        channel->txCounter++;
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    }

    return status;
}


uint8_t BoardComm_FeedbackAvailable(
                                    LegID_t leg)
{
    return GetLeg(leg)->feedbackReady;
}


void BoardComm_GetFeedback(
                            LegID_t leg,
                            LegFeedbackPacket_t *feedback)
{
    LegChannel_t *channel = GetLeg(leg);

    memcpy(feedback,
           &channel->feedbackPacket,
           sizeof(LegFeedbackPacket_t));

    channel->feedbackReady = 0;
}


void BoardComm_RxCallback(
                        UART_HandleTypeDef *huart,
                        uint16_t Size)
{
    LegChannel_t *channel = NULL;

    if(huart == leftLeg.huart)
        channel = &leftLeg;

    else if(huart == rightLeg.huart)
        channel = &rightLeg;

    if(channel == NULL)
        return;

    if(Size == sizeof(LegFeedbackPacket_t))
    {
        memcpy(&channel->feedbackPacket,
               channel->rxBuffer,
               sizeof(LegFeedbackPacket_t));

        if(channel->feedbackPacket.start == PACKET_START_BYTE &&
           channel->feedbackPacket.end   == PACKET_END_BYTE)
        {
            channel->feedbackReady = 1;
            channel->rxCounter++;

            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        }
    }

    HAL_UARTEx_ReceiveToIdle_DMA(
                channel->huart,
                channel->rxBuffer,
                Leg_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                channel->huart->hdmarx,
                DMA_IT_HT);
}


void BoardComm_TxCallback(
                        UART_HandleTypeDef *huart)
{
    if(huart == leftLeg.huart)
        leftLeg.txBusy = 0;

    else if(huart == rightLeg.huart)
        rightLeg.txBusy = 0;
}


void BoardComm_ErrorCallback(
                        UART_HandleTypeDef *huart)
{
    LegChannel_t *channel = NULL;

    if(huart == leftLeg.huart)
        channel = &leftLeg;

    else if(huart == rightLeg.huart)
        channel = &rightLeg;

    if(channel == NULL)
        return;

    channel->errorCounter++;
    channel->txBusy = 0;

    __HAL_UART_CLEAR_OREFLAG(huart);

    HAL_UARTEx_ReceiveToIdle_DMA(
                channel->huart,
                channel->rxBuffer,
                Leg_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                channel->huart->hdmarx,
                DMA_IT_HT);
}
