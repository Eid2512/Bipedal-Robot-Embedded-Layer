/*
 * gateway_jetson_comm.c
 *
 *  Created on: Jul 4, 2026
 *      Author: Eid
 */



#include "gateway_jetson_comm.h"
#include <string.h>

/*UART2 is used for Jetson as per earlier context */
extern UART_HandleTypeDef huart2;

typedef struct
{
    UART_HandleTypeDef *huart;

    uint8_t rxBuffer[GATEWAY_RX_BUFFER_SIZE];

    GatewayFeedbackPacket_t txPacket;
    GatewayCommandPacket_t commandPacket;

    volatile uint8_t txBusy;
    volatile uint8_t commandReady;

    volatile uint32_t txCounter;
    volatile uint32_t rxCounter;
    volatile uint32_t errorCounter;

} JetsonChannel_t;

static JetsonChannel_t jetsonComm;

#define ACCUMULATOR_SIZE 256
static uint8_t rx_accumulator[ACCUMULATOR_SIZE];
static uint16_t accum_index = 0;

void GatewayComm_Init(void)
{
    jetsonComm.huart = &huart2;
    jetsonComm.txBusy = 0;
    jetsonComm.commandReady = 0;

    HAL_UARTEx_ReceiveToIdle_DMA(
            jetsonComm.huart,
            jetsonComm.rxBuffer,
            GATEWAY_RX_BUFFER_SIZE);

    /* Disable Half Transfer interrupt to reduce CPU load */
    __HAL_DMA_DISABLE_IT(
            jetsonComm.huart->hdmarx,
            DMA_IT_HT);
}

HAL_StatusTypeDef GatewayComm_SendFeedback(
                                    float *lin_actual,
                                    float *rmd_actual,
                                    float roll,
                                    float pitch,
                                    float roll_rate,
                                    float pitch_rate,
                                    float yaw)
{
    if(jetsonComm.txBusy)
        return HAL_BUSY;

    jetsonComm.txPacket.start1 = PACKET_START_BYTE_1;
    jetsonComm.txPacket.start2 = PACKET_START_BYTE_2;

    memcpy(jetsonComm.txPacket.lin_actual, lin_actual, sizeof(float) * 6);
    memcpy(jetsonComm.txPacket.rmd_actual, rmd_actual, sizeof(float) * 2);


    jetsonComm.txPacket.imu_roll       = roll;
    jetsonComm.txPacket.imu_pitch      = pitch;
    jetsonComm.txPacket.imu_roll_rate  = roll_rate;
    jetsonComm.txPacket.imu_pitch_rate = pitch_rate;
    jetsonComm.txPacket.imu_yaw		   = yaw;

    HAL_StatusTypeDef status;

    status = HAL_UART_Transmit_DMA(
                    jetsonComm.huart,
                    (uint8_t*)&jetsonComm.txPacket,
                    sizeof(GatewayFeedbackPacket_t));

    if(status == HAL_OK)
    {
        jetsonComm.txBusy = 1;
        jetsonComm.txCounter++;
    }

    return status;
}

uint8_t GatewayComm_CommandAvailable(void)
{
    return jetsonComm.commandReady;
}

void GatewayComm_GetCommand(GatewayCommandPacket_t *command)
{
    // FIX 2: Race Condition Protection.
    // Temporarily disable global interrupts. This guarantees the RX DMA
    // cannot overwrite 'commandPacket' while we are in the middle of copying it!
    __disable_irq();

    memcpy(command, &jetsonComm.commandPacket, sizeof(GatewayCommandPacket_t));
    jetsonComm.commandReady = 0;

    // Immediately re-enable interrupts once the copy is safely finished.
    __enable_irq();
}

/* Must be called from HAL_UARTEx_RxEventCallback, NOT standard RxCpltCallback */
void GatewayComm_RxCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart != jetsonComm.huart) return;

    // 1. Append new fragmented bytes into our accumulator vault
    if (accum_index + Size <= ACCUMULATOR_SIZE) {
        memcpy(&rx_accumulator[accum_index], jetsonComm.rxBuffer, Size);
        accum_index += Size;
    } else {
        // If we overflow the vault due to severe noise, flush it and start over
        accum_index = 0;
    }

    // 2. Scan the vault for full packets
    while (accum_index >= sizeof(GatewayCommandPacket_t)) {

        uint16_t header_pos = 0xFFFF; // 0xFFFF means "Not Found"

        // Look for the 0xAA 0x55 start bytes
        for (uint16_t i = 0; i < accum_index - 1; i++) {
            if (rx_accumulator[i] == PACKET_START_BYTE_1 && rx_accumulator[i+1] == PACKET_START_BYTE_2) {
                header_pos = i;
                break;
            }
        }

        if (header_pos != 0xFFFF) {
            // We found a header! Do we have enough bytes after it to form a full packet?
            if (accum_index - header_pos >= sizeof(GatewayCommandPacket_t)) {

                // BOOM! We have a perfect, fully stitched packet. Extract it!
                memcpy(&jetsonComm.commandPacket, &rx_accumulator[header_pos], sizeof(GatewayCommandPacket_t));
                jetsonComm.commandReady = 1;
                jetsonComm.rxCounter++;

                // Shift the remaining data in the vault left to clear out the processed packet
                uint16_t consumed_bytes = header_pos + sizeof(GatewayCommandPacket_t);
                accum_index -= consumed_bytes;
                if (accum_index > 0) {
                    memmove(rx_accumulator, &rx_accumulator[consumed_bytes], accum_index);
                }
            } else {
                // We found the header, but the rest of the packet hasn't arrived via USB yet.
                // Break the loop and wait for the next interrupt to bring the rest!
                break;
            }
        } else {
            // No header found at all in the vault.
            // Keep the very last byte just in case it is half a header (0xAA), otherwise flush.
            if (rx_accumulator[accum_index - 1] == PACKET_START_BYTE_1) {
                rx_accumulator[0] = PACKET_START_BYTE_1;
                accum_index = 1;
            } else {
                accum_index = 0;
            }
            break;
        }
    }

    /* Restart DMA for the next USB fragment */
    HAL_UARTEx_ReceiveToIdle_DMA(
                jetsonComm.huart,
                jetsonComm.rxBuffer,
                GATEWAY_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                jetsonComm.huart->hdmarx,
                DMA_IT_HT);
}

void GatewayComm_TxCallback(
                        UART_HandleTypeDef *huart)
{
    if(huart == jetsonComm.huart)
        jetsonComm.txBusy = 0;
}

/* Must be called from HAL_UART_ErrorCallback */
void GatewayComm_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart != jetsonComm.huart)
        return;

    jetsonComm.errorCounter++;

    // CRITICAL FIX: Release the TX lock so telemetry can resume
    jetsonComm.txBusy = 0;

    // 1. Force abort any crashed DMA streams (Both RX and TX)
    HAL_UART_Abort(huart);

    // 2. Clear all hardware error flags manually
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);

    // 3. Forcefully reboot the DMA listening state
    HAL_UARTEx_ReceiveToIdle_DMA(
                jetsonComm.huart,
                jetsonComm.rxBuffer,
                GATEWAY_RX_BUFFER_SIZE);

    __HAL_DMA_DISABLE_IT(
                jetsonComm.huart->hdmarx,
                DMA_IT_HT);
}
