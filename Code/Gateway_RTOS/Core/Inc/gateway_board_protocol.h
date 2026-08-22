/*
 * gateway_protocol.h
 *
 *  Created on: Jul 1, 2026
 *      Author: Eid
 */

#ifndef INC_GATEWAY_BOARD_PROTOCOL_H_
#define INC_GATEWAY_BOARD_PROTOCOL_H_

#include "stdint.h"

#define PACKET_START_BYTE     0xAA
#define PACKET_END_BYTE       0x55

#define LEFT_LEG_ID           0x01
#define RIGHT_LEG_ID          0x02

typedef struct __attribute__((packed))
{
    uint8_t start;
    uint8_t board_id;

    int16_t lin1_ref;
    int16_t lin2_ref;
    int16_t lin3_ref;

    int16_t rmd_ref;

    uint8_t end;

} BoardCommandPacket_t;


typedef struct __attribute__((packed))
{
    uint8_t start;
    uint8_t board_id;

    int16_t lin1_actual;
    int16_t lin2_actual;
    int16_t lin3_actual;

    int16_t rmd_actual;

    uint16_t kp;
    uint16_t kd;

    uint8_t end;

} LegFeedbackPacket_t;


#endif /* INC_GATEWAY_BOARD_PROTOCOL_H_ */
