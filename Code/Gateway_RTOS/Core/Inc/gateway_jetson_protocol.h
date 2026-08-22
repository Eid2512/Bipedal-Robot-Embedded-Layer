/*
 * gateway_jetson_protocl.h
 *
 *  Created on: Jul 4, 2026
 *      Author: Eid
 */

#ifndef INC_GATEWAY_JETSON_PROTOCOL_H_
#define INC_GATEWAY_JETSON_PROTOCOL_H_

#include <stdint.h>

#define PACKET_START_BYTE_1   0xAA
#define PACKET_START_BYTE_2   0x55

/* Data received from Jetson (Command Payload) */
typedef struct __attribute__((packed))
{
    uint8_t start1;
    uint8_t start2;

    float lin_ref[6];       // 3 per leg
    float rmd_ref[2];       // 1 per leg
    float servo_ref[3];     // Upper body

    int8_t dc_motor_1;      // Direction/speed
    int8_t dc_motor_2;      // Direction/speed

} GatewayCommandPacket_t;

/* Data transmitted to Jetson (Feedback Payload) */
typedef struct __attribute__((packed))
{
    uint8_t start1;
    uint8_t start2;

    float lin_actual[6];
    float rmd_actual[2];

    float imu_roll;
    float imu_pitch;
    float imu_roll_rate;
    float imu_pitch_rate;

    float imu_yaw;

} GatewayFeedbackPacket_t;



#endif /* INC_GATEWAY_JETSON_PROTOCOL_H_ */
