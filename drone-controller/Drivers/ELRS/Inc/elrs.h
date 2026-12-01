/**
  ******************************************************************************
  * @file           : elrs.h
  * @brief          : Header file for the ELRS
  * @author					: Nestor Stavrakoudis
  ******************************************************************************
  * Driver function declarations for the ELRS hardware (ESP32S3+Ebyte E28)
  ******************************************************************************
**/

#ifndef ELRS_H
#define ELRS_H

#include <stdint.h>
#include <stdlib.h>
#include "adc.h"
#include "tim.h"
#include "gpio.h"
#include "usart.h"

#define RADIO_INTERFACE &huart3
#define _RADIO_INTERFACE_VAR huart3

/* ELRS boundaries for axes */
#define RADIO_MIN	172
#define RADIO_CENTER	992
#define RADIO_MAX	1811

#define RADIO_SYNC_BYTE	0xEE			// CRSF sync byte (initiates sentence)
#define RADIO_RC_CHANNELS_PACKED_LENGTH 0x1A	// Frame length for RC Channels Packed
#define RADIO_RC_CHANNELS_PACKED_BYTE 0x16	// Identifying byte for RC Channels Packed

/* Roll, pitch and yaw boundaries */
#define ROLL_MAX	20		// degrees
#define PITCH_MAX 20		// degrees
#define YAW_MAX	120		// degrees/sec

typedef struct {
	uint16_t armed;
	uint16_t kill;
	uint16_t pitch;
	uint16_t roll;
	uint16_t yaw;
	uint16_t throttle;
} Radio_Packet_Transmit;

typedef struct {
	uint16_t roll;
	uint16_t pitch;
	uint16_t yaw;
	uint16_t throttle;
	uint8_t armed;
	uint8_t kill;
} AttitudeTypeDef;

extern volatile AttitudeTypeDef attitude;

extern volatile Radio_Packet_Transmit Radio_Data_Transmit;

extern uint8_t Radio_BufferTx[RADIO_RC_CHANNELS_PACKED_LENGTH];

void Radio_Construct_Packet(void);
void Radio_Send_Packet(void);

#endif
