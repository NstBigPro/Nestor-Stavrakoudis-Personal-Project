/**
  ******************************************************************************
  * @file           : elrs.c
  * @brief          : Driver file for the ELRS interface
  * @author					: Nestor Stavrakoudis
  ******************************************************************************
  * Driver functions for the ELRS hardware (ESP32S3+Ebyte E28)
  ******************************************************************************
**/

#include "stick.h"
#include "elrs.h"
#include "gpio.h"

/* Extern variable declarations */


volatile Radio_Packet_Transmit Radio_Data_Transmit;
uint8_t Radio_BufferTx[RADIO_RC_CHANNELS_PACKED_LENGTH];
volatile AttitudeTypeDef attitude;

void Radio_Construct_Packet(void){
	Radio_BufferTx[0] = RADIO_SYNC_BYTE;
	Radio_BufferTx[1] = RADIO_RC_CHANNELS_PACKED_LENGTH - 2;
	Radio_BufferTx[2] = RADIO_RC_CHANNELS_PACKED_BYTE;

	attitude.roll = Right_Stick_Buf[ROLL_RANK];
	attitude.pitch = Right_Stick_Buf[PITCH_RANK];
	attitude.throttle = Left_Stick_Buf[THROTTLE_RANK];
	attitude.yaw = Left_Stick_Buf[YAW_RANK];
	if(abs(attitude.roll - UINT16_MAX/2) > DEADBAND){
		Radio_Data_Transmit.roll = (uint16_t) (
				((float) attitude.roll / (float) UINT16_MAX) * (RADIO_MAX-RADIO_MIN) + RADIO_MIN
		);
	} else Radio_Data_Transmit.roll = RADIO_CENTER;

	if(abs(attitude.pitch - UINT16_MAX/2) > DEADBAND){
		Radio_Data_Transmit.pitch = (uint16_t) (
				((float) attitude.pitch / (float) UINT16_MAX) * (RADIO_MAX-RADIO_MIN) + RADIO_MIN
		);
	} else Radio_Data_Transmit.pitch = RADIO_CENTER;

	if(abs(attitude.throttle - UINT16_MAX/2) > DEADBAND){
		Radio_Data_Transmit.throttle = (uint16_t) (
				((float) attitude.throttle / (float) UINT16_MAX) * (RADIO_MAX-RADIO_MIN) + RADIO_MIN
		);
	} else Radio_Data_Transmit.throttle = RADIO_CENTER;

	if(abs(attitude.yaw - UINT16_MAX/2) > DEADBAND){
		Radio_Data_Transmit.yaw = (uint16_t) (
				((float) attitude.yaw / (float) UINT16_MAX) * (RADIO_MAX-RADIO_MIN) + RADIO_MIN
		);
	} else Radio_Data_Transmit.yaw = RADIO_CENTER;

	if(attitude.armed) Radio_Data_Transmit.armed = RADIO_MAX;
	else Radio_Data_Transmit.armed = RADIO_MIN;

	if(attitude.kill) Radio_Data_Transmit.kill = RADIO_MAX;
	else Radio_Data_Transmit.kill = RADIO_MIN;

	Radio_Data_Transmit.roll &= 0x07FF;
	Radio_Data_Transmit.pitch &= 0x07FF;
	Radio_Data_Transmit.throttle &= 0x07FF;
	Radio_Data_Transmit.yaw &= 0x07FF;
	Radio_Data_Transmit.armed &= 0x07FF;
	Radio_Data_Transmit.kill &= 0x07FF;

	Radio_BufferTx[0] = RADIO_SYNC_BYTE;
	Radio_BufferTx[1] = RADIO_RC_CHANNELS_PACKED_LENGTH - 2;
	Radio_BufferTx[2] = RADIO_RC_CHANNELS_PACKED_BYTE;

	Radio_BufferTx[3] = (uint8_t) Radio_Data_Transmit.roll;
	Radio_BufferTx[4] = (uint8_t) (Radio_Data_Transmit.roll >> 8 | Radio_Data_Transmit.pitch << 3);
	Radio_BufferTx[5] = (uint8_t) (Radio_Data_Transmit.pitch >> 5 | Radio_Data_Transmit.throttle << 6);
	Radio_BufferTx[6] = (uint8_t) (Radio_Data_Transmit.throttle >> 2);
	Radio_BufferTx[7] = (uint8_t) (Radio_Data_Transmit.throttle >> 10 | Radio_Data_Transmit.yaw << 1);
	Radio_BufferTx[8] = (uint8_t) (Radio_Data_Transmit.yaw >> 7 | Radio_Data_Transmit.armed << 4);
	Radio_BufferTx[9] = (uint8_t) (Radio_Data_Transmit.armed >> 4 | Radio_Data_Transmit.kill << 7);
	Radio_BufferTx[10] = (uint8_t) (Radio_Data_Transmit.kill >> 1);
	Radio_BufferTx[11] = (uint8_t) (Radio_Data_Transmit.kill >> 9);

	uint16_t crc_calculated = 0;
  for (uint16_t sentence_pos = 2; sentence_pos < RADIO_RC_CHANNELS_PACKED_LENGTH-1; sentence_pos++) { // Calculate the crc_calculated8 checksum
      crc_calculated ^= Radio_BufferTx[sentence_pos];
      for (int i = 0; i < 8; i++)
          crc_calculated = (crc_calculated & 0x80) ? (crc_calculated << 1) ^ 0xD5 : (crc_calculated << 1);
  }
  Radio_BufferTx[RADIO_RC_CHANNELS_PACKED_LENGTH-1] = crc_calculated;
}

void Radio_Send_Packet(void){
	if(_RADIO_INTERFACE_VAR.gState != HAL_UART_STATE_READY){
		return;
	}
	HAL_UART_Transmit_IT(RADIO_INTERFACE,Radio_BufferTx,RADIO_RC_CHANNELS_PACKED_LENGTH);
}

