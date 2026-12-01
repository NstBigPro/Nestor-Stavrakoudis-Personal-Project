/**
  ******************************************************************************
  * @file           : stick.c
  * @brief          : Driver file for the joysticks
  * @author					: Nestor Stavrakoudis
  ******************************************************************************
  * Drivers for the joysticks.
  ******************************************************************************
**/

#include "stick.h"
/* Extern variable declarations */

DMA_BUFFER uint16_t Left_Stick_Buf[2];
DMA_BUFFER uint16_t Right_Stick_Buf[2];

void Stick_Init(){
	HAL_ADCEx_Calibration_Start(LEFT_STICK_ADC, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED); // Calibrate ADCs
	HAL_ADCEx_Calibration_Start(RIGHT_STICK_ADC, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED);

	HAL_ADC_Start_DMA(LEFT_STICK_ADC,(uint32_t *) Left_Stick_Buf,2);
	HAL_ADC_Start_DMA(RIGHT_STICK_ADC,(uint32_t *)Right_Stick_Buf,2);
}
