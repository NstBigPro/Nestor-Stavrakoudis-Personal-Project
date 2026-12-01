/**
  ******************************************************************************
  * @file           : stick.h
  * @brief          : Driver file for the joysticks
  * @author					: Nestor Stavrakoudis
  ******************************************************************************
  * Drivers for the joysticks.
  ******************************************************************************
**/

#ifndef STICK_H
#define STICK_H

#include <stdint.h>
#include "adc.h"
#include "tim.h"
#include "gpio.h"

#define LEFT_STICK_ADC		&hadc1
#define RIGHT_STICK_ADC	&hadc2


#define DMA_BUFFER __attribute__((section(".dma_buffer"),aligned(32)))


#define DEADBAND	300		// Stick deadband

#define ROLL_RANK			0 // Rank 1
#define PITCH_RANK			1 // Rank 2
#define THROTTLE_RANK	0 // Rank 1
#define YAW_RANK				1 // Rank 2

extern DMA_BUFFER uint16_t Left_Stick_Buf[2];
extern DMA_BUFFER uint16_t Right_Stick_Buf[2];

void Stick_Init(void);

#endif
