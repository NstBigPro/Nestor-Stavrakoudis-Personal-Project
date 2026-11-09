/**
  ******************************************************************************
  * @file           : drv8323s.c
  * @brief          : Driver for the DRV8323S gate driver
  * @author					: Nestor Stavrakoudis
  ******************************************************************************
  * Contains the driver functions of the DRV8323S gate driver.
  ******************************************************************************
**/

#include "drv8323s.h"

#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* extern variable initialization */
volatile GATE_StatusTypeDef Gate1_Status = GATE_FAULTY;
volatile GATE_StatusTypeDef Gate2_Status = GATE_FAULTY;

uint8_t Gate_SPI_SingleBuf_RX[4];  // Receive buffer for single register (DRV8323S uses 16bit words)
uint8_t Gate_SPI_SingleBuf_TX[4];	// Write buffer for single register

volatile uint8_t Gate1_Command_Enable = 0;
volatile uint8_t Gate2_Command_Enable = 0;

volatile uint8_t Gate1_FaultPending = 0;
volatile uint8_t Gate2_FaultPending = 0;

uint16_t _Gate_ReadRegisterBlocking(uint8_t gate_driver, uint8_t reg){
	/* Read singular register (blocking)*/
	uint16_t frame = GATE_READ | (reg << 11);
	Gate_SPI_SingleBuf_TX[0] = frame & 0xFF;
	Gate_SPI_SingleBuf_TX[1] = frame >> 8;
	Gate_SPI_SingleBuf_TX[2] = 0x00;
	Gate_SPI_SingleBuf_TX[3] = 0x00;

	if(gate_driver == GATE_1)
		HAL_GPIO_WritePin(NSCS_1_GPIO_Port, NSCS_1_Pin, GPIO_PIN_RESET);
	else if(gate_driver == GATE_2)
		HAL_GPIO_WritePin(NSCS_2_GPIO_Port, NSCS_2_Pin, GPIO_PIN_RESET);

	if (HAL_SPI_TransmitReceive(GATE_INTERFACE, Gate_SPI_SingleBuf_TX, Gate_SPI_SingleBuf_RX, 1, 10) != HAL_OK) {
			if(gate_driver == GATE_1) Gate1_Status = GATE_FAULTY;
			if(gate_driver == GATE_2) Gate2_Status = GATE_FAULTY;
	}
	if(gate_driver == GATE_1)
		HAL_GPIO_WritePin(NSCS_1_GPIO_Port, NSCS_1_Pin, GPIO_PIN_SET);
	else if(gate_driver == GATE_2)
		HAL_GPIO_WritePin(NSCS_2_GPIO_Port, NSCS_2_Pin, GPIO_PIN_SET);
	return ((Gate_SPI_SingleBuf_RX[1] << 8) + Gate_SPI_SingleBuf_RX[0]) & 0x7FF;
}
void _Gate_WriteRegisterBlocking(uint8_t gate_driver, uint8_t reg, uint16_t data){
	/* Write to singular register */
	uint16_t frame = GATE_WRITE | (reg << 11) | (data & 0x7FF);
	Gate_SPI_SingleBuf_TX[0] = frame & 0xFF;
	Gate_SPI_SingleBuf_TX[1] = frame >> 8;
	Gate_SPI_SingleBuf_TX[2] = 0x00;
	Gate_SPI_SingleBuf_TX[3] = 0x00;

	Gate_SPI_SingleBuf_RX[0] = 0x00;
	Gate_SPI_SingleBuf_RX[1] = 0x00;
	Gate_SPI_SingleBuf_RX[2] = 0x00;
	Gate_SPI_SingleBuf_RX[3] = 0x00;


	if(gate_driver == GATE_1)
		HAL_GPIO_WritePin(NSCS_1_GPIO_Port, NSCS_1_Pin, GPIO_PIN_RESET);
	else if(gate_driver == GATE_2)
		HAL_GPIO_WritePin(NSCS_2_GPIO_Port, NSCS_2_Pin, GPIO_PIN_RESET);

	if (HAL_SPI_TransmitReceive(GATE_INTERFACE, Gate_SPI_SingleBuf_TX, Gate_SPI_SingleBuf_RX, 1, 10) != HAL_OK) {
			if(gate_driver == GATE_1) Gate1_Status = GATE_FAULTY;
			if(gate_driver == GATE_2) Gate2_Status = GATE_FAULTY;
	}
	if(gate_driver == GATE_1)
		HAL_GPIO_WritePin(NSCS_1_GPIO_Port, NSCS_1_Pin, GPIO_PIN_SET);
	else if(gate_driver == GATE_2)
		HAL_GPIO_WritePin(NSCS_2_GPIO_Port, NSCS_2_Pin, GPIO_PIN_SET);
}

void _Gate1_Test(){
	/* Check the HS register's default value */
	switch(_Gate_ReadRegisterBlocking(GATE_1,GATE_HS)) {
		case GATE_HS_DEFAULT:
			Gate1_Status = GATE_OPERATIONAL;
			break;
		default:
			Gate1_Status = GATE_FAULTY;
			break;
	}
}
void _Gate2_Test(){
	switch(_Gate_ReadRegisterBlocking(GATE_2,GATE_HS)) {
		case GATE_HS_DEFAULT:
			Gate2_Status = GATE_OPERATIONAL;
			break;
		default:
			Gate2_Status = GATE_FAULTY;
			break;
	}
}
void _Gate1_Init(){
	_Gate_WriteRegisterBlocking(GATE_1,GATE_CONTROL,GATE_CONTROL_SETTING);
	_Gate_WriteRegisterBlocking(GATE_1,GATE_HS,GATE_HS_SETTING);
	_Gate_WriteRegisterBlocking(GATE_1,GATE_LS,GATE_LS_SETTING);
	_Gate_WriteRegisterBlocking(GATE_1,GATE_OCP,GATE_OCP_SETTING);
	_Gate_WriteRegisterBlocking(GATE_1,GATE_CSA,GATE_CSA_SETTING);
}

void _Gate2_Init(){
	_Gate_WriteRegisterBlocking(GATE_2,GATE_CONTROL,GATE_CONTROL_SETTING);
	_Gate_WriteRegisterBlocking(GATE_2,GATE_HS,GATE_HS_SETTING);
	_Gate_WriteRegisterBlocking(GATE_2,GATE_LS,GATE_LS_SETTING);
	_Gate_WriteRegisterBlocking(GATE_2,GATE_OCP,GATE_OCP_SETTING);
	_Gate_WriteRegisterBlocking(GATE_2,GATE_CSA,GATE_CSA_SETTING);
}
void Gate_Init(){
	_Gate1_Init();
	_Gate2_Init();
}

void Gate1_Acknowledge(){
	Gate1_FaultPending = 0;

	uint16_t fault_reg1 = _Gate_ReadRegisterBlocking(GATE_1,GATE_FAULT_1);
	uint16_t fault_reg2 = _Gate_ReadRegisterBlocking(GATE_1,GATE_FAULT_2);

	uint32_t fault = fault_reg1 << 11 | fault_reg2;

	if(!(fault & GATE_FAULT)){
		return; // All clear
	} else {
		if(fault & GATE_VDS_OCP){ // Overcurrent on MOSFET. At 0.45V on the 7mOhm MOSFET (from part datasheet) this exceeds 60A, far more than what the board is designed.
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_GDF){ // Catastrophic gate drive failure. Shut off immediately
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_OTSD){ // Overtemperature fault. This triggers at 150-180C and flight cannot be sustained in this state.
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_HA){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_LA){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_HB){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_LB){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_HC){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_LC){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else if(fault & GATE_CPUV){
			Gate1_Disable();
			Gate1_Status = GATE_FAULTY;
		} else { // Other faults do not need immediate shutdown.
			_Gate1_ClearFault();
		}
	}
}

void Gate2_Acknowledge(){
	Gate2_FaultPending = 0;
	uint16_t fault_reg1 = _Gate_ReadRegisterBlocking(GATE_2,GATE_FAULT_1);
	uint16_t fault_reg2 = _Gate_ReadRegisterBlocking(GATE_2,GATE_FAULT_2);

	uint32_t fault = fault_reg1 << 11 | fault_reg2;

	if(!(fault & GATE_FAULT)){
		return; // All clear
	} else {
		if(fault & GATE_VDS_OCP){ // Overcurrent on MOSFET. At 0.45V on the 7mOhm MOSFET (from part datasheet) this exceeds 60A, far more than what the board is designed.
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_GDF){ // Catastrophic gate drive failure. Shut off immediately
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_OTSD){ // Overtemperature fault. This triggers at 150-180C and flight cannot be sustained in this state.
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_HA){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_LA){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_HB){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_LB){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_HC){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_VGS_LC){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else if(fault & GATE_CPUV){
			Gate2_Disable();
			Gate2_Status = GATE_FAULTY;
		} else { // Other faults do not need immediate shutdown.
			_Gate2_ClearFault();
		}
	}
}

void Gate1_Power(){
	Gate1_Enable();
	HAL_Delay(2);
	_Gate1_Test();
	if(Gate1_Status == GATE_OPERATIONAL){
		_Gate1_Init();
	}
}

void Gate2_Power(){
	Gate2_Enable();
	HAL_Delay(2);
	_Gate2_Test();
	if(Gate2_Status == GATE_OPERATIONAL){
		_Gate2_Init();
	}
}

void _Gate1_ClearFault(){
	_Gate_WriteRegisterBlocking(GATE_1,GATE_CONTROL,GATE_CONTROL_SETTING|GATE_CONTROL_CLRFLT);
}

void _Gate2_ClearFault(){
	_Gate_WriteRegisterBlocking(GATE_2,GATE_CONTROL,GATE_CONTROL_SETTING|GATE_CONTROL_CLRFLT);
}
