/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Note from author: Right now we focus on PWM implementation, with DShot coming later
 * as the bidirectional mode will enable per motor telemetry.
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "cordic.h"
#include "i2c.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv8323s.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
	uint32_t rise;
	uint32_t fall;
	uint32_t period;
	uint32_t high_count;
	uint8_t rise_exists;
	uint8_t fall_exists;
	uint32_t last_edge;
} PWM_DecodingTypeDef;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PWM_TIMER &htim2

#define PWM_1_PORT GPIOB
#define PWM_1_PIN	GPIO_PIN_10

#define PWM_2_PORT GPIOA
#define PWM_2_PIN	GPIO_PIN_3


#define RPM_MIN  6000
#define RPM_MAX 28000	// Experimental values, prone to change

#define MOTOR1_SIGN 1
#define MOTOR2_SIGN -1

#define REJECTION_THRESHOLD 50
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile PWM_DecodingTypeDef PWM_1 = {0};
volatile PWM_DecodingTypeDef PWM_2 = {0};

volatile uint8_t Motor1_Consecutive_Rejections = 0;
volatile uint8_t Motor2_Consecutive_Rejections = 0;

volatile enum {
	MOTOR_OFF,
	MOTOR_ON
} Motor1_Status,Motor2_Status;

volatile uint8_t Motor1_ConnectionLost = 0;
volatile uint8_t Motor2_ConnectionLost = 0;

volatile uint32_t last_update = 0;
volatile uint32_t current = 0;

volatile MCI_State_t Motor1_SM; // Motor 1 state machine
volatile MCI_State_t Motor2_SM; // Motor 2 state machine

volatile uint16_t Motor1_LastFault;	// For logging purposes we keep the last faults.
volatile uint16_t Motor2_LastFault;

volatile enum {
	ESC_OK,
	ESC_FATAL
} status = ESC_FATAL;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */
void Motor1_Update();
void Motor2_Update();

void Motor1_Start();
void Motor2_Start();

void Motor1_Stop();
void Motor2_Stop();
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_CORDIC_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_IWDG_Init();
  MX_MotorControl_Init();

  /* Initialize interrupts */
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_IC_Start_IT(PWM_TIMER, TIM_CHANNEL_3);
  HAL_TIM_IC_Start_IT(PWM_TIMER, TIM_CHANNEL_4);

  Gate1_Power();
  Gate2_Power();

	IWDG->KR = 0xAAAA;	// Watchdog refill

  if(Gate1_Status == GATE_OPERATIONAL && Gate2_Status == GATE_OPERATIONAL) status = ESC_OK;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

   	if(Gate1_Command_Enable){
  		Gate1_Power();
  		Gate1_Command_Enable = 0;
  	}
  	if(Gate2_Command_Enable){
  		Gate2_Power();
  		Gate2_Command_Enable = 0;
  	}

  	if(Gate1_FaultPending) Gate1_Acknowledge();
  	if(Gate2_FaultPending) Gate2_Acknowledge();
  	current = TIM2->CNT;
  	if(current-last_update > 2500){ // At 400Hz (1mhz/2500) update the motors
  		last_update = current;
  		Motor1_Update();
  		Motor2_Update();
  	}

  	IWDG->KR = 0xAAAA;	// Watchdog refill
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV8;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief NVIC Configuration.
  * @retval None
  */
static void MX_NVIC_Init(void)
{
  /* TIM1_BRK_TIM15_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM1_BRK_TIM15_IRQn, 4, 1);
  HAL_NVIC_EnableIRQ(TIM1_BRK_TIM15_IRQn);
  /* TIM1_UP_TIM16_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
  /* TIM8_BRK_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM8_BRK_IRQn, 4, 1);
  HAL_NVIC_EnableIRQ(TIM8_BRK_IRQn);
  /* TIM8_UP_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM8_UP_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM8_UP_IRQn);
  /* ADC1_2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(ADC1_2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

/* USER CODE BEGIN 4 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim){
	if(htim->Instance!=TIM2) return; // PWM signals are on TIM2
	uint8_t state;
	uint32_t new_rise;
	if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) { // PWM/DShot channel 1/3 (depending on which MCU it runs)
		PWM_1.last_edge = TIM2->CNT;
		state = HAL_GPIO_ReadPin(PWM_1_PORT,PWM_1_PIN);
		if(state){
			if (PWM_1.rise_exists){
				new_rise = htim->Instance->CCR3;
				PWM_1.period = new_rise - PWM_1.rise;
				PWM_1.rise = new_rise;
			} else if(!PWM_1.rise_exists){
				PWM_1.rise = htim->Instance->CCR3;
				PWM_1.rise_exists = 1;
			}
		} else {
			PWM_1.fall = htim->Instance->CCR3;
			if(PWM_1.fall_exists && PWM_1.rise_exists){
				PWM_1.high_count = PWM_1.fall - PWM_1.rise;
			} else if(!PWM_1.fall_exists){
				PWM_1.fall_exists = 1;
			}
		}
	} else if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4) { // PWM/DShot channel 2/4 (depending on which MCU it runs)
		PWM_2.last_edge = TIM2->CNT;
		state = HAL_GPIO_ReadPin(PWM_2_PORT,PWM_2_PIN);
		if(state){
			if (PWM_2.rise_exists){
				new_rise = htim->Instance->CCR4;
				PWM_2.period = new_rise - PWM_2.rise;
				PWM_2.rise = new_rise;
			} else if(!PWM_2.rise_exists){
				PWM_2.rise = htim->Instance->CCR4;
				PWM_2.rise_exists = 1;
			}
		} else {
			PWM_2.fall = htim->Instance->CCR4;
			if(PWM_2.fall_exists && PWM_2.rise_exists){
				PWM_2.high_count = PWM_2.fall - PWM_2.rise;
			} else if(!PWM_2.fall_exists){
				PWM_2.fall_exists = 1;
			}
		}
	}
}

void Motor1_Update(){
	Motor1_SM = MC_GetSTMStateMotor1();
	if(Motor1_SM == FAULT_NOW || Motor1_SM == FAULT_OVER){
		Motor1_Status = MOTOR_OFF;
		uint16_t fault = MC_GetOccurredFaultsMotor1();
		if(fault) Motor1_LastFault = fault;

		if(Motor1_SM == FAULT_OVER && MC_GetCurrentFaultsMotor1() == MC_NO_FAULTS){
			MC_AcknowledgeFaultMotor1();
		}
		return;
	}

	if(Gate1_Status == GATE_FAULTY){
		Motor1_Stop();
		return;
	}
	if(status == ESC_OK){
		uint8_t motor1_rejected = 0;
		int16_t motor1_speed;
		int32_t motor1_rpm;
		uint32_t last_edge = PWM_1.last_edge;
		if(TIM2->CNT-last_edge > 20000){ // After 20ms of no signal, cut off the motor. Local variable is used to ensure last edge is first read.
			Motor1_Stop();
			Gate1_Disable();
			Gate1_Status = GATE_OFF;
			Motor1_ConnectionLost = 1;
		}
		if(Motor1_ConnectionLost && TIM2->CNT-last_edge <=2500) Motor1_ConnectionLost = 0;	// Connection restored.
		if(PWM_1.period>2550 || PWM_1.period<2450){ // Reject frames that are timed wrong
			 motor1_rejected = 1;
			 if(Motor1_Consecutive_Rejections<UINT8_MAX) Motor1_Consecutive_Rejections++;
		}	else {
			if(PWM_1.high_count>2020) motor1_rejected = 1;		// Reject; FC clamps at maximum of 2000.
			else if(PWM_1.high_count>2000 && PWM_1.high_count<=2020) PWM_1.high_count = 2000;	// Clamp
			else if(PWM_1.high_count<980) motor1_rejected = 1;	// Reject; FC sends minimum of 1000, this signal could indicate a disconnected PWM line
			else if(PWM_1.high_count>=1080 && PWM_1.high_count<1100) PWM_1.high_count = 1100;	// Clamp
			else if(PWM_1.high_count>=980&&PWM_1.high_count<1080&&Gate1_Status == GATE_OPERATIONAL){ // Disarm the motor
				if(Motor1_Status == MOTOR_ON)	Motor1_Stop();
				Motor1_Consecutive_Rejections = 0;
				return;
			}

			if(!motor1_rejected){
				motor1_rpm = RPM_MIN + ((int32_t)PWM_1.high_count - 1100) * (RPM_MAX - RPM_MIN) / 900;
				motor1_speed = (int16_t)(MOTOR1_SIGN * motor1_rpm * SPEED_UNIT / U_RPM);
			}
			if(!motor1_rejected && Gate1_Status == GATE_OPERATIONAL && Motor1_Status == MOTOR_ON){
				Motor1_Consecutive_Rejections = 0;
				MC_ProgramSpeedRampMotor1(motor1_speed,5); // Small ramp to avoid wear on motor
			} else if(!motor1_rejected && Gate1_Status == GATE_OFF && !Motor1_ConnectionLost){
				Gate1_Command_Enable = 1;
			} else if (!motor1_rejected && Gate1_Status == GATE_OPERATIONAL && Motor1_Status == MOTOR_OFF && !Motor1_ConnectionLost){
				MC_ProgramSpeedRampMotor1(motor1_speed,5); // Small ramp to avoid wear on motor
				Motor1_Start();
			} else if(motor1_rejected) {
				if(Motor1_Consecutive_Rejections<UINT8_MAX) Motor1_Consecutive_Rejections++;
			}
		}
		if(Motor1_Consecutive_Rejections>=REJECTION_THRESHOLD && Motor1_Status == MOTOR_ON) {
			Motor1_Stop();
			Gate1_Disable();
			Gate1_Status = GATE_OFF;
		}
	}
}
void Motor2_Update(){
	Motor2_SM = MC_GetSTMStateMotor2();
	if(Motor2_SM == FAULT_NOW || Motor2_SM == FAULT_OVER){
		Motor2_Status = MOTOR_OFF;
		uint16_t fault = MC_GetOccurredFaultsMotor2();
		if(fault) Motor2_LastFault = fault;

		if(Motor2_SM == FAULT_OVER && MC_GetCurrentFaultsMotor2() == MC_NO_FAULTS){
			MC_AcknowledgeFaultMotor2();
		}
		return;
	}

	if(Gate2_Status == GATE_FAULTY){
		Motor2_Stop();
		return;
	}
	if(status == ESC_OK){
		uint8_t motor2_rejected = 0;
		int16_t motor2_speed;
		int32_t motor2_rpm;
		uint32_t last_edge = PWM_2.last_edge;
		if(TIM2->CNT-last_edge > 20000){ // After 20ms of no signal, cut off the motor. Local variable is used to ensure last edge is first read.
			Motor2_Stop();
			Gate2_Disable();
			Gate2_Status = GATE_OFF;
			Motor2_ConnectionLost = 1;
		}
		if(Motor2_ConnectionLost && TIM2->CNT-last_edge <=2500) Motor2_ConnectionLost = 0;	// Connection restored.
		if(PWM_2.period>2550 || PWM_2.period<2450){ // Reject frames that are timed wrong
			 motor2_rejected = 1;
			 if(Motor2_Consecutive_Rejections<UINT8_MAX) Motor2_Consecutive_Rejections++;
		}
		else {
			if(PWM_2.high_count>2020) motor2_rejected = 1;		// Reject; FC clamps at maximum of 2000.
			else if(PWM_2.high_count>2000 && PWM_2.high_count<=2020) PWM_2.high_count = 2000;	// Clamp
			else if(PWM_2.high_count<980) motor2_rejected = 1;	// Reject; FC sends minimum of 1000, this signal could indicate a disconnected PWM line
			else if(PWM_2.high_count>=1080 && PWM_2.high_count<1100) PWM_2.high_count = 1100;	// Clamp
			else if(PWM_2.high_count>=980&&PWM_2.high_count<1080&&Gate2_Status == GATE_OPERATIONAL){ // Disarm the motor
				if(Motor2_Status == MOTOR_ON) Motor2_Stop();
				Motor2_Consecutive_Rejections = 0;
				return;
			}

			if(!motor2_rejected){
				motor2_rpm = RPM_MIN + ((int32_t)PWM_2.high_count - 1100) * (RPM_MAX - RPM_MIN) / 900;
				motor2_speed = (int16_t)(MOTOR2_SIGN * motor2_rpm * SPEED_UNIT / U_RPM);
			}
			if(!motor2_rejected && Gate2_Status == GATE_OPERATIONAL && Motor2_Status == MOTOR_ON){
				Motor2_Consecutive_Rejections = 0;
				MC_ProgramSpeedRampMotor2(motor2_speed,5); // Small ramp to avoid wear on motor
			} else if(!motor2_rejected && Gate2_Status == GATE_OFF && !Motor2_ConnectionLost){
				Gate2_Command_Enable = 1;
			}	else if (!motor2_rejected && Gate2_Status == GATE_OPERATIONAL && Motor2_Status == MOTOR_OFF && !Motor2_ConnectionLost){
				MC_ProgramSpeedRampMotor2(motor2_speed,5); // Small ramp to avoid wear on motor
				Motor2_Start();
			} else if(motor2_rejected) {
				if(Motor2_Consecutive_Rejections<UINT8_MAX) Motor2_Consecutive_Rejections++;
			}
		}
		if(Motor2_Consecutive_Rejections>=REJECTION_THRESHOLD && Motor2_Status == MOTOR_ON) {
			Motor2_Stop();
			Gate2_Disable();
			Gate2_Status = GATE_OFF;
		}
	}
}


void Motor1_Start(){
	if (MC_StartMotor1()){
		Motor1_Status = MOTOR_ON;
		Motor1_Consecutive_Rejections = 0;
	}
}

void Motor2_Start(){
	if (MC_StartMotor2()){
		Motor2_Status = MOTOR_ON;
		Motor2_Consecutive_Rejections = 0;
	}
}

void Motor1_Stop(){
	MC_StopMotor1();
	Motor1_Status = MOTOR_OFF;
}

void Motor2_Stop(){
	MC_StopMotor2();
	Motor2_Status = MOTOR_OFF;
}



void HAL_GPIO_EXTI_Callback(uint16_t EXTI_Pin){
	if(EXTI_Pin == NFAULT_1_Pin) Gate1_FaultPending = 1;
	if(EXTI_Pin == NFAULT_2_Pin) Gate2_FaultPending = 1;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  Gate1_Disable(); // Immediately shut off the gate drivers
  Gate2_Disable(); // Immediately shut off the gate drivers

  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
