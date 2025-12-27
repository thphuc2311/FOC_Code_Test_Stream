/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdlib.h>
#include "Driver_tb67h450.h"
#include "Encoder_mt6701.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile int16_t SinValA, SinValB;
volatile uint16_t angleData = 0;
volatile uint16_t angleDataConverted = 0;
volatile int32_t deltaLapPosition = 0;
volatile uint16_t cnt = 0;
volatile int16_t ampe = 0;
volatile int32_t estVelocityIntegral=0, estVelocity=0, softVelocity = 0;
int32_t estVelocity_debug = 0;
volatile int32_t estPosition=0,focCurrent = 0, focPosition = 0, goalVelocity = 0, estLeadPosition = 0;
volatile int32_t realPosition=0, realPositionLast=0;
volatile int32_t realLapPosition = 0, realLapPositionLast = 0;
volatile int32_t velocityIntegral = 0, trackVelocity = 0, goVelocity = 0, ratedVelocityAcc = 0, velocityAcc = 0, ratedVelocity = 0, speedLockingBrake = 0;
volatile int32_t go_location = 0, trackPosition = 0, goalPosition = 0, go_velocity = 0, softPosition = 0, positionIntegral = 0;
volatile float quickVelocityDownAcc = 0.0f;
volatile uint32_t timeStart = 0, timeEnd = 0, delataTime = 0;
int16_t SinMapValues_PhaseA_debug1 = 0, SinMapValues_PhaseB_debug1 = 0;
int16_t SinMapValues_PhaseA_debug2 = 0, SinMapValues_PhaseB_debug2 = 0;
typedef struct
{
  bool kpValid, kiValid, kdValid;
  int32_t kp, ki, kd;
  int32_t vError, vErrorLast;
  int32_t outputKp, outputKi, outputKd;
  int32_t integralRound;
  int32_t integralRemainder;
  int32_t output;
} PID_t;

typedef struct
{
	int32_t kp, kv, ki, kd;
	int32_t pError, vError;
	int32_t outputKp, outputKi, outputKd;
	int32_t integralRound;
	int32_t integralRemainder;
	int32_t output;
} DCE_t;

volatile PID_t pid;
volatile DCE_t dce;

void CalcPidToOutput(int32_t _speed);
void CalcDceToOutput(int32_t _location, int32_t _speed);
int32_t CompensateAdvancedAngle(int32_t _vel);
void CalcSoftGoal(int32_t _goalVelocity);
void Position_CalcSoftGoal(int32_t _goalPosition);
int32_t round_int32(float fltVal);
void CalcPositionIntegral(int32_t value);
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	timeStart = DWT->CYCCNT;
	if(htim->Instance == TIM5)
	{
		// 20kHz callback
		SetFocCurrentVector(cnt, ampe);
		angleData = GetAngle();
		angleDataConverted = angleData*3; // 51200/16300

		static bool isFirstCalled = true;
		if (isFirstCalled)
		{
			isFirstCalled = false;
			realLapPosition = (int32_t)angleDataConverted;
			realLapPositionLast = (int32_t)angleDataConverted;
			realPosition = (int32_t)angleDataConverted;
			realPositionLast = (int32_t)angleDataConverted;
		}

		realLapPositionLast = realLapPosition;
		realLapPosition = (int32_t)angleDataConverted;

		deltaLapPosition = realLapPosition - realLapPositionLast;
		if (deltaLapPosition > (51200 >> 1) )
			deltaLapPosition -= 51200;
		else if (deltaLapPosition < -(51200 >> 1) )
			deltaLapPosition += 51200;

		// Naive-Position calculate
		realPositionLast = realPosition;
		realPosition += deltaLapPosition;

		estVelocityIntegral = ((float)(realPosition - realPositionLast))/(0.00005);
		estVelocity += 0.01 * (estVelocityIntegral - estVelocity);
		estVelocity_debug = round_int32(estVelocity);

		// Estimate Position
		estLeadPosition = CompensateAdvancedAngle(estVelocity);
		estPosition = realPosition + estLeadPosition;

//		CalcPidToOutput(softVelocity);
//		CalcSoftGoal(-10000);
//		softVelocity = goVelocity;

		Position_CalcSoftGoal(goalPosition);
		softPosition = go_location;
		softVelocity = go_velocity;
		CalcDceToOutput(softPosition, softVelocity);

	}
	timeEnd = DWT->CYCCNT;
	delataTime = (timeEnd - timeStart);
}

int32_t round_int32(float fltVal)
{
	return (fltVal >= 0.0f) ? ((int32_t)(fltVal + 0.5f)):((int32_t)(fltVal - 0.5f));
}

void CalcVelocityIntegral(int32_t _velocity)
{
    velocityIntegral += _velocity;
    trackVelocity += velocityIntegral / 20000;
    velocityIntegral = velocityIntegral % 20000;
}

void CalcSoftGoal(int32_t _goalVelocity)
{
    int32_t deltaVelocity = _goalVelocity - trackVelocity;

    if (deltaVelocity == 0)
    {
        trackVelocity = _goalVelocity;
    } else if (deltaVelocity > 0)
    {
        if (trackVelocity >= 0)
        {
            CalcVelocityIntegral(velocityAcc);
            if (trackVelocity >= _goalVelocity)
            {
                velocityIntegral = 0;
                trackVelocity = _goalVelocity;
            }
        } else
        {
            CalcVelocityIntegral(velocityAcc);
            if (trackVelocity >= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
    } else if (deltaVelocity < 0)
    {
        if (trackVelocity <= 0)
        {
            CalcVelocityIntegral(-velocityAcc);
            if (trackVelocity <= _goalVelocity)
            {
                velocityIntegral = 0;
                trackVelocity = _goalVelocity;
            }
        } else
        {
            CalcVelocityIntegral(-velocityAcc);
            if (trackVelocity <= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
    }

    goVelocity = (int32_t) trackVelocity;
}

void Position_CalcSoftGoal(int32_t _goalPosition)
{
    int32_t deltaPosition = _goalPosition - trackPosition;

    if (deltaPosition == 0)
    {
        if ((trackVelocity >= -speedLockingBrake) && (trackVelocity <= speedLockingBrake))
        {
            velocityIntegral = 0;
            trackVelocity = 0;
            positionIntegral = 0;
        } else if (trackVelocity > 0)
        {
            CalcVelocityIntegral(-ratedVelocityAcc);
            if (trackVelocity <= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        } else if (trackVelocity < 0)
        {
            CalcVelocityIntegral(ratedVelocityAcc);
            if (trackVelocity >= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
    } else
    {
        if (trackVelocity == 0)
        {
            if (deltaPosition > 0)
            {
                CalcVelocityIntegral(ratedVelocityAcc);
            } else
            {
                CalcVelocityIntegral(-ratedVelocityAcc);
            }
        } else if ((deltaPosition > 0) && (trackVelocity > 0))
        {
            if (trackVelocity <= ratedVelocity)
            {
                auto need_down_location = (int32_t) ((float) trackVelocity *
                                                     (float) trackVelocity *
                                                     (float) quickVelocityDownAcc);
                if (abs(deltaPosition) > need_down_location)
                {
                    if (trackVelocity < ratedVelocity)
                    {
                        CalcVelocityIntegral(ratedVelocityAcc);
                        if (trackVelocity >= ratedVelocity)
                        {
                            velocityIntegral = 0;
                            trackVelocity = ratedVelocity;
                        }
                    } else if (trackVelocity > ratedVelocity)
                    {
                        CalcVelocityIntegral(-ratedVelocityAcc);
                    }
                } else
                {
                    CalcVelocityIntegral(-ratedVelocityAcc);
                    if (trackVelocity <= 0)
                    {
                        velocityIntegral = 0;
                        trackVelocity = 0;
                    }
                }
            } else
            {
                CalcVelocityIntegral(-ratedVelocityAcc);
                if (trackVelocity <= 0)
                {
                    velocityIntegral = 0;
                    trackVelocity = 0;
                }
            }
        } else if ((deltaPosition < 0) && (trackVelocity < 0))
        {
            if (trackVelocity >= -ratedVelocity)
            {
                auto need_down_location = (int32_t) ((float) trackVelocity *
                                                     (float) trackVelocity *
                                                     (float) quickVelocityDownAcc);
                if (abs(deltaPosition) > need_down_location)
                {
                    if (trackVelocity > -ratedVelocity)
                    {
                        CalcVelocityIntegral(-ratedVelocityAcc);
                        if (trackVelocity <= -ratedVelocity)
                        {
                            velocityIntegral = 0;
                            trackVelocity = -ratedVelocity;
                        }
                    } else if (trackVelocity < -ratedVelocity)
                    {
                        CalcVelocityIntegral(ratedVelocityAcc);
                    }
                } else
                {
                    CalcVelocityIntegral(ratedVelocityAcc);
                    if (trackVelocity >= 0)
                    {
                        velocityIntegral = 0;
                        trackVelocity = 0;
                    }
                }
            } else
            {
                CalcVelocityIntegral(ratedVelocityAcc);
                if (trackVelocity >= 0)
                {
                    velocityIntegral = 0;
                    trackVelocity = 0;
                }
            }
        } else if ((deltaPosition < 0) && (trackVelocity > 0))
        {
            CalcVelocityIntegral(-ratedVelocityAcc);
            if (trackVelocity <= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        } else if (((deltaPosition > 0) && (trackVelocity < 0)))
        {
            CalcVelocityIntegral(ratedVelocityAcc);
            if (trackVelocity >= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
    }

    CalcPositionIntegral(trackVelocity);

    go_location = (int32_t) trackPosition;
    go_velocity = (int32_t) trackVelocity;
}

void CalcPositionIntegral(int32_t value)
{
    positionIntegral += value;
    trackPosition += positionIntegral / 20000;
    positionIntegral = positionIntegral % 20000;
}

int32_t CompensateAdvancedAngle(int32_t _vel)
{
    /*
     * The code is for DPS series sensors, need to measured and renew for TLE5012/MT6816.
     */

    int32_t compensate;

    if (_vel < 0)
    {
        if (_vel > -100000) compensate = 0;
        else if (_vel > -1300000) compensate = (((_vel + 100000) * 262) >> 20) - 0;
        else if (_vel > -2200000) compensate = (((_vel + 1300000) * 105) >> 20) - 300;
        else compensate = (((_vel + 2200000) * 52) >> 20) - 390;

        if (compensate < -430) compensate = -430;
    } else
    {
        if (_vel < 100000) compensate = 0;
        else if (_vel < 1300000) compensate = (((_vel - 100000) * 262) >> 20) + 0;
        else if (_vel < 2200000) compensate = (((_vel - 1300000) * 105) >> 20) + 300;
        else compensate = (((_vel - 2200000) * 52) >> 20) + 390;

        if (compensate > 430) compensate = 430;
    }

    return compensate;
}

void CalcCurrentToOutput(int32_t current)
{
  focCurrent = current;

//	if (focCurrent > 0) focPosition = (focPosition > 200*256)?0:(focPosition+1); // ahead phase of 90°
//	else if (focCurrent < 0) focPosition = (focPosition <= 0)?51200:(focPosition-1); // behind phase of 90°
//	else focPosition = estPosition;

	if (focCurrent > 0) focPosition = estPosition + 256; // ahead phase of 90°
	else if (focCurrent < 0) focPosition = estPosition - 256; // behind phase of 90°
	else focPosition = estPosition;

  SetFocCurrentVector(focPosition, focCurrent);
}

void CalcPidToOutput(int32_t _speed)
{
	pid.kp = 5, pid.ki = 25, pid.kd = 0;

    pid.vErrorLast = pid.vError;
    pid.vError = _speed - round_int32(estVelocity);
    if (pid.vError > (1024 * 1024)) pid.vError = (1024 * 1024);
    if (pid.vError < (-1024 * 1024)) pid.vError = (-1024 * 1024);
    pid.outputKp = ((pid.kp) * (pid.vError));

    pid.integralRound += (pid.ki * pid.vError);
    pid.integralRemainder = pid.integralRound >> 10;
    pid.integralRound -= (pid.integralRemainder << 10);
    pid.outputKi += pid.integralRemainder;
    // integralRound limitation is  ratedCurrent*1024
    if (pid.outputKi > 1000 /*context->config.motionParams.ratedCurrent*/ << 10)
        pid.outputKi = 1000 /*context->config.motionParams.ratedCurrent*/ << 10;
    else if (pid.outputKi < -(1000 /*context->config.motionParams.ratedCurrent*/ << 10))
        pid.outputKi = -(1000 /*context->config.motionParams.ratedCurrent*/ << 10);

    pid.outputKd = pid.kd * (pid.vError - pid.vErrorLast);

    pid.output = (pid.outputKp + pid.outputKi + pid.outputKd) >> 10;
    if (pid.output > 1000 /*context->config.motionParams.ratedCurrent*/)
        pid.output = 1000 /*context->config.motionParams.ratedCurrent*/;
    else if (pid.output < -1000 /*context->config.motionParams.ratedCurrent*/)
        pid.output = -1000 /*context->config.motionParams.ratedCurrent*/;

    CalcCurrentToOutput(pid.output);
}

void CalcDceToOutput(int32_t _location, int32_t _speed)
{
	dce.kp = 200, dce.kv = 80, dce.ki = 300, dce.kd = 250,

    dce.pError = _location - estPosition;
    if (dce.pError > (3200)) dce.pError = (3200);   // limited pError to 1/16r (51200/16)
    if (dce.pError < (-3200)) dce.pError = (-3200);
    dce.vError = (_speed - estVelocity) >> 7;
    if (dce.vError > (4000)) dce.vError = (4000);   // limited vError
    if (dce.vError < (-4000)) dce.vError = (-4000);

    dce.outputKp = dce.kp * dce.pError;

    dce.integralRound += (dce.ki * dce.pError + dce.kv * dce.vError);
    dce.integralRemainder = dce.integralRound >> 7;
    dce.integralRound -= (dce.integralRemainder << 7);
    dce.outputKi += dce.integralRemainder;
    // limited to ratedCurrent * 1024, should be TUNED when use different scene
    if (dce.outputKi > 1000 /*context->config.motionParams.ratedCurrent*/ << 10)
        dce.outputKi = 1000 /*context->config.motionParams.ratedCurrent*/ << 10;
    else if (dce.outputKi < -(1000 /*context->config.motionParams.ratedCurrent*/ << 10))
        dce.outputKi = -(1000 /*context->config.motionParams.ratedCurrent*/ << 10);

    dce.outputKd = ((dce.kd) * (dce.vError));

    dce.output = (dce.outputKp + dce.outputKi + dce.outputKd) >> 10;
    if (dce.output > 1000 /*context->config.motionParams.ratedCurrent*/)
        dce.output = 1000 /*context->config.motionParams.ratedCurrent*/;
    else if (dce.output < -1000 /*context->config.motionParams.ratedCurrent*/)
        dce.output = -1000 /*context->config.motionParams.ratedCurrent*/;

    CalcCurrentToOutput(dce.output);
}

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
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_Base_Start_IT(&htim5);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  ratedVelocityAcc = 300*51200;
  quickVelocityDownAcc = 0.5f / (float) ratedVelocityAcc;
  velocityAcc = 50*51200;
  speedLockingBrake = ratedVelocityAcc/1000;
  ratedVelocity = 20*51200;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
//	HAL_GPIO_WritePin(CS_SPI2_GPIO_Port, CS_SPI2_Pin, GPIO_PIN_RESET); // Chip select
//	HAL_SPI_TransmitReceive(&hspi2, TxData, RxData, 3, 10);
//	HAL_GPIO_WritePin(CS_SPI2_GPIO_Port, CS_SPI2_Pin, GPIO_PIN_SET);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//	for(uint16_t i=0;i<=sin_pi_m2_dpix;i++)
//	{
//		SinValA = abs(sin_pi_m2[i & (0x000003FF)]);
//		SinValB = abs(sin_pi_m2[(i+256) & (0x000003FF)]);
//		HAL_Delay(10);
//	}
//
//	  static bool a = true;
//	  if(a == true)
//	  {
//		  if (cnt > 60000) {a = false;}
//		  else {cnt = cnt + 20; ampe = 500;}
//	  }
//	  else
//	  {
//		  if (cnt <= 1) {a = true;}
//		  else {cnt = cnt - 20; ampe = -500;}
//	  }

	  cnt++;
	  ampe = 500;
	  if (cnt > 51200) {cnt = 0;}
	  HAL_Delay(1);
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
