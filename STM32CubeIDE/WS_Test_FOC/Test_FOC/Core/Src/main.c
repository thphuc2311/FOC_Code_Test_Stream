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
#define MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS  51200   /* 200 steps x 256 micro-steps */
#define CONTROL_FREQUENCY                 20000   /* Hz – must match TIM5 reload period */
#define SOFT_DIVIDE_NUM                   256     /* quarter-circle offset for 90-deg FOC lead */
#define RATED_CURRENT_MA                  1000    /* mA – peak winding current limit */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Encoder raw reading */
volatile uint16_t angleData = 0;

/* Position tracking */
volatile int32_t realLapPosition = 0, realLapPositionLast = 0;
volatile int32_t realPosition    = 0, realPositionLast    = 0;

/* Velocity estimation (integer IIR) */
volatile int32_t estVelocityIntegral = 0, estVelocity = 0;

/* Lead-angle compensation -> estimated rotor position */
volatile int32_t estLeadPosition = 0, estPosition = 0;

/* Control set-points */
volatile int32_t goalVelocity = 0;   /* desired velocity [subdivisions/s], set from main loop */
volatile int32_t softVelocity = 0;   /* ramped velocity fed to PID */

/* FOC output */
volatile int32_t focCurrent = 0, focPosition = 0;

/* Motion-planner state (velocity ramp) */
volatile int32_t velocityIntegral = 0, trackVelocity = 0, goVelocity = 0;
volatile int32_t velocityAcc      = 0;   /* acceleration step [subdivisions/s per tick] */
volatile int32_t ratedVelocity    = 0;   /* maximum velocity  [subdivisions/s]           */

/* Driver debug symbols – declared extern in Driver_tb67h450.c */
int16_t SinMapValues_PhaseA_debug1 = 0, SinMapValues_PhaseB_debug1 = 0;
int16_t SinMapValues_PhaseA_debug2 = 0, SinMapValues_PhaseB_debug2 = 0;

/* PID controller state (velocity loop) */
typedef struct
{
    int32_t kp, ki, kd;
    int32_t vError, vErrorLast;
    int32_t outputKp, outputKi, outputKd;
    int32_t integralRound, integralRemainder;
    int32_t output;
} PID_t;

volatile PID_t pid;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * CalcVelocityIntegral
 * Integrates _velocity into trackVelocity using a sub-step accumulator so
 * fractional increments are preserved at 20 kHz.
 */
static void CalcVelocityIntegral(int32_t _velocity)
{
    velocityIntegral += _velocity;
    trackVelocity    += velocityIntegral / CONTROL_FREQUENCY;
    velocityIntegral  = velocityIntegral % CONTROL_FREQUENCY;
}

/*
 * CalcSoftGoal  (velocity ramp generator – MODE_PWM_VELOCITY)
 * Smoothly accelerates / decelerates trackVelocity toward _goalVelocity
 * using the configured velocityAcc step.
 */
static void CalcSoftGoal(int32_t _goalVelocity)
{
    int32_t deltaVelocity = _goalVelocity - trackVelocity;

    if (deltaVelocity == 0)
    {
        trackVelocity = _goalVelocity;
    }
    else if (deltaVelocity > 0)
    {
        if (trackVelocity >= 0)
        {
            CalcVelocityIntegral(velocityAcc);
            if (trackVelocity >= _goalVelocity)
            {
                velocityIntegral = 0;
                trackVelocity    = _goalVelocity;
            }
        }
        else
        {
            CalcVelocityIntegral(velocityAcc);
            if (trackVelocity >= 0)
            {
                velocityIntegral = 0;
                trackVelocity    = 0;
            }
        }
    }
    else   /* deltaVelocity < 0 */
    {
        if (trackVelocity <= 0)
        {
            CalcVelocityIntegral(-velocityAcc);
            if (trackVelocity <= _goalVelocity)
            {
                velocityIntegral = 0;
                trackVelocity    = _goalVelocity;
            }
        }
        else
        {
            CalcVelocityIntegral(-velocityAcc);
            if (trackVelocity <= 0)
            {
                velocityIntegral = 0;
                trackVelocity    = 0;
            }
        }
    }

    goVelocity = trackVelocity;
}

/*
 * CompensateAdvancedAngle
 * Returns an advance offset in subdivisions to compensate rotor phase lag
 * at speed. Coefficients from the DPS-encoder reference design; re-measure
 * when changing sensor type.
 */
static int32_t CompensateAdvancedAngle(int32_t _vel)
{
    int32_t compensate;

    if (_vel < 0)
    {
        if      (_vel > -100000)  compensate = 0;
        else if (_vel > -1300000) compensate = (((_vel + 100000)  * 262) >> 20);
        else if (_vel > -2200000) compensate = (((_vel + 1300000) * 105) >> 20) - 300;
        else                      compensate = (((_vel + 2200000) *  52) >> 20) - 390;

        if (compensate < -430) compensate = -430;
    }
    else
    {
        if      (_vel < 100000)  compensate = 0;
        else if (_vel < 1300000) compensate = (((_vel - 100000)  * 262) >> 20);
        else if (_vel < 2200000) compensate = (((_vel - 1300000) * 105) >> 20) + 300;
        else                     compensate = (((_vel - 2200000) *  52) >> 20) + 390;

        if (compensate > 430) compensate = 430;
    }

    return compensate;
}

/*
 * CalcCurrentToOutput
 * Maps the desired current magnitude to a FOC vector 90 deg ahead (positive
 * current) or behind (negative current) the estimated rotor position, then
 * drives the TB67H450 via SetFocCurrentVector.
 */
static void CalcCurrentToOutput(int32_t current)
{
    focCurrent = current;

    if      (focCurrent > 0) focPosition = estPosition + SOFT_DIVIDE_NUM;  /* lead  90 deg */
    else if (focCurrent < 0) focPosition = estPosition - SOFT_DIVIDE_NUM;  /* lag   90 deg */
    else                     focPosition = estPosition;

    SetFocCurrentVector((uint32_t)focPosition, focCurrent);
}

/*
 * CalcPidToOutput  (velocity PID – MODE_PWM_VELOCITY)
 * Computes PID output from the error between softVelocity and estVelocity,
 * then calls CalcCurrentToOutput to drive the FOC vector.
 */
static void CalcPidToOutput(int32_t _speed)
{
    pid.kp = 5;
    pid.ki = 25;
    pid.kd = 0;

    pid.vErrorLast = pid.vError;
    pid.vError     = _speed - estVelocity;
    if (pid.vError >  (1024 * 1024)) pid.vError =  (1024 * 1024);
    if (pid.vError < -(1024 * 1024)) pid.vError = -(1024 * 1024);

    pid.outputKp = pid.kp * pid.vError;

    pid.integralRound    += pid.ki * pid.vError;
    pid.integralRemainder = pid.integralRound >> 10;
    pid.integralRound    -= (pid.integralRemainder << 10);
    pid.outputKi         += pid.integralRemainder;
    if (pid.outputKi >  (RATED_CURRENT_MA << 10)) pid.outputKi =  (RATED_CURRENT_MA << 10);
    if (pid.outputKi < -(RATED_CURRENT_MA << 10)) pid.outputKi = -(RATED_CURRENT_MA << 10);

    pid.outputKd = pid.kd * (pid.vError - pid.vErrorLast);

    pid.output = (pid.outputKp + pid.outputKi + pid.outputKd) >> 10;
    if (pid.output >  RATED_CURRENT_MA) pid.output =  RATED_CURRENT_MA;
    if (pid.output < -RATED_CURRENT_MA) pid.output = -RATED_CURRENT_MA;

    CalcCurrentToOutput(pid.output);
}

/*
 * HAL callback: 20 kHz timer interrupt – main FOC control tick.
 * Implements the MODE_PWM_VELOCITY path from the Ctrl-Step-Driver reference:
 *   1. Read encoder
 *   2. First-call position seed
 *   3. Wrap-around lap position update
 *   4. Multi-turn (naive) position accumulation
 *   5. Integer IIR velocity estimation
 *   6. Lead-angle compensation -> estimated position
 *   7. Velocity PID -> FOC current vector
 *   8. Soft-goal (trapezoidal ramp) update for next tick
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM5)
    {
        /* 1. Read encoder */
        angleData = GetAngle();
        uint16_t angleDataConverted = (uint16_t)(angleData * 3); /* approx x(51200/16384) */

        /* 2. First-call initialisation – seed position tracking */
        static bool isFirstCalled = true;
        if (isFirstCalled)
        {
            isFirstCalled       = false;
            realLapPosition     = (int32_t)angleDataConverted;
            realLapPositionLast = (int32_t)angleDataConverted;
            realPosition        = (int32_t)angleDataConverted;
            realPositionLast    = (int32_t)angleDataConverted;
            return;
        }

        /* 3. Update lap position with wrap-around handling */
        realLapPositionLast = realLapPosition;
        realLapPosition     = (int32_t)angleDataConverted;

        int32_t deltaLapPosition = realLapPosition - realLapPositionLast;
        if (deltaLapPosition >  (MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS >> 1))
            deltaLapPosition -= MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
        else if (deltaLapPosition < -(MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS >> 1))
            deltaLapPosition += MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;

        /* 4. Accumulate multi-turn (naive) position */
        realPositionLast = realPosition;
        realPosition    += deltaLapPosition;

        /*
         * 5. Estimate velocity – integer IIR low-pass filter
         *    accumulator += deltaPos * Fs  +  estVelocity * 31
         *    estVelocity  = accumulator >> 5  (divide by 32)
         *    Remainder kept in accumulator to preserve sub-unit precision.
         */
        estVelocityIntegral += (realPosition - realPositionLast) * CONTROL_FREQUENCY
                               + ((estVelocity << 5) - estVelocity);
        estVelocity          = estVelocityIntegral >> 5;
        estVelocityIntegral -= (estVelocity << 5);

        /* 6. Lead-angle compensation -> estimated rotor position */
        estLeadPosition = CompensateAdvancedAngle(estVelocity);
        estPosition     = realPosition + estLeadPosition;

        /* 7. MODE_PWM_VELOCITY: velocity PID -> FOC current vector */
        CalcPidToOutput(softVelocity);

        /* 8. Clamp goalVelocity then advance the soft goal (ramp) for next tick */
        int32_t clampedVel = goalVelocity;
        if (clampedVel >  ratedVelocity) clampedVel =  ratedVelocity;
        if (clampedVel < -ratedVelocity) clampedVel = -ratedVelocity;
        CalcSoftGoal(clampedVel);
        softVelocity = goVelocity;
    }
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

  velocityAcc   = 50 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;  /* ramp step per tick */
  ratedVelocity = 20 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;  /* max speed: 20 rev/s */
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
    goalVelocity = -10000;  /* target: -10000 subdivisions/s (~-0.2 rev/s); adjust as needed */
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
