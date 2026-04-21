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
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "stm32g0xx_hal_adc_ex.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "stm32g0xx_hal_def.h"
#include "battery_mgmt.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_CH_COUNT    4
#define BUFFER_LEN      1000U /* At 1kHz trigger: 2000 sets = 2s = 100 cycles of 50Hz */
#define FAST_CHARGE_THRESHOLD_VOLTAGE 14700U /* mV, threshold for fast charging */
#define FLOAT_VOLTAGE 13800U /* mV, example float voltage for maintenance phase */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
typedef enum {
  Battery_1_Current = 0,
  Battery_1_Voltage = 1,
  Battery_2_Current = 2,
  Battery_2_Voltage = 3
} ADC_Channel_t;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/*
 * Note: We cannot name a C variable `ADC1` because `ADC1` is a macro
 * (peripheral base/instance) in the device headers. Use `ADC1_value`
 * to hold the sampled ADC value instead.
 */
volatile uint16_t pwm16 = 0;
volatile uint32_t current1 = 0;
volatile uint32_t voltage1 = 0;
volatile uint32_t ADCcalFactor = 0; // To store ADC calibration factor for later use in calculations
volatile uint16_t constantCurrentLimit = 300; // mA, example value for fast charge limit
volatile uint16_t constantVoltCutoffCurrent = 20; // mA, example cutoff current for constant voltage phase
/* DMA buffer for ADC1 channels: order = IN0(BATT1_CURRENT), IN1(BATT1_VOLT), IN4(BATT2_CURRENT), IN5(BATT2_VOLT) */
volatile uint16_t ADCvals[ADC_CH_COUNT] = {0};
volatile uint16_t ADCaverages[ADC_CH_COUNT] = {0};     
uint8_t adcSetReady = 0;
uint8_t adcAverageReady = 0; // Flag to indicate averaged values are ready for processing
uint32_t Get_Current_Value(ADC_Channel_t channel);
uint32_t Get_Voltage_Value(ADC_Channel_t channel);
uint16_t Average_Out_Samples(ADC_Channel_t channel, uint16_t newSample, uint16_t bufferLen);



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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM14_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // Start PWM on TIM1 Channel 1
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // Start PWM on TIM1 Channel 1
  HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1); // Start PWM on TIM14 Channel 1 (PWM_2)
  if (HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK) {
    uint32_t cal = HAL_ADCEx_Calibration_GetValue(&hadc1); // 0..127
    ADCcalFactor = cal;
    // use ADCcalFactor in conversions or log it
  } else {
    printf("ADC calibration failed\n");
  }
  /* Start ADC in DMA mode (circular) to continuously fill adc_dma_buf
     Ensure MX_ADC1_Init() configured ScanConvMode, NbrOfConversion and DMAContinuousRequests. */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADCvals, 4) != HAL_OK)
  {
    Error_Handler();
  }
  
  printf("Battery tester started. Reading ADC values and updating PWM...\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (adcAverageReady)
    {
      adcAverageReady = 0; // Reset flag for next round
      current1 = Get_Current_Value(Battery_1_Current);
      printf("Battery 1 Current = %lumA\n", (unsigned long)current1);
      
      voltage1 = Get_Voltage_Value(Battery_1_Voltage);
      printf("Battery 1 Voltage = %lumV\n", (unsigned long)voltage1);

      if (voltage1 < FAST_CHARGE_THRESHOLD_VOLTAGE)
      {
        Fast_Charge_PWM_Profile(BATT1_PWM_Pin, constantCurrentLimit); // Implement this function to set PWM parameters for fast charging
        printf("Battery voltage below threshold, applying fast charge PWM profile.\n");
      }

      if (voltage1 >= FAST_CHARGE_THRESHOLD_VOLTAGE)
      {
        Constant_Voltage_PWM_Profile(BATT1_PWM_Pin, FAST_CHARGE_THRESHOLD_VOLTAGE); // Implement this function to set PWM parameters for constant voltage charging
      }

      if (current1<= constantVoltCutoffCurrent)
      {
        Maintain_Float_Voltage_PWM_Profile(BATT1_PWM_Pin, FLOAT_VOLTAGE); // Implement this function to set PWM parameters for maintaining float voltage
      }
      
      
      /*uint32_t tim1Arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
      uint32_t tim14Arr = __HAL_TIM_GET_AUTORELOAD(&htim14);
      uint32_t rawCurrent = ADCvals[Battery_1_Current];
      pwm16 = (uint16_t)((rawCurrent * tim1Arr) / 4095U);
      
      //HAL_Delay(500);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm16);
      // Inverse mapping for PWM_2: as ADC increases, PWM_2 decreases 
    uint16_t pwm2 = (uint16_t)(tim14Arr - ((rawCurrent * tim14Arr) / 4095U));
    __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, pwm2);*/
    }
    
    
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
uint32_t Get_Voltage_Value(ADC_Channel_t channel)
{
  const uint32_t maxVolt = 15110; // maximum measureable voltage in mV -reduced to 3.3v on pin with voltage divider, where R1= 20k and R2 = 5.6k
  const uint16_t ADCmax = 4095;
  const float multiplier = (float)maxVolt / (float)ADCmax;  // 14550/4095 = 3.55 mV per ADC count
  /* Read the averaged ADC value for the requested channel.*/
  uint32_t raw = (uint32_t)ADCaverages[channel];

  
  if (raw >= ADCmax)
  {
    return maxVolt;
  }
  
  uint32_t volts_mV = (uint32_t)lroundf((float)raw * multiplier);// *ADCcalFactor/1000U); // Apply calibration factor and convert to mV
  return volts_mV;

}
uint32_t Get_Current_Value(ADC_Channel_t channel)
{
  /* Conversion assumptions:
   * - ADC is 12-bit: 0..4095
   * - Current sensor zero-current offset = 2.4V before voltage divider 1.594 after voltage divider
   * - Sensitivity = 0.066mV/A = 66uV/A
   */
  const uint32_t maxVolt = 3300; // 3.3 in mV
  const uint16_t ADCmax = 4095;
  const uint32_t vRef = 1594;    //voltage on the ADC pin at 0A current in mV
   //before voltage divider 66mV = 1A, after voltage divider = 66 / (5v/3.3v) = 43.56 mV/A
  const float mvPerAmp = 43.56f;

  float offset = ((float)vRef)/(float)maxVolt * (float)ADCmax; //1978 (ADC value at 0A current)
  float scaleValue = ((mvPerAmp/(float)maxVolt) * (float)ADCmax); // 43.56/3300 * 4095 = 54.054 (ADC value change per Amp)

  uint16_t raw = ADCaverages[channel];
  float current = (raw - offset) / scaleValue;

 // Clamp to valid uint16_t range
  if (current < 0.0f) 
  {
    current = 0.0f;
  } 
  else if (current> 65535.0f) 
  {
    current = 65535.0f;
  }
  // Round to nearest and convert
  uint16_t milliAmps = (uint16_t)lroundf(current*1000U);

  /* Rounded integer amps */
  return (milliAmps); 

  
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc1)
  {
    for (int i = 0; i < ADC_CH_COUNT; i++)
    {
     
      uint16_t output = Average_Out_Samples(i, ADCvals[i], BUFFER_LEN);
      if (output != 0) // Buffer is ready with averaged samples
      {
        ADCaverages[i] = output;
        adcAverageReady = 1;
        /* quick GPIO toggle to detect samples ready */
        HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

      }
    }
    // adcSetCount++;        // optional: count sets, helps debug missed updates
  }

}

uint16_t Average_Out_Samples(ADC_Channel_t channel, uint16_t newSample, uint16_t bufferLen)
{
  static uint16_t index[ADC_CH_COUNT] = {0};
  static uint32_t sum[ADC_CH_COUNT] = {0};

  sum[channel] += newSample;
  index[channel]++;

  if (index[channel] >= bufferLen)
  {
    float a = (float)sum[channel] / (float)bufferLen;

    if (a < 0.0f)
    {
      a = 0.0f;
    }
    else if (a > 65535.0f)
    {
      a = 65535.0f;
    }

    uint16_t average = (uint16_t)lroundf(a);

    sum[channel] = 0;
    index[channel] = 0;

    return average;
  }

  return 0;
}

PUTCHAR_PROTOTYPE
{
  /* Place your implementation of fputc here */
  /* e.g. write a character to the USART1 and Loop until the end of transmission */
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);

  return ch;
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
