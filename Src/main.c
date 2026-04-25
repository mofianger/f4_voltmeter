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
#include "tim.h"
#include "gpio.h"
#include "fsmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "lcd.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ADC_FULL_SCALE          4095U
#define ADC_REF_MV              3300U
#define ADC_DMA_BUF_LEN         200U
#define GUI_REFRESH_MS          200U
#define BAR_X                   30U
#define BAR_Y                   174U
#define BAR_WIDTH               260U
#define BAR_HEIGHT              22U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static uint16_t adc2_dma_buf[ADC_DMA_BUF_LEN];
static volatile uint8_t adc_dma_half_ready = 0;
static volatile uint8_t adc_dma_full_ready = 0;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void gui_init(void);
static void gui_update(uint32_t adc_value, uint32_t voltage_mv);
static void gui_draw_bar(uint32_t voltage_mv);
static void process_adc_block(uint16_t *buffer, uint16_t length);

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
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_FSMC_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

	lcd_init(0);
	gui_init();

	if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_dma_buf, ADC_DMA_BUF_LEN) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
	{
		Error_Handler();
	}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

		if (adc_dma_half_ready != 0)
		{
			adc_dma_half_ready = 0;
			process_adc_block(&adc2_dma_buf[0], ADC_DMA_BUF_LEN / 2U);
		}

		if (adc_dma_full_ready != 0)
		{
			adc_dma_full_ready = 0;
			process_adc_block(&adc2_dma_buf[ADC_DMA_BUF_LEN / 2U], ADC_DMA_BUF_LEN / 2U);
		}

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

static void gui_init(void)
{
  g_back_color = WHITE;
  lcd_clear(WHITE);

  lcd_fill(0, 0, lcddev.width - 1, 38, DARKBLUE);
  lcd_show_string(18, 11, 220, 16, 16, "STM32F407 ADC2 Voltmeter", WHITE);

  lcd_draw_rectangle(18, 52, lcddev.width - 19, 141, LGRAYBLUE);
  lcd_show_string(30, 66, 78, 16, 16, "Voltage", DARKBLUE);
  lcd_show_string(236, 104, 24, 32, 32, "V", DARKBLUE);

  lcd_show_string(30, 150, 100, 16, 16, "Input range", GRAYBLUE);
  lcd_show_string(30, 205, 72, 16, 16, "0.00V", GRAYBLUE);
  lcd_show_string(236, 205, 72, 16, 16, "3.30V", GRAYBLUE);
  lcd_draw_rectangle(BAR_X - 1, BAR_Y - 1, BAR_X + BAR_WIDTH, BAR_Y + BAR_HEIGHT, GRAYBLUE);

  lcd_show_string(30, 235, 80, 16, 16, "ADC raw", DARKBLUE);
  lcd_show_string(30, 260, 80, 16, 16, "Channel", DARKBLUE);
  lcd_show_string(134, 260, 80, 16, 16, "ADC2 IN0", BLUE);
  lcd_show_string(30, 285, 80, 16, 16, "Pin", DARKBLUE);
  lcd_show_string(134, 285, 48, 16, 16, "PA0", BLUE);
}

static void gui_update(uint32_t adc_value, uint32_t voltage_mv)
{
  uint16_t voltage_color = voltage_mv > 3000U ? RED : BLUE;

  lcd_fill(56, 96, 226, 128, WHITE);
  lcd_show_xnum(56, 96, voltage_mv / 1000U, 1, 32, 0x80, voltage_color);
  lcd_show_char(72, 96, '.', 32, 0, voltage_color);
  lcd_show_xnum(88, 96, voltage_mv % 1000U, 3, 32, 0x80, voltage_color);

  lcd_fill(134, 232, 230, 248, WHITE);
  lcd_show_xnum(134, 232, adc_value, 4, 16, 0x80, BLUE);

  gui_draw_bar(voltage_mv);
}

static void gui_draw_bar(uint32_t voltage_mv)
{
  uint16_t fill_width;
  uint16_t bar_color;

  if (voltage_mv > ADC_REF_MV)
  {
    voltage_mv = ADC_REF_MV;
  }

  fill_width = (uint16_t)((voltage_mv * BAR_WIDTH) / ADC_REF_MV);
  bar_color = voltage_mv > 3000U ? RED : GREEN;

  if (fill_width > 0U)
  {
    lcd_fill(BAR_X, BAR_Y, BAR_X + fill_width - 1U, BAR_Y + BAR_HEIGHT - 1U, bar_color);
  }

  if (fill_width < BAR_WIDTH)
  {
    lcd_fill(BAR_X + fill_width, BAR_Y, BAR_X + BAR_WIDTH - 1U, BAR_Y + BAR_HEIGHT - 1U, LGRAY);
  }
}


static void process_adc_block(uint16_t *buffer, uint16_t length)
{
  uint16_t i;
  uint32_t sum = 0;
  uint32_t adc_value;
  uint32_t voltage_mv;

  if (length == 0U)
  {
    return;
  }

  for (i = 0; i < length; i++)
  {
    sum += buffer[i];
  }

  adc_value = sum / length;
  voltage_mv = (adc_value * ADC_REF_MV + (ADC_FULL_SCALE / 2U)) / ADC_FULL_SCALE;
  gui_update(adc_value, voltage_mv);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC2)
  {
    adc_dma_half_ready = 1;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC2)
  {
    adc_dma_full_ready = 1;
  }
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

#ifdef  USE_FULL_ASSERT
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
