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
#define ADC_SAMPLE_RATE_HZ      1000U
#define UI_WAVE_SAMPLES         100U
#define UI_SPECTRUM_BINS        9U
#define UI_BG                   WHITE
#define UI_TEXT                 DARKBLUE
#define UI_MUTED                GRAYBLUE
#define UI_ACCENT               BLUE
#define UI_WARN                 RED
#define UI_GRID                 LGRAY
#define UI_PANEL                0xEF7D
#define UI_BAR                  0x3D8E
#define TOP_H                   30U
#define BAR_X                   12U
#define BAR_Y                   61U
#define BAR_WIDTH               296U
#define BAR_HEIGHT              12U
#define WAVE_X                  12U
#define WAVE_Y                  91U
#define WAVE_W                  186U
#define WAVE_H                  86U
#define SPEC_X                  210U
#define SPEC_Y                  91U
#define SPEC_W                  98U
#define SPEC_H                  86U
#define INFO_Y                  193U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static uint16_t adc2_dma_buf[ADC_DMA_BUF_LEN];
static uint16_t waveform_buf[UI_WAVE_SAMPLES];
static uint32_t spectrum_bins[UI_SPECTRUM_BINS];
static volatile uint8_t adc_dma_half_ready = 0;
static volatile uint8_t adc_dma_full_ready = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void gui_init(void);
static void gui_update(uint32_t adc_value, uint32_t voltage_mv);
static void gui_draw_bar(uint32_t voltage_mv);
static void gui_draw_waveform(uint16_t *samples, uint16_t length);
static void gui_draw_spectrum(uint32_t *bins, uint8_t bin_count);
static void gui_draw_info(uint32_t adc_value);
static void process_adc_block(uint16_t *buffer, uint16_t length);
static void analyze_spectrum(uint16_t *samples, uint16_t length, uint32_t mean);
static uint32_t goertzel_magnitude(uint16_t *samples, uint16_t length, uint32_t mean, int32_t coeff_q15);
static uint32_t isqrt64(uint64_t value);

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

	lcd_init(1);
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
  g_back_color = UI_BG;
  lcd_clear(UI_BG);

  lcd_fill(0, 0, lcddev.width - 1, TOP_H - 1, DARKBLUE);
  lcd_show_string(10, 8, 160, 16, 16, "ADC2 Voltage Monitor", WHITE);
  lcd_show_string(238, 8, 72, 16, 16, "1kSa/s", WHITE);

  lcd_show_string(12, 39, 60, 16, 16, "Voltage", UI_TEXT);
  lcd_show_string(198, 34, 90, 12, 12, "Input Range", UI_MUTED);
  lcd_show_string(198, 48, 28, 12, 12, "0V", UI_MUTED);
  lcd_show_string(270, 48, 38, 12, 12, "3.3V", UI_MUTED);
  lcd_draw_rectangle(BAR_X - 1, BAR_Y - 1, BAR_X + BAR_WIDTH, BAR_Y + BAR_HEIGHT, UI_MUTED);

  lcd_show_string(WAVE_X, WAVE_Y - 16, 74, 12, 12, "Waveform", UI_TEXT);
  lcd_show_string(SPEC_X, SPEC_Y - 16, 74, 12, 12, "Spectrum", UI_TEXT);
  lcd_draw_rectangle(WAVE_X - 1, WAVE_Y - 1, WAVE_X + WAVE_W, WAVE_Y + WAVE_H, UI_MUTED);
  lcd_draw_rectangle(SPEC_X - 1, SPEC_Y - 1, SPEC_X + SPEC_W, SPEC_Y + SPEC_H, UI_MUTED);

  lcd_show_string(12, INFO_Y, 64, 12, 12, "ADC raw", UI_MUTED);
  lcd_show_string(112, INFO_Y, 48, 12, 12, "CH", UI_MUTED);
  lcd_show_string(174, INFO_Y, 42, 12, 12, "PIN", UI_MUTED);
  lcd_show_string(235, INFO_Y, 42, 12, 12, "Fs", UI_MUTED);
  lcd_show_string(112, INFO_Y + 15, 60, 16, 16, "ADC2", UI_ACCENT);
  lcd_show_string(174, INFO_Y + 15, 40, 16, 16, "PA0", UI_ACCENT);
  lcd_show_string(235, INFO_Y + 15, 54, 16, 16, "1000", UI_ACCENT);
}

static void gui_update(uint32_t adc_value, uint32_t voltage_mv)
{
  uint16_t voltage_color = voltage_mv > 3000U ? UI_WARN : UI_ACCENT;

  lcd_fill(83, 35, 185, 58, UI_BG);
  lcd_show_xnum(83, 35, voltage_mv / 1000U, 1, 24, 0x80, voltage_color);
  lcd_show_char(95, 35, '.', 24, 0, voltage_color);
  lcd_show_xnum(107, 35, voltage_mv % 1000U, 3, 24, 0x80, voltage_color);
  lcd_show_string(148, 39, 18, 16, 16, "V", voltage_color);

  gui_draw_bar(voltage_mv);
  gui_draw_waveform(waveform_buf, UI_WAVE_SAMPLES);
  gui_draw_spectrum(spectrum_bins, UI_SPECTRUM_BINS);
  gui_draw_info(adc_value);
}

static void gui_draw_bar(uint32_t voltage_mv)
{
  uint16_t fill_width;
  uint16_t bar_color = voltage_mv > 3000U ? UI_WARN : UI_BAR;

  if (voltage_mv > ADC_REF_MV)
  {
    voltage_mv = ADC_REF_MV;
  }

  fill_width = (uint16_t)((voltage_mv * BAR_WIDTH) / ADC_REF_MV);

  if (fill_width > 0U)
  {
    lcd_fill(BAR_X, BAR_Y, BAR_X + fill_width - 1U, BAR_Y + BAR_HEIGHT - 1U, bar_color);
  }

  if (fill_width < BAR_WIDTH)
  {
    lcd_fill(BAR_X + fill_width, BAR_Y, BAR_X + BAR_WIDTH - 1U, BAR_Y + BAR_HEIGHT - 1U, UI_PANEL);
  }
}

static void gui_draw_waveform(uint16_t *samples, uint16_t length)
{
  uint16_t i;
  uint16_t x0;
  uint16_t y0;
  uint16_t x1;
  uint16_t y1;

  lcd_fill(WAVE_X, WAVE_Y, WAVE_X + WAVE_W - 1U, WAVE_Y + WAVE_H - 1U, UI_BG);
  lcd_draw_hline(WAVE_X, WAVE_Y + WAVE_H / 2U, WAVE_W, UI_GRID);
  lcd_draw_hline(WAVE_X, WAVE_Y + WAVE_H / 4U, WAVE_W, UI_PANEL);
  lcd_draw_hline(WAVE_X, WAVE_Y + (WAVE_H * 3U) / 4U, WAVE_W, UI_PANEL);

  if (length < 2U)
  {
    return;
  }

  x0 = WAVE_X;
  y0 = WAVE_Y + WAVE_H - 1U - (uint16_t)(((uint32_t)samples[0] * (WAVE_H - 2U)) / ADC_FULL_SCALE);

  for (i = 1; i < length; i++)
  {
    x1 = WAVE_X + (uint16_t)(((uint32_t)i * (WAVE_W - 1U)) / (length - 1U));
    y1 = WAVE_Y + WAVE_H - 1U - (uint16_t)(((uint32_t)samples[i] * (WAVE_H - 2U)) / ADC_FULL_SCALE);
    lcd_draw_line(x0, y0, x1, y1, UI_ACCENT);
    x0 = x1;
    y0 = y1;
  }
}

static void gui_draw_spectrum(uint32_t *bins, uint8_t bin_count)
{
  uint8_t i;
  uint32_t max_power = 1;
  uint16_t bar_w;
  uint16_t x;
  uint16_t bar_h;

  lcd_fill(SPEC_X, SPEC_Y, SPEC_X + SPEC_W - 1U, SPEC_Y + SPEC_H - 1U, UI_BG);
  lcd_draw_hline(SPEC_X, SPEC_Y + SPEC_H - 1U, SPEC_W, UI_GRID);

  for (i = 0; i < bin_count; i++)
  {
    if (bins[i] > max_power)
    {
      max_power = bins[i];
    }
  }

  bar_w = (SPEC_W - 12U) / bin_count;

  for (i = 0; i < bin_count; i++)
  {
    bar_h = (uint16_t)((bins[i] * (SPEC_H - 8U)) / max_power);
    if (bar_h > 0U)
    {
      x = SPEC_X + 6U + i * bar_w;
            lcd_fill(x,
               SPEC_Y + SPEC_H - 1U - bar_h,
               x + bar_w - 3U,
               SPEC_Y + SPEC_H - 2U,
               i == 0U ? UI_ACCENT : (i == 1U ? UI_WARN : UI_BAR));
    }
  }
}

static void gui_draw_info(uint32_t adc_value)
{
  lcd_fill(12, INFO_Y + 15, 74, INFO_Y + 31, UI_BG);
  lcd_show_xnum(12, INFO_Y + 15, adc_value, 4, 16, 0x80, UI_ACCENT);
}

static void process_adc_block(uint16_t *buffer, uint16_t length)
{
  uint16_t i;
  uint16_t copy_len;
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
  copy_len = length > UI_WAVE_SAMPLES ? UI_WAVE_SAMPLES : length;

  for (i = 0; i < copy_len; i++)
  {
    waveform_buf[i] = buffer[i];
  }

  while (copy_len < UI_WAVE_SAMPLES)
  {
    waveform_buf[copy_len++] = (uint16_t)adc_value;
  }

  analyze_spectrum(waveform_buf, UI_WAVE_SAMPLES, adc_value);
  voltage_mv = (adc_value * ADC_REF_MV + (ADC_FULL_SCALE / 2U)) / ADC_FULL_SCALE;
  gui_update(adc_value, voltage_mv);
}

static void analyze_spectrum(uint16_t *samples, uint16_t length, uint32_t mean)
{
  uint8_t i;
  static const int32_t coeffs_q15[UI_SPECTRUM_BINS - 1U] = {
    62328, 53020, 38521, 20264, 0, -20264, -38521, -53020
  };

  spectrum_bins[0] = mean;

  for (i = 1; i < UI_SPECTRUM_BINS; i++)
  {
    spectrum_bins[i] = goertzel_magnitude(samples, length, mean, coeffs_q15[i - 1U]);
  }
}

static uint32_t goertzel_magnitude(uint16_t *samples, uint16_t length, uint32_t mean, int32_t coeff_q15)
{
  uint16_t i;
  int32_t q0;
  int32_t q1 = 0;
  int32_t q2 = 0;
  int64_t power;
  uint32_t magnitude;

  if (length == 0U)
  {
    return 0;
  }

  for (i = 0; i < length; i++)
  {
    q0 = (int32_t)samples[i] - (int32_t)mean + (int32_t)(((int64_t)coeff_q15 * q1) >> 15) - q2;
    q2 = q1;
    q1 = q0;
  }

  power = (int64_t)q1 * q1 + (int64_t)q2 * q2 - (((int64_t)coeff_q15 * q1 * q2) >> 15);

  if (power <= 0)
  {
    return 0;
  }

  magnitude = isqrt64((uint64_t)power);
  return (2U * magnitude) / length;
}

static uint32_t isqrt64(uint64_t value)
{
  uint64_t bit = 1ULL << 62;
  uint64_t result = 0;

  while (bit > value)
  {
    bit >>= 2;
  }

  while (bit != 0U)
  {
    if (value >= result + bit)
    {
      value -= result + bit;
      result = (result >> 1) + bit;
    }
    else
    {
      result >>= 1;
    }

    bit >>= 2;
  }

  return (uint32_t)result;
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
