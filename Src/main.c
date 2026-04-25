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
#include "voltmeter_filter.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef enum
{
  DISPLAY_FILTER_RAW = 0,
  DISPLAY_FILTER_FIR,
  DISPLAY_FILTER_KALMAN
} display_filter_mode_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ADC_FULL_SCALE          4095U
#define ADC_REF_MV              3300U
#define FIXED_VDDA_MV           3316U
#define INPUT_SCALE_NUM         99U
#define INPUT_SCALE_DEN         2623U
#define INPUT_RANGE_X10MV       1000U
#define ADC_FILTER_SHIFT        3U
#define ADC_FAST_STEP_RAW       50U
#define VREFINT_MV              1210U
#define VDDA_MIN_MV             2500U
#define VDDA_MAX_MV             3600U
#define TEMP_V25_MV             760
#define TEMP_SLOPE_X10_MV       25
#define TEMP_AVG_SAMPLES        16U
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
static uint16_t waveform_fir_buf[UI_WAVE_SAMPLES];
static uint16_t waveform_kalman_buf[UI_WAVE_SAMPLES];
static uint32_t spectrum_bins[UI_SPECTRUM_BINS];
static volatile uint8_t adc_dma_half_ready = 0;
static volatile uint8_t adc_dma_full_ready = 0;
static uint32_t adc_offset_raw = 0;
static uint32_t filtered_adc_value = 0;
static uint32_t measured_vdda_mv = FIXED_VDDA_MV;
static int32_t measured_temperature_x10 = 250;
static uint8_t adc_filter_ready = 0;
static GPIO_PinState calibrate_last_state = GPIO_PIN_SET;
static GPIO_PinState filter_last_state = GPIO_PIN_SET;
static display_filter_mode_t display_filter_mode = DISPLAY_FILTER_RAW;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void gui_init(void);
static void gui_update(uint32_t adc_value, uint32_t voltage_x10mv);
static void gui_draw_bar(uint32_t voltage_x10mv);
static void gui_draw_waveform(uint16_t *raw_samples, uint16_t *fir_samples, uint16_t *kalman_samples, uint16_t length);
static void gui_draw_waveform_curve(uint16_t *samples, uint16_t length, uint16_t color);
static void gui_draw_spectrum(uint32_t *bins, uint8_t bin_count);
static void gui_draw_info(uint32_t adc_value);
static void gui_show_signed_x10(uint16_t x, uint16_t y, int32_t value_x10, uint16_t color);
static void process_adc_block(uint16_t *buffer, uint16_t length);
static void update_internal_measurements(void);
static void handle_calibration_button(uint32_t adc_value);
static void handle_filter_button(void);
static void toggle_display_filter(void);
static uint16_t *get_display_filter_samples(void);
static const char *get_display_filter_name(void);
static uint32_t filter_adc_value(uint32_t adc_value);
static uint32_t correct_adc_value(uint32_t adc_value);
static uint32_t calc_real_voltage_x10mv(uint32_t adc_voltage_mv);
static int32_t calc_temperature_x10(uint16_t temperature_raw, uint32_t vdda_mv);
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
	VM_Filter_Init();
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

    /* USER CODE BEGIN 3 */
    if (adc_dma_half_ready != 0U)
    {
      adc_dma_half_ready = 0U;
      process_adc_block(adc2_dma_buf, ADC_DMA_BUF_LEN / 2U);
    }

    if (adc_dma_full_ready != 0U)
    {
      adc_dma_full_ready = 0U;
      process_adc_block(&adc2_dma_buf[ADC_DMA_BUF_LEN / 2U], ADC_DMA_BUF_LEN / 2U);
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
  lcd_show_string(198, 48, 34, 12, 12, "0mV", UI_MUTED);
  lcd_show_string(262, 48, 46, 12, 12, "100mV", UI_MUTED);
  lcd_draw_rectangle(BAR_X - 1, BAR_Y - 1, BAR_X + BAR_WIDTH, BAR_Y + BAR_HEIGHT, UI_MUTED);

  lcd_show_string(WAVE_X, WAVE_Y - 16, 74, 12, 12, "Waveform", UI_TEXT);
  lcd_show_string(SPEC_X, SPEC_Y - 16, 74, 12, 12, "Spectrum", UI_TEXT);
  lcd_draw_rectangle(WAVE_X - 1, WAVE_Y - 1, WAVE_X + WAVE_W, WAVE_Y + WAVE_H, UI_MUTED);
  lcd_draw_rectangle(SPEC_X - 1, SPEC_Y - 1, SPEC_X + SPEC_W, SPEC_Y + SPEC_H, UI_MUTED);

  lcd_show_string(12, INFO_Y, 36, 12, 12, "AVG", UI_MUTED);
  lcd_show_string(68, INFO_Y, 42, 12, 12, "VDDA", UI_MUTED);
  lcd_show_string(132, INFO_Y, 42, 12, 12, "TEMP", UI_MUTED);
  lcd_show_string(200, INFO_Y, 42, 12, 12, "OFFS", UI_MUTED);
  lcd_show_string(266, INFO_Y, 36, 12, 12, "FLT", UI_MUTED);
}

static void gui_update(uint32_t adc_value, uint32_t voltage_x10mv)
{
  uint16_t voltage_color = voltage_x10mv > INPUT_RANGE_X10MV ? UI_WARN : UI_ACCENT;

  lcd_fill(83, 35, 192, 58, UI_BG);
  lcd_show_xnum(83, 35, voltage_x10mv / 10U, 3, 24, 0x80, voltage_color);
  lcd_show_char(119, 35, '.', 24, 0, voltage_color);
  lcd_show_xnum(131, 35, voltage_x10mv % 10U, 1, 24, 0x80, voltage_color);
  lcd_show_string(150, 39, 24, 16, 16, "mV", voltage_color);

  gui_draw_bar(voltage_x10mv);
  gui_draw_waveform(waveform_buf, waveform_fir_buf, waveform_kalman_buf, UI_WAVE_SAMPLES);
  gui_draw_spectrum(spectrum_bins, UI_SPECTRUM_BINS);
  gui_draw_info(adc_value);
}

static void gui_draw_bar(uint32_t voltage_x10mv)
{
  uint16_t fill_width;
  uint16_t bar_color = voltage_x10mv > INPUT_RANGE_X10MV ? UI_WARN : UI_BAR;

  if (voltage_x10mv > INPUT_RANGE_X10MV)
  {
    voltage_x10mv = INPUT_RANGE_X10MV;
  }

  fill_width = (uint16_t)((voltage_x10mv * BAR_WIDTH) / INPUT_RANGE_X10MV);

  if (fill_width > 0U)
  {
    lcd_fill(BAR_X, BAR_Y, BAR_X + fill_width - 1U, BAR_Y + BAR_HEIGHT - 1U, bar_color);
  }

  if (fill_width < BAR_WIDTH)
  {
    lcd_fill(BAR_X + fill_width, BAR_Y, BAR_X + BAR_WIDTH - 1U, BAR_Y + BAR_HEIGHT - 1U, UI_PANEL);
  }
}

static void gui_draw_waveform(uint16_t *raw_samples, uint16_t *fir_samples, uint16_t *kalman_samples, uint16_t length)
{
  lcd_fill(WAVE_X, WAVE_Y, WAVE_X + WAVE_W - 1U, WAVE_Y + WAVE_H - 1U, UI_BG);
  lcd_draw_hline(WAVE_X, WAVE_Y + WAVE_H / 2U, WAVE_W, UI_GRID);
  lcd_draw_hline(WAVE_X, WAVE_Y + WAVE_H / 4U, WAVE_W, UI_PANEL);
  lcd_draw_hline(WAVE_X, WAVE_Y + (WAVE_H * 3U) / 4U, WAVE_W, UI_PANEL);
  lcd_show_string(WAVE_X + 4U, WAVE_Y + 3U, 24, 12, 12, "RAW", UI_ACCENT);
  lcd_show_string(WAVE_X + 36U, WAVE_Y + 3U, 24, 12, 12, "FIR", GREEN);
  lcd_show_string(WAVE_X + 68U, WAVE_Y + 3U, 24, 12, 12, "KAL", MAGENTA);

  gui_draw_waveform_curve(raw_samples, length, UI_ACCENT);
  gui_draw_waveform_curve(fir_samples, length, GREEN);
  gui_draw_waveform_curve(kalman_samples, length, MAGENTA);
}

static void gui_draw_waveform_curve(uint16_t *samples, uint16_t length, uint16_t color)
{
  uint16_t i;
  uint16_t x0;
  uint16_t y0;
  uint16_t x1;
  uint16_t y1;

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
    lcd_draw_line(x0, y0, x1, y1, color);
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
  lcd_fill(12, INFO_Y + 15, 300, INFO_Y + 31, UI_BG);
  lcd_show_xnum(12, INFO_Y + 15, adc_value, 4, 16, 0x80, UI_ACCENT);
  lcd_show_xnum(68, INFO_Y + 15, measured_vdda_mv, 4, 16, 0x80, UI_ACCENT);
  gui_show_signed_x10(132, INFO_Y + 15, measured_temperature_x10, UI_ACCENT);
  lcd_show_xnum(200, INFO_Y + 15, adc_offset_raw, 4, 16, 0x80, UI_ACCENT);
  lcd_show_string(266, INFO_Y + 15, 48, 16, 16, (char *)get_display_filter_name(), UI_ACCENT);
}

static void gui_show_signed_x10(uint16_t x, uint16_t y, int32_t value_x10, uint16_t color)
{
  uint32_t abs_value;
  uint32_t integer;
  uint32_t decimal;

  if (value_x10 < 0)
  {
    lcd_show_char(x, y, '-', 16, 0, color);
    x += 8U;
    abs_value = (uint32_t)(-value_x10);
  }
  else
  {
    abs_value = (uint32_t)value_x10;
  }

  integer = abs_value / 10U;
  decimal = abs_value % 10U;

  if (integer > 99U)
  {
    lcd_show_xnum(x, y, integer, 3, 16, 0x80, color);
    lcd_show_char(x + 24U, y, '.', 16, 0, color);
    lcd_show_xnum(x + 32U, y, decimal, 1, 16, 0x80, color);
  }
  else
  {
    lcd_show_xnum(x, y, integer, 2, 16, 0x80, color);
    lcd_show_char(x + 16U, y, '.', 16, 0, color);
    lcd_show_xnum(x + 24U, y, decimal, 1, 16, 0x80, color);
  }
}

static void process_adc_block(uint16_t *buffer, uint16_t length)
{
  uint16_t i;
  uint16_t copy_len;
  uint16_t *average_samples;
  uint32_t sum = 0;
  uint32_t raw_average;
  uint32_t adc_value;
  uint32_t filtered_adc;
  uint32_t corrected_adc;
  uint32_t adc_voltage_mv;
  uint32_t voltage_x10mv;

  if (length == 0U)
  {
    return;
  }

  for (i = 0; i < length; i++)
  {
    sum += buffer[i];
  }
  raw_average = sum / length;
  sum = 0U;
  copy_len = length > UI_WAVE_SAMPLES ? UI_WAVE_SAMPLES : length;

  for (i = 0; i < copy_len; i++)
  {
    waveform_buf[i] = buffer[i];
  }

  while (copy_len < UI_WAVE_SAMPLES)
  {
    waveform_buf[copy_len++] = (uint16_t)raw_average;
  }

  VM_Filter_ProcessWaveforms(waveform_buf, waveform_fir_buf, waveform_kalman_buf, UI_WAVE_SAMPLES);
  handle_filter_button();
  average_samples = get_display_filter_samples();

  for (i = 0; i < UI_WAVE_SAMPLES; i++)
  {
    sum += average_samples[i];
  }

  adc_value = sum / UI_WAVE_SAMPLES;
  handle_calibration_button(adc_value);
  filtered_adc = filter_adc_value(adc_value);
  update_internal_measurements();
  corrected_adc = correct_adc_value(filtered_adc);
  analyze_spectrum(waveform_buf, UI_WAVE_SAMPLES, raw_average);
  adc_voltage_mv = (corrected_adc * measured_vdda_mv + (ADC_FULL_SCALE / 2U)) / ADC_FULL_SCALE;
  voltage_x10mv = calc_real_voltage_x10mv(adc_voltage_mv);
  gui_update(adc_value, voltage_x10mv);
}

static void update_internal_measurements(void)
{
  uint8_t i;
  uint8_t valid_count = 0;
  uint16_t temperature_raw;
  uint16_t vref_raw;
  uint32_t temperature_sum = 0;

  for (i = 0; i < TEMP_AVG_SAMPLES; i++)
  {
    if (adc1_read_internal(&temperature_raw, &vref_raw) == HAL_OK)
    {
      temperature_sum += temperature_raw;
      valid_count++;
    }
  }

  if (valid_count == 0U)
  {
    return;
  }

  measured_vdda_mv = FIXED_VDDA_MV;
  temperature_raw = (uint16_t)((temperature_sum + (valid_count / 2U)) / valid_count);
  measured_temperature_x10 = calc_temperature_x10(temperature_raw, measured_vdda_mv);
}

static void handle_calibration_button(uint32_t adc_value)
{
  GPIO_PinState state = HAL_GPIO_ReadPin(Calibrate_GPIO_Port, Calibrate_Pin);

  if ((state == GPIO_PIN_RESET) && (calibrate_last_state == GPIO_PIN_SET))
  {
    adc_offset_raw = adc_value;
    filtered_adc_value = adc_value;
    adc_filter_ready = 1U;
  }

  calibrate_last_state = state;
}

static void handle_filter_button(void)
{
  GPIO_PinState state = HAL_GPIO_ReadPin(Filter_GPIO_Port, Filter_Pin);

  if ((state == GPIO_PIN_RESET) && (filter_last_state == GPIO_PIN_SET))
  {
    toggle_display_filter();
  }

  filter_last_state = state;
}

static void toggle_display_filter(void)
{
  if (display_filter_mode == DISPLAY_FILTER_RAW)
  {
    display_filter_mode = DISPLAY_FILTER_FIR;
  }
  else if (display_filter_mode == DISPLAY_FILTER_FIR)
  {
    display_filter_mode = DISPLAY_FILTER_KALMAN;
  }
  else
  {
    display_filter_mode = DISPLAY_FILTER_RAW;
  }

  filtered_adc_value = 0U;
  adc_filter_ready = 0U;
}

static uint16_t *get_display_filter_samples(void)
{
  if (display_filter_mode == DISPLAY_FILTER_FIR)
  {
    return waveform_fir_buf;
  }

  if (display_filter_mode == DISPLAY_FILTER_KALMAN)
  {
    return waveform_kalman_buf;
  }

  return waveform_buf;
}

static const char *get_display_filter_name(void)
{
  if (display_filter_mode == DISPLAY_FILTER_FIR)
  {
    return "FIR";
  }

  if (display_filter_mode == DISPLAY_FILTER_KALMAN)
  {
    return "KAL";
  }

  return "RAW";
}

static uint32_t filter_adc_value(uint32_t adc_value)
{
  uint32_t delta;

  if (adc_filter_ready == 0U)
  {
    filtered_adc_value = adc_value;
    adc_filter_ready = 1U;
  }
  else
  {
    if (adc_value > filtered_adc_value)
    {
      delta = adc_value - filtered_adc_value;
    }
    else
    {
      delta = filtered_adc_value - adc_value;
    }

    if (delta > ADC_FAST_STEP_RAW)
    {
      filtered_adc_value = adc_value;
    }
    else
    {
      filtered_adc_value = ((filtered_adc_value * ((1U << ADC_FILTER_SHIFT) - 1U)) + adc_value) >> ADC_FILTER_SHIFT;
    }
  }

  return filtered_adc_value;
}

static uint32_t correct_adc_value(uint32_t adc_value)
{
  if (adc_value <= adc_offset_raw)
  {
    return 0U;
  }

  return adc_value - adc_offset_raw + 5;
}

static uint32_t calc_real_voltage_x10mv(uint32_t adc_voltage_mv)
{
  return (adc_voltage_mv * INPUT_SCALE_NUM * 10U + (INPUT_SCALE_DEN / 2U)) / INPUT_SCALE_DEN;
}

static int32_t calc_temperature_x10(uint16_t temperature_raw, uint32_t vdda_mv)
{
  int32_t vsense_mv;

  vsense_mv = (int32_t)(((uint32_t)temperature_raw * vdda_mv + (ADC_FULL_SCALE / 2U)) / ADC_FULL_SCALE);
  return 250 + ((vsense_mv - TEMP_V25_MV) * 100) / TEMP_SLOPE_X10_MV;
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
