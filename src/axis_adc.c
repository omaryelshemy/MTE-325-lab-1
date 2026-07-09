#include "axis_adc.h"

#include "example_usart.h"
#include "xnucleoihm02a1_interface.h"

#define AXIS_ADC_CHANNEL ADC_CHANNEL_0
#define AXIS_ADC_MAX_COUNT 4095U
#define AXIS_ADC_RESOLUTION_BITS 12U
#define AXIS_ADC_VREF_MV 3300U
#define AXIS_ADC_SAMPLE_COUNT 8U

static uint16_t calibration_min = AXIS_ADC_MAX_COUNT;
static uint16_t calibration_max = 0U;
static uint8_t adc_ready = 0U;

static void Adc_Print(const char *text)
{
  USART_Transmit(&huart2, (uint8_t *)text);
}

static void Adc_PrintU32(uint32_t value)
{
  char buffer[11];
  uint8_t index = 0U;
  uint8_t write = 0U;
  uint32_t divisor = 1000000000UL;

  if (value == 0U)
  {
    Adc_Print("0");
    return;
  }

  while (divisor > 0U)
  {
    uint8_t digit = (uint8_t)(value / divisor);
    if (digit != 0U || write)
    {
      buffer[index++] = (char)('0' + digit);
      write = 1U;
    }
    value %= divisor;
    divisor /= 10U;
  }

  buffer[index] = '\0';
  Adc_Print(buffer);
}

static uint8_t Adc_ReadRaw(uint16_t *raw)
{
  uint32_t sum = 0U;
  uint8_t sample;

  if (!adc_ready)
  {
    return 0U;
  }

  for (sample = 0U; sample < AXIS_ADC_SAMPLE_COUNT; sample++)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
      return 0U;
    }
    if (HAL_ADC_PollForConversion(&hadc1, 10U) != HAL_OK)
    {
      HAL_ADC_Stop(&hadc1);
      return 0U;
    }

    sum += HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
  }

  *raw = (uint16_t)((sum + (AXIS_ADC_SAMPLE_COUNT / 2U)) / AXIS_ADC_SAMPLE_COUNT);
  return 1U;
}

static uint32_t Adc_RawToMillivolts(uint16_t raw)
{
  return ((uint32_t)raw * AXIS_ADC_VREF_MV + (AXIS_ADC_MAX_COUNT / 2U)) /
         AXIS_ADC_MAX_COUNT;
}

static uint32_t Adc_RawToPercent(uint16_t raw)
{
  return ((uint32_t)raw * 100U + (AXIS_ADC_MAX_COUNT / 2U)) /
         AXIS_ADC_MAX_COUNT;
}

void AxisAdc_Init(void)
{
  ADC_ChannelConfTypeDef config;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCKPRESCALER_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION12b;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1U;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = DISABLE;

  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Adc_Print("ADC A0 init failed.\r\n");
    adc_ready = 0U;
    return;
  }

  config.Channel = AXIS_ADC_CHANNEL;
  config.Rank = 1U;
  config.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  config.Offset = 0U;

  if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK)
  {
    Adc_Print("ADC A0 channel config failed.\r\n");
    adc_ready = 0U;
    return;
  }

  adc_ready = 1U;
  Adc_Print("ADC A0 active: PA0/ADC1_IN0, ");
  Adc_PrintU32(AXIS_ADC_RESOLUTION_BITS);
  Adc_Print("-bit, 0..");
  Adc_PrintU32(AXIS_ADC_MAX_COUNT);
  Adc_Print(" counts, Vref=");
  Adc_PrintU32(AXIS_ADC_VREF_MV);
  Adc_Print("mV.\r\n");
}

void AxisAdc_PrintStatusColumns(void)
{
  uint16_t raw;
  uint32_t millivolts;

  Adc_Print(" | ADC ");
  if (!Adc_ReadRaw(&raw))
  {
    Adc_Print("ERR");
    return;
  }

  if (raw < calibration_min)
  {
    calibration_min = raw;
  }
  if (raw > calibration_max)
  {
    calibration_max = raw;
  }

  millivolts = Adc_RawToMillivolts(raw);

  Adc_Print("raw=");
  Adc_PrintU32(raw);
  Adc_Print("/");
  Adc_PrintU32(AXIS_ADC_MAX_COUNT);
  Adc_Print(" mV=");
  Adc_PrintU32(millivolts);
  Adc_Print(" pct=");
  Adc_PrintU32(Adc_RawToPercent(raw));
  Adc_Print(" cal=");
  Adc_PrintU32(calibration_min);
  Adc_Print("-");
  Adc_PrintU32(calibration_max);
}
