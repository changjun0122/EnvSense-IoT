#include "adc_sensor.h"
#include "adc.h"
#include "main.h"

#define ADC_CH_NUM   3
#define FILTER_LEN   8

/* [0]=IN4 电流  [1]=IN7 光敏  [2]=IN9 MQ-2 烟雾 */
static DMA_HandleTypeDef hdma_adc1;
static volatile uint16_t adc_dma_buf[2 * ADC_CH_NUM];
static uint32_t adc_sum[ADC_CH_NUM];
static uint16_t adc_avg[ADC_CH_NUM];
static uint8_t adc_count;
static uint8_t adc_valid;

void ADC_Sensor_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();

  hdma_adc1.Instance = DMA1_Channel1;
  hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma_adc1.Init.Mode = DMA_CIRCULAR;
  hdma_adc1.Init.Priority = DMA_PRIORITY_LOW;
  if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)adc_dma_buf, 2 * ADC_CH_NUM) != HAL_OK)
  {
    Error_Handler();
  }

  /* 只需 DMA 硬件循环搬运，不产生 CPU 中断 */
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
}

void ADC_Sensor_Sample(void)
{
  uint16_t snapshot[ADC_CH_NUM];
  uint8_t i;
  uint8_t start;

  if (__HAL_DMA_GET_FLAG(&hdma_adc1, DMA_FLAG_TE1) ||
      !__HAL_DMA_GET_FLAG(&hdma_adc1, DMA_FLAG_HT1 | DMA_FLAG_TC1))
  {
    adc_valid = 0;
    adc_count = 0;
    for (i = 0; i < ADC_CH_NUM; i++)
    {
      adc_sum[i] = 0;
    }
    return;
  }

  __HAL_DMA_CLEAR_FLAG(&hdma_adc1, DMA_FLAG_HT1 | DMA_FLAG_TC1);
  start = (__HAL_DMA_GET_COUNTER(&hdma_adc1) > ADC_CH_NUM) ? ADC_CH_NUM : 0;
  /* DMA 正在写一组时，只读取已经完成的另一组。 */
  for (i = 0; i < ADC_CH_NUM; i++)
  {
    snapshot[i] = adc_dma_buf[start + i];
  }
  if (__HAL_DMA_GET_FLAG(&hdma_adc1, DMA_FLAG_HT1 | DMA_FLAG_TC1) ||
      (__HAL_DMA_GET_COUNTER(&hdma_adc1) > ADC_CH_NUM) != (start != 0))
  {
    return;
  }
  for (i = 0; i < ADC_CH_NUM; i++)
  {
    adc_sum[i] += snapshot[i];
  }

  adc_count++;
  if (adc_count >= FILTER_LEN)
  {
    for (i = 0; i < ADC_CH_NUM; i++)
    {
      adc_avg[i] = (uint16_t)(adc_sum[i] / FILTER_LEN);
      adc_sum[i] = 0;
    }
    adc_count = 0;
    adc_valid = 1;
  }
}

uint8_t ADC_Sensor_IsValid(void)
{
  return adc_valid;
}

uint16_t ADC_Sensor_GetRaw(uint8_t index)
{
  if (index >= ADC_CH_NUM)
  {
    return 0;
  }
  return adc_avg[index];
}

uint16_t ADC_Sensor_GetLight(void)
{
  /* 光敏 AO 越大越暗，换算成亮度百分比 */
  uint32_t percent = (uint32_t)adc_avg[1] * 100U / 4095U;
  return (uint16_t)(100U - percent);
}

uint16_t ADC_Sensor_GetSmoke(void)
{
  /* MQ-2 的 AO 经分压进入 ADC，此值为相对读数。 */
  return (uint16_t)((uint32_t)adc_avg[2] * 100U / 4095U);
}

uint16_t ADC_Sensor_GetAir(void)
{
  /* 保留云端空气指数的原有方向。 */
  return 100U - ADC_Sensor_GetSmoke();
}

uint16_t ADC_Sensor_GetCurrentMa(void)
{
  /* INA180A3 的 100 V/V 增益与 10 mΩ 分流电阻给出 1 V/A。 */
  return (uint16_t)((uint32_t)adc_avg[0] * 3300U / 4095U);
}
