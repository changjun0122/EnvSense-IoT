#include "dht11.h"
#include "board_config.h"
#include "tim.h"

#define DHT11_EDGE_MAX 83 /* 响应 3 沿 + 40 位×2 沿 */

static volatile uint16_t s_cap[DHT11_EDGE_MAX];
static volatile uint8_t s_cap_count;
static volatile uint8_t s_cap_done;
static uint8_t s_capturing;
static uint32_t s_phase_ms;

static void DHT11_SetOutput(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin = DHT11_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

static void DHT11_SetInput(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin = DHT11_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

/* 每次跳变由硬件锁存计数，中断里只记录并翻转捕获极性 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM1)
  {
    return;
  }

  if (s_cap_count < DHT11_EDGE_MAX)
  {
    s_cap[s_cap_count++] = (uint16_t)HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
  }

  TIM1->CCER ^= TIM_CCER_CC1P; /* 翻转捕获极性：上升↔下降 */

  if (s_cap_count >= DHT11_EDGE_MAX)
  {
    HAL_TIM_IC_Stop_IT(&htim1, TIM_CHANNEL_1);
    s_cap_done = 1;
  }
}

void DHT11_Init(void)
{
  DHT11_SetInput();
}

void DHT11_Start(uint32_t now)
{
  /* 预置开漏输出为低，然后开始计时。 */
  HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET);
  DHT11_SetOutput();
  s_phase_ms = now;
  s_capturing = 0;
}

DHT11_Status_t DHT11_Poll(uint32_t now, DHT11_Data_t *data)
{
  uint8_t buf[5] = {0};
  uint8_t i;

  if (!s_capturing)
  {
    if (now - s_phase_ms < 20U)
    {
      return DHT11_BUSY;
    }

    s_cap_count = 0;
    s_cap_done = 0;
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_CC1 | TIM_FLAG_CC1OF);
    TIM1->CCER |= TIM_CCER_CC1P;
    if (HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
      DHT11_SetInput();
      return DHT11_ERROR;
    }
    DHT11_SetInput();
    s_phase_ms = now;
    s_capturing = 1;
    return DHT11_BUSY;
  }

  if (!s_cap_done && now - s_phase_ms < 8U)
  {
    return DHT11_BUSY;
  }
  HAL_TIM_IC_Stop_IT(&htim1, TIM_CHANNEL_1);
  if (!s_cap_done || __HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_CC1OF))
  {
    return DHT11_ERROR;
  }

  for (i = 0; i < 40; i++)
  {
    uint16_t t = (uint16_t)(s_cap[2 * i + 4] - s_cap[2 * i + 3]);

    if (t < 15U || t > 90U || (t > 40U && t < 50U))
    {
      return DHT11_ERROR;
    }

    buf[i / 8] = (uint8_t)(buf[i / 8] << 1);
    if (t > 40)
    {
      buf[i / 8] |= 0x01;
    }
  }

  if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
  {
    return DHT11_ERROR;
  }

  data->humi_int = buf[0];
  data->humi_dec = buf[1];
  data->temp_int = buf[2];
  data->temp_dec = buf[3];

  return DHT11_OK;
}
