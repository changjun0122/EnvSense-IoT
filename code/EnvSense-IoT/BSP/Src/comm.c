#include "comm.h"
#include "app.h"
#include "usart.h"
#include "board_config.h"
#include <string.h>

#define ESP_RX_SIZE 256U
#define ESP_TX_SIZE 512U
#define VOICE_RX_SIZE 16U

typedef struct
{
  uint16_t size;
  volatile uint16_t head;
  volatile uint16_t tail;
  uint8_t *buf;
  uint8_t byte;
} CommRx_t;

static uint8_t s_esp_buf[ESP_RX_SIZE];
static uint8_t s_voice_buf[VOICE_RX_SIZE];
static uint32_t s_voice_ms[VOICE_RX_SIZE];
static CommRx_t s_esp_rx = {.size = ESP_RX_SIZE, .buf = s_esp_buf};
static CommRx_t s_voice_rx = {.size = VOICE_RX_SIZE, .buf = s_voice_buf};
static volatile uint8_t s_voice_overflow;
static volatile uint8_t s_esp_gap;
static uint8_t s_esp_tx_buf[ESP_TX_SIZE];
static volatile uint16_t s_esp_tx_head;
static volatile uint16_t s_esp_tx_tail;
static volatile uint16_t s_esp_tx_active;
static volatile uint32_t s_esp_rx_count;

static void Comm_Push(CommRx_t *rx, uint8_t data)
{
  uint16_t head = rx->head;
  uint16_t next = (uint16_t)(head + 1U);
  if (next == rx->size)
  {
    next = 0;
  }

  if (next != rx->tail)
  {
    rx->buf[head] = data;
    rx->head = next;
  }
  else if (rx == &s_voice_rx)
  {
    s_voice_overflow = 1;
  }
  else
  {
    s_esp_gap = 1;
  }
}

static uint8_t Comm_Pop(CommRx_t *rx, uint8_t *data)
{
  uint16_t tail = rx->tail;
  if (rx->head == tail)
  {
    return 0;
  }

  *data = rx->buf[tail++];
  rx->tail = (tail == rx->size) ? 0 : tail;
  return 1;
}

void Comm_Init(void)
{
  if (HAL_UART_Receive_IT(&huart2, &s_esp_rx.byte, 1) != HAL_OK ||
      HAL_UART_Receive_IT(&huart3, &s_voice_rx.byte, 1) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_GPIO_WritePin(WIFI_START_PORT, WIFI_START_PIN, GPIO_PIN_SET);
}

/* 从队尾开始发送一段连续内存，完成中断后才释放这段数据。 */
static HAL_StatusTypeDef Comm_EspStartTx(void)
{
  uint16_t head = s_esp_tx_head;
  uint16_t tail = s_esp_tx_tail;
  uint16_t length = (head >= tail) ? (uint16_t)(head - tail) : (uint16_t)(ESP_TX_SIZE - tail);
  HAL_StatusTypeDef status;

  if (length == 0U)
  {
    return HAL_OK;
  }

  status = HAL_UART_Transmit_IT(&huart2, &s_esp_tx_buf[tail], length);
  if (status == HAL_OK)
  {
    s_esp_tx_active = length;
  }
  return status;
}

uint8_t Comm_EspWrite(const uint8_t *data, uint16_t length)
{
  uint16_t head = s_esp_tx_head;
  uint16_t tail = s_esp_tx_tail;
  uint16_t free = (tail + ESP_TX_SIZE - head - 1U) % ESP_TX_SIZE;
  uint16_t first = ESP_TX_SIZE - head;
  uint32_t primask;

  if (data == NULL || length == 0U || length > free)
  {
    return 0;
  }

  if (first > length)
  {
    first = length;
  }
  memcpy(&s_esp_tx_buf[head], data, first);
  memcpy(s_esp_tx_buf, data + first, length - first);

  /* 主循环是唯一生产者。复制完成后再让中断看到新的队头。 */
  primask = __get_PRIMASK();
  __disable_irq();
  s_esp_tx_head = (head + length) % ESP_TX_SIZE;
  if (s_esp_tx_active == 0U && Comm_EspStartTx() != HAL_OK)
  {
    s_esp_tx_head = head;
    __set_PRIMASK(primask);
    return 0;
  }
  __set_PRIMASK(primask);
  return 1;
}

uint8_t Comm_EspTxBusy(void)
{
  return s_esp_tx_tail != s_esp_tx_head;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2 && s_esp_tx_active != 0U)
  {
    s_esp_tx_tail = (s_esp_tx_tail + s_esp_tx_active) % ESP_TX_SIZE;
    s_esp_tx_active = 0;
    Comm_EspStartTx();
  }
}

int8_t Comm_EspRead(uint8_t *byte)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (s_esp_gap)
  {
    s_esp_rx.tail = s_esp_rx.head;
    s_esp_gap = 0;
    __set_PRIMASK(primask);
    return -1;
  }
  __set_PRIMASK(primask);
  return Comm_Pop(&s_esp_rx, byte);
}

uint32_t Comm_EspRxCount(void)
{
  return s_esp_rx_count;
}

uint8_t Comm_VoiceRead(uint8_t *byte, uint32_t *arrival_ms)
{
  uint16_t tail = s_voice_rx.tail;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (s_voice_overflow)
  {
    /* 丢字节后整批作废，避免把残留的字节当成孤立命令。 */
    s_voice_rx.tail = s_voice_rx.head;
    s_voice_overflow = 0;
    *byte = 0;
    *arrival_ms = HAL_GetTick();
    __set_PRIMASK(primask);
    return 1;
  }
  __set_PRIMASK(primask);

  if (s_voice_rx.head == tail)
  {
    return 0;
  }

  *arrival_ms = s_voice_ms[tail];
  return Comm_Pop(&s_voice_rx, byte);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  /* 出错时 HAL 仍可能先通知接收完成，随后由错误回调统一恢复。 */
  if (huart->ErrorCode != HAL_UART_ERROR_NONE)
  {
    return;
  }

  if (huart->Instance == USART2)
  {
    s_esp_rx_count++;
    Comm_Push(&s_esp_rx, s_esp_rx.byte);
    HAL_UART_Receive_IT(huart, &s_esp_rx.byte, 1);
  }
  else if (huart->Instance == USART3)
  {
    s_voice_ms[s_voice_rx.head] = HAL_GetTick();
    Comm_Push(&s_voice_rx, s_voice_rx.byte);
    HAL_UART_Receive_IT(huart, &s_voice_rx.byte, 1);
  }
  App_NotifyRxFromISR();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2 && huart->Instance != USART3)
  {
    return;
  }

  if (huart->Instance == USART2)
  {
    s_esp_gap = 1;
  }
  else
  {
    s_voice_ms[s_voice_rx.head] = HAL_GetTick();
    Comm_Push(&s_voice_rx, 0);
  }

  if (huart->RxState != HAL_UART_STATE_READY)
  {
    HAL_UART_AbortReceive(huart);
  }
  /* STM32F1 读取 SR 和 DR，清除尚未释放的接收错误标志。 */
  __HAL_UART_CLEAR_OREFLAG(huart);
  HAL_UART_Receive_IT(huart, (huart->Instance == USART2) ? &s_esp_rx.byte : &s_voice_rx.byte, 1);
}
