#include "app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include "tim.h"
#include "oled.h"
#include "dht11.h"
#include "adc_sensor.h"
#include "actuator.h"
#include "comm.h"
#include "gizwits_product.h"
#include "gizwits_protocol.h"

/* OLED_Font.h 中文字模索引 */
#define CN_WEN    0
#define CN_SHI    1
#define CN_DU     2
#define CN_LIANG  3
#define CN_YAN    4
#define CN_WU     5
#define CN_DIAN   6
#define CN_LIU    7

#define DISPLAY_INVALID  (-1)
#define DISPLAY_UNDRAWN  (-2)

#define FAN_ON_C           28U
#define FAN_OFF_C          25U
#define HUMIDIFIER_ON_PCT  45U
#define HUMIDIFIER_OFF_PCT 55U

/* 模拟报警的阈值，烟雾单位与 OLED 一致。 */
#define FIRE_TEMP_ON_C       40U
#define FIRE_TEMP_OFF_C      38U
#define FIRE_SMOKE_ON_PCT    50U
#define FIRE_SMOKE_OFF_PCT   45U
#define FIRE_CONFIRM_MS      2500U
/* 演示时为 MQ-2 留出 2 分钟上电稳定时间。 */
#define FIRE_SETTLE_MS       120000U
#define PAIRING_HOLD_MS      3000U

volatile uint32_t g_ms;

static uint32_t s_last_sample;
static uint32_t s_last_dht;
static QueueHandle_t commands;
static TaskHandle_t comm_task;
static void SensorTask(void *arg);
static void ControlTask(void *arg);
static void CommTask(void *arg);
static void DisplayTask(void *arg);

/* Watch in the debugger. Units are 32-bit words, not bytes. */
volatile UBaseType_t stack_free_words[4];
static uint32_t s_last_giz;
static volatile uint8_t s_pairing_pending;

static uint8_t s_voice_pending;
static uint8_t s_voice_cmd;
static uint32_t s_voice_arrive_ms;
static uint8_t s_voice_seen;

static uint8_t s_temp;
static uint8_t s_humi;
static uint8_t s_dht_valid;
static uint8_t s_dht_busy;
static uint8_t s_manual_buzzer;
static uint8_t s_fan_manual_before_sample;
static uint8_t s_humi_manual_before_sample;
static void App_Command(uint8_t cmd);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    g_ms++;
  }
}

/* 只在自动需求变化时操作继电器，手动控制不会被相同读数覆盖。 */
static void App_UpdateClimate(void)
{
  enum { UNKNOWN, OFF, ON };
  static uint8_t fan_request = UNKNOWN;
  static uint8_t humidifier_request = UNKNOWN;
  uint8_t temp = s_temp;
  uint8_t humi = s_humi;

  if (!s_dht_valid || temp > 60U || humi > 100U)
  {
    return;
  }
  if (temp >= FAN_ON_C && fan_request != ON)
  {
    fan_request = ON;
    if (!s_fan_manual_before_sample) Actuator_SetMotor(1);
  }
  else if (temp <= FAN_OFF_C && fan_request != OFF)
  {
    fan_request = OFF;
    if (!s_fan_manual_before_sample) Actuator_SetMotor(0);
  }
  if (humi <= HUMIDIFIER_ON_PCT && humidifier_request != ON)
  {
    humidifier_request = ON;
    if (!s_humi_manual_before_sample) Actuator_SetHumidifier(1);
  }
  else if (humi >= HUMIDIFIER_OFF_PCT && humidifier_request != OFF)
  {
    humidifier_request = OFF;
    if (!s_humi_manual_before_sample) Actuator_SetHumidifier(0);
  }
  s_fan_manual_before_sample = 0;
  s_humi_manual_before_sample = 0;
}

static void App_UpdateAlarm(uint32_t now)
{
  static uint8_t ready;
  static uint8_t confirming;
  static uint8_t active;
  static uint32_t high_since;
  uint8_t temp_valid = s_dht_valid && s_temp <= 60U;
  uint8_t smoke_valid = ADC_Sensor_IsValid();
  uint16_t smoke;

  if (!ready)
  {
    if (now < FIRE_SETTLE_MS)
    {
      return;
    }
    ready = 1;
  }

  smoke = ADC_Sensor_GetSmoke();
  if (active)
  {
    /* 缺测不能用来消警，需至少一路有效读数回到解除线。 */
    if ((temp_valid && s_temp <= FIRE_TEMP_OFF_C) ||
        (smoke_valid && smoke <= FIRE_SMOKE_OFF_PCT))
    {
      active = 0;
      Actuator_SetBuzzer(s_manual_buzzer);
    }
    return;
  }

  if (!temp_valid || !smoke_valid || s_temp < FIRE_TEMP_ON_C || smoke < FIRE_SMOKE_ON_PCT)
  {
    confirming = 0;
    return;
  }

  if (!confirming)
  {
    confirming = 1;
    high_since = now;
  }
  else if (now - high_since >= FIRE_CONFIRM_MS)
  {
    confirming = 0;
    /* 仅在进入报警时开启蜂鸣器，手动静音后本次报警不再重复开启。 */
    active = 1;
    Actuator_SetBuzzer(1);
  }
}

static void App_HumidifierKey(uint32_t now)
{
  static uint8_t released_once;
  static uint8_t pressed;
  static uint8_t long_press;
  static uint32_t pressed_at;

  if (!Key_Humidifier_IsPressed())
  {
    if (pressed && !long_press)
    {
      App_Command(Actuator_GetHumidifier() ? CMD_HUMI_OFF : CMD_HUMI_ON);
    }
    released_once = 1;
    pressed = 0;
  }
  else if (released_once)
  {
    if (!pressed)
    {
      pressed = 1;
      long_press = 0;
      pressed_at = now;
    }
    else if (!long_press && now - pressed_at >= PAIRING_HOLD_MS)
    {
      long_press = 1;
      s_pairing_pending = 1;
    }
  }
}

static void App_Command(uint8_t cmd)
{
  switch (cmd)
  {
    case CMD_MOTOR_ON:
    case CMD_MOTOR_OFF:
      s_fan_manual_before_sample = !s_dht_valid;
      Actuator_SetMotor(cmd == CMD_MOTOR_ON);
      break;
    case CMD_HUMI_ON:
    case CMD_HUMI_OFF:
      s_humi_manual_before_sample = !s_dht_valid;
      Actuator_SetHumidifier(cmd == CMD_HUMI_ON);
      break;
    case CMD_BUZZER_ON:
    case CMD_BUZZER_OFF:
      s_manual_buzzer = (cmd == CMD_BUZZER_ON);
      Actuator_SetBuzzer(s_manual_buzzer);
      break;
    default:
      break;
  }
}

static void App_DisplayValue(uint8_t line, uint8_t column, uint8_t width,
                             int value, int *shown)
{
  char field[] = "    ";
  uint8_t pos = width;

  if (*shown == value)
  {
    return;
  }
  *shown = value;

  field[width] = '\0';
  if (value == DISPLAY_INVALID)
  {
    field[width - 2] = '-';
    field[width - 1] = '-';
  }
  else
  {
    do
    {
      field[--pos] = (char)('0' + value % 10);
      value /= 10;
    } while (value != 0 && pos != 0);
  }
  OLED_ShowString(line, column, field);
}

static void App_DisplayNums(void)
{
  static int shown_temp = DISPLAY_UNDRAWN;
  static int shown_humi = DISPLAY_UNDRAWN;
  static int shown_light = DISPLAY_UNDRAWN;
  static int shown_smoke = DISPLAY_UNDRAWN;
  static int shown_current = DISPLAY_UNDRAWN;
#ifdef ENVSENSE_GIZWITS_DIAGNOSTICS
  static int shown_rx = DISPLAY_UNDRAWN;
  static int shown_event = DISPLAY_UNDRAWN;
  static int shown_fail = DISPLAY_UNDRAWN;
  static int shown_f0 = DISPLAY_UNDRAWN;
  static int shown_f1 = DISPLAY_UNDRAWN;
#endif
  /* Copy one coherent sample before the slow OLED transfers. */
  taskENTER_CRITICAL();
  uint8_t temp = s_temp;
  uint8_t humi = s_humi;
  uint8_t valid = s_dht_valid;
  uint8_t adc_valid = ADC_Sensor_IsValid();
  int light = ADC_Sensor_GetLight();
  int smoke = ADC_Sensor_GetSmoke();
  int current = ADC_Sensor_GetCurrentMa();
  taskEXIT_CRITICAL();

  App_DisplayValue(1, 5, 2, valid && temp <= 99 ? temp : DISPLAY_INVALID, &shown_temp);
  App_DisplayValue(1, 13, 3, valid && humi <= 100 ? humi : DISPLAY_INVALID, &shown_humi);
  App_DisplayValue(2, 7, 3, adc_valid ? light : DISPLAY_INVALID, &shown_light);
  App_DisplayValue(3, 7, 3, adc_valid ? smoke : DISPLAY_INVALID, &shown_smoke);
  App_DisplayValue(4, 6, 4, adc_valid ? current : DISPLAY_INVALID, &shown_current);
#ifdef ENVSENSE_GIZWITS_DIAGNOSTICS
  /* 调试固件第 4 行末尾显示 ESP 串口接收字节数。 */
  App_DisplayValue(4, 13, 4, (int)(Comm_EspRxCount() % 10000), &shown_rx);
  /* 第 3 行末尾依次为执行的数据点数和 P0 帧拒绝数。 */
  App_DisplayValue(3, 11, 3, (int)(gizGetEventCount() % 1000), &shown_event);
  App_DisplayValue(3, 14, 3, (int)(gizGetIssuedFailCount() % 1000), &shown_fail);
  /* 第 2 行末尾依次为 payload 的 action 和数据点标志位。 */
  App_DisplayValue(2, 11, 3, (int)gizGetLastAction(), &shown_f0);
  App_DisplayValue(2, 14, 3, (int)gizGetLastFlag(), &shown_f1);
#endif
}

void App_Init(void)
{
  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  DHT11_Init();
  ADC_Sensor_Init();
  Actuator_Init();

  OLED_Init();
  /* 第 1 行：温度和湿度，中间保留一列空白 */
  OLED_ShowChinese(1, 1, CN_WEN);
  OLED_ShowChinese(1, 3, CN_DU);
  OLED_ShowCelsius(1, 7);
  OLED_ShowChinese(1, 9, CN_SHI);
  OLED_ShowChinese(1, 11, CN_DU);
  OLED_ShowChar(1, 16, '%');
  /* 第 2 至 4 行：亮度、烟雾、电流 */
  OLED_ShowChinese(2, 1, CN_LIANG);
  OLED_ShowChinese(2, 3, CN_DU);
  OLED_ShowChar(2, 10, '%');
  OLED_ShowChinese(3, 1, CN_YAN);
  OLED_ShowChinese(3, 3, CN_WU);
  OLED_ShowChar(3, 10, '%');
  OLED_ShowChinese(4, 1, CN_DIAN);
  OLED_ShowChinese(4, 3, CN_LIU);
  OLED_ShowChar(4, 11, 'm');
  OLED_ShowChar(4, 12, 'A');

  gizwitsInit();
  userInit();
  commands = xQueueCreate(8, sizeof(uint8_t));
  configASSERT(commands != NULL);
  if (xTaskCreate(SensorTask, "Sensor", 384, NULL, 4, NULL) != pdPASS)
  {
    Error_Handler();
  }
  if (xTaskCreate(ControlTask, "Control", 320, NULL, 3, NULL) != pdPASS)
  {
    Error_Handler();
  }
  if (xTaskCreate(CommTask, "Comm", 896, NULL, 2, &comm_task) != pdPASS)
  {
    Error_Handler();
  }
  if (xTaskCreate(DisplayTask, "Display", 384, NULL, 1, NULL) != pdPASS)
  {
    Error_Handler();
  }
  vTaskStartScheduler();
  Error_Handler();
}

uint8_t App_GetTemp(void)
{
  return s_temp;
}

uint8_t App_GetHumi(void)
{
  return s_humi;
}

uint8_t App_DhtIsValid(void)
{
  return s_dht_valid;
}


void vApplicationMallocFailedHook(void)
{
  Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  (void)name;
  Error_Handler();
}

void App_NotifyRxFromISR(void)
{
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(comm_task, &wake);
  portYIELD_FROM_ISR(wake);
}

void App_SendCommand(uint8_t cmd)
{
  BaseType_t sent = xQueueSend(commands, &cmd, portMAX_DELAY);
  configASSERT(sent == pdPASS);
}

static void SensorTask(void *arg)
{
  (void)arg;
  TickType_t tick = xTaskGetTickCount();
  for (;;)
  {
    uint32_t now = g_ms;
    if (now - s_last_sample >= 10U)
    {
      s_last_sample = now;
      ADC_Sensor_Sample();
    }
    if (s_dht_busy)
    {
      DHT11_Data_t data;
      DHT11_Status_t status = DHT11_Poll(now, &data);

      if (status != DHT11_BUSY)
      {
        s_dht_busy = 0;
        s_last_dht = g_ms;
        s_dht_valid = (status == DHT11_OK);
        if (s_dht_valid)
        {
          s_temp = data.temp_int;
          s_humi = data.humi_int;
        }
      }
    }
    else if (now - s_last_dht >= 2100U)
    {
      DHT11_Start(now);
      s_dht_busy = 1;
    }
    if (!s_dht_busy)
    {
      stack_free_words[0] = uxTaskGetStackHighWaterMark(NULL);
    }
    vTaskDelayUntil(&tick, pdMS_TO_TICKS(s_dht_busy ? 1U : 10U));
  }
}

static void ControlTask(void *arg)
{
  (void)arg;
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10);
  for (;;)
  {
    uint8_t cmd;
    TickType_t elapsed = xTaskGetTickCount() - last;
    if (elapsed >= period)
    {
      last = xTaskGetTickCount();
      App_UpdateAlarm(g_ms);
      App_UpdateClimate();
      if (Key_Motor_Scan())
      {
        App_Command(Actuator_GetMotor() ? CMD_MOTOR_OFF : CMD_MOTOR_ON);
      }
      App_HumidifierKey(g_ms);
      stack_free_words[1] = uxTaskGetStackHighWaterMark(NULL);
    }
    else if (xQueueReceive(commands, &cmd, period - elapsed) == pdPASS)
    {
      App_Command(cmd);
    }
  }
}

static void CommTask(void *arg)
{
  (void)arg;
  Comm_Init();
  for (;;)
  {
    uint8_t cmd;
    uint32_t arrival_ms;
    int8_t esp_status;
    uint32_t now = g_ms;
    /* 用中断接收时间判断静默，避免主循环延迟改变字节间隔。 */
    while (Comm_VoiceRead(&cmd, &arrival_ms))
    {
      s_voice_pending = (cmd >= CMD_MOTOR_ON && cmd <= CMD_BUZZER_OFF &&
                         (!s_voice_seen || arrival_ms - s_voice_arrive_ms >= 30U));
      s_voice_cmd = cmd;
      s_voice_arrive_ms = arrival_ms;
      s_voice_seen = 1;
    }

    if (s_voice_pending && (HAL_GetTick() - s_voice_arrive_ms) >= 30U)
    {
      s_voice_pending = 0;
      App_SendCommand(s_voice_cmd);
    }

    while ((esp_status = Comm_EspRead(&cmd)) != 0)
    {
      if (esp_status < 0)
      {
        gizResetRx();
      }
      else if (gizPutData(&cmd, 1) != 1)
      {
        taskENTER_CRITICAL();
        userHandle();
        taskEXIT_CRITICAL();
        gizwitsHandle(&currentDataPoint);
        if (gizPutData(&cmd, 1) != 1)
        {
          gizResetRx();
        }
      }
    }

    if (now - s_last_giz >= 10U)
    {
      s_last_giz = now;
      stack_free_words[2] = uxTaskGetStackHighWaterMark(NULL);
      if (s_pairing_pending && gizwitsSetMode(WIFI_SOFTAP_MODE) >= 0)
      {
        s_pairing_pending = 0;
      }
      taskENTER_CRITICAL();
      userHandle();
      taskEXIT_CRITICAL();
      gizwitsHandle(&currentDataPoint);
    }
    uint32_t elapsed = g_ms - s_last_giz;
    if (elapsed < 10U)
    {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10U - elapsed));
    }
  }
}

static void DisplayTask(void *arg)
{
  (void)arg;
  TickType_t tick = xTaskGetTickCount();
  for (;;)
  {
    App_DisplayNums();
    stack_free_words[3] = uxTaskGetStackHighWaterMark(NULL);
    vTaskDelayUntil(&tick, pdMS_TO_TICKS(500));
  }
}
