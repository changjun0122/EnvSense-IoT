#include "app.h"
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
static uint32_t s_last_display;
static uint32_t s_last_giz;
static uint8_t s_pairing_pending;

static uint8_t s_voice_pending;
static uint8_t s_voice_cmd;
static uint32_t s_voice_arrive_ms;
static uint8_t s_voice_seen;

static uint8_t s_temp;
static uint8_t s_humi;
static uint8_t s_dht_valid;
static uint8_t s_dht_busy;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    g_ms++;
  }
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
      Actuator_SetBuzzer(0);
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
      Actuator_SetHumidifier((uint8_t)!Actuator_GetHumidifier());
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
      Actuator_SetMotor(1);
      break;
    case CMD_MOTOR_OFF:
      Actuator_SetMotor(0);
      break;
    case CMD_HUMI_ON:
      Actuator_SetHumidifier(1);
      break;
    case CMD_HUMI_OFF:
      Actuator_SetHumidifier(0);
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
  uint8_t adc_valid = ADC_Sensor_IsValid();

  App_DisplayValue(1, 5, 2, s_dht_valid && s_temp <= 99 ? s_temp : DISPLAY_INVALID, &shown_temp);
  App_DisplayValue(1, 13, 3, s_dht_valid && s_humi <= 100 ? s_humi : DISPLAY_INVALID, &shown_humi);
  App_DisplayValue(2, 7, 3, adc_valid ? ADC_Sensor_GetLight() : DISPLAY_INVALID, &shown_light);
  App_DisplayValue(3, 7, 3, adc_valid ? ADC_Sensor_GetSmoke() : DISPLAY_INVALID, &shown_smoke);
  App_DisplayValue(4, 6, 4, adc_valid ? ADC_Sensor_GetCurrentMa() : DISPLAY_INVALID, &shown_current);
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
  App_DisplayNums();

  gizwitsInit();
  userInit();
  Comm_Init();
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

void App_Loop(void)
{
  uint32_t now = g_ms;
  uint8_t cmd;
  uint32_t arrival_ms;
  int8_t esp_status;

  /* 10ms：ADC 滤波采样 + 按键扫描 */
  if (now - s_last_sample >= 10)
  {
    s_last_sample = now;
    ADC_Sensor_Sample();
    App_UpdateAlarm(now);

    if (Key_Motor_Scan())
    {
      Actuator_SetMotor((uint8_t)!Actuator_GetMotor());
    }
    App_HumidifierKey(now);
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

  /* 用中断接收时间判断静默，避免主循环延迟改变字节间隔。 */
  while (Comm_VoiceRead(&cmd, &arrival_ms))
  {
    s_voice_pending = (cmd >= CMD_MOTOR_ON && cmd <= CMD_HUMI_OFF &&
                       (!s_voice_seen || arrival_ms - s_voice_arrive_ms >= 30U));
    s_voice_cmd = cmd;
    s_voice_arrive_ms = arrival_ms;
    s_voice_seen = 1;
  }

  if (s_voice_pending && (HAL_GetTick() - s_voice_arrive_ms) >= 30U)
  {
    s_voice_pending = 0;
    App_Command(s_voice_cmd);
  }

  while ((esp_status = Comm_EspRead(&cmd)) != 0)
  {
    if (esp_status < 0)
    {
      gizResetRx();
    }
    else if (gizPutData(&cmd, 1) != 1)
    {
      userHandle();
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
    if (s_pairing_pending && gizwitsSetMode(WIFI_SOFTAP_MODE) >= 0)
    {
      s_pairing_pending = 0;
    }
    userHandle();
    gizwitsHandle(&currentDataPoint);
  }

  if (now - s_last_display >= 500U)
  {
    s_last_display = now;
    App_DisplayNums();
  }
}
