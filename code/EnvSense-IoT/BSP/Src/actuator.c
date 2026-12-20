#include "actuator.h"
#include "board_config.h"

extern volatile uint32_t g_ms;

static uint8_t motor_on;
static uint8_t humi_on;
static uint8_t buzzer_on;

static uint8_t key_motor_candidate;
static uint8_t key_motor_stable;
static uint32_t key_motor_ms;

static uint8_t key_humi_candidate;
static uint8_t key_humi_stable;
static uint32_t key_humi_ms;

void Actuator_Init(void)
{
  motor_on = 0;
  humi_on = 0;
  Actuator_SetBuzzer(0);

  key_motor_candidate = (HAL_GPIO_ReadPin(KEY_MOTOR_PORT, KEY_MOTOR_PIN) == GPIO_PIN_RESET);
  key_motor_stable = key_motor_candidate;
  key_motor_ms = g_ms;

  key_humi_candidate = (HAL_GPIO_ReadPin(KEY_HUMI_PORT, KEY_HUMI_PIN) == GPIO_PIN_RESET);
  key_humi_stable = key_humi_candidate;
  key_humi_ms = g_ms;
}

void Actuator_SetMotor(uint8_t on)
{
  motor_on = on ? 1 : 0;
  HAL_GPIO_WritePin(RELAY_MOTOR_PORT, RELAY_MOTOR_PIN,
                    motor_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Actuator_SetHumidifier(uint8_t on)
{
  humi_on = on ? 1 : 0;
  HAL_GPIO_WritePin(RELAY_HUMI_PORT, RELAY_HUMI_PIN,
                    humi_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Actuator_SetBuzzer(uint8_t on)
{
  buzzer_on = on ? 1 : 0;
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN,
                    buzzer_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint8_t Actuator_GetBuzzer(void)
{
  return buzzer_on;
}

uint8_t Actuator_GetMotor(void)
{
  return motor_on;
}

uint8_t Actuator_GetHumidifier(void)
{
  return humi_on;
}

static uint8_t Key_Scan(GPIO_TypeDef *port, uint16_t pin,
                        uint8_t *candidate, uint8_t *stable, uint32_t *change_ms)
{
  uint8_t now = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 1 : 0;

  if (now != *candidate)
  {
    *candidate = now;
    *change_ms = g_ms;
  }
  else if (now != *stable && (g_ms - *change_ms) >= 20)
  {
    *stable = now;
    return now;   /* 返回 1 表示按下事件 */
  }

  return 0;
}

uint8_t Key_Motor_Scan(void)
{
  return Key_Scan(KEY_MOTOR_PORT, KEY_MOTOR_PIN,
                  &key_motor_candidate, &key_motor_stable, &key_motor_ms);
}

uint8_t Key_Humidifier_IsPressed(void)
{
  Key_Scan(KEY_HUMI_PORT, KEY_HUMI_PIN,
           &key_humi_candidate, &key_humi_stable, &key_humi_ms);
  return key_humi_stable;
}
