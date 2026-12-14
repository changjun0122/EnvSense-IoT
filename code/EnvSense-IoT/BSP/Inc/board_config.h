#ifndef __BOARD_CONFIG_H__
#define __BOARD_CONFIG_H__

#include "main.h"

/* ---------- 传感器 ---------- */
#define DHT11_PORT        GPIOA
#define DHT11_PIN         GPIO_PIN_8

/* 烟感 DO 未接 MCU（H6.2 悬空），PB0 引到 H3 扩展排针，勿再按烟感 DO 使用 */

/* ---------- 执行器 ---------- */
#define RELAY_MOTOR_PORT  GPIOB
#define RELAY_MOTOR_PIN   GPIO_PIN_7

#define RELAY_HUMI_PORT   GPIOB
#define RELAY_HUMI_PIN    GPIO_PIN_6

#define BUZZER_PORT       GPIOB
#define BUZZER_PIN        GPIO_PIN_5

/* ---------- 按键（低有效） ---------- */
#define KEY_HUMI_PORT     GPIOA
#define KEY_HUMI_PIN      GPIO_PIN_11

#define KEY_MOTOR_PORT    GPIOA
#define KEY_MOTOR_PIN     GPIO_PIN_12

/* ---------- Wi-Fi 模块 ---------- */
/* PA0 低电平时保持模块未启动，UART 接收就绪后拉高。 */
#define WIFI_START_PORT     GPIOA
#define WIFI_START_PIN      GPIO_PIN_0

#endif
