#ifndef __APP_H__
#define __APP_H__

#include <stdint.h>

extern volatile uint32_t g_ms;

void App_Init(void);
void App_SendCommand(uint8_t cmd);
void App_NotifyRxFromISR(void);

uint8_t App_GetTemp(void);
uint8_t App_GetHumi(void);
uint8_t App_DhtIsValid(void);

#endif
